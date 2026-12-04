#include "motors.h"
#include "cmd.h"

// --- Инициализация аппаратного энкодера ---
QuadEncoder prismEncoder(PRISM_ENC_CHANNEL, PRISM_ENC_PIN_A, PRISM_ENC_PIN_B, PRISM_ENC_PULLUPS);

// --- Инициализация моторов (Режим, STEP, DIR) ---
AccelStepper prismMotor(AccelStepper::DRIVER, PRISM_MOTOR_STEP, PRISM_MOTOR_DIR);
AccelStepper matrixX(AccelStepper::DRIVER, MATRIX_X_STEP, MATRIX_X_DIR);
AccelStepper matrixY(AccelStepper::DRIVER, MATRIX_Y_STEP, MATRIX_Y_DIR);

int run_flag = 0;
static int min_printed = 0;
static int max_printed = 0;

enum LimitBackoffState {
    BACKOFF_NONE = 0,
    BACKOFF_FROM_MIN,
    BACKOFF_FROM_MAX
};

static LimitBackoffState backoff_state = BACKOFF_NONE;
static unsigned long backoff_start_ms = 0;
static unsigned long backoff_release_ms = 0;

static long enc_filtered_pos = 0;
static int enc_last_dir = 0; // -1, 0, +1
static int prism_ms_state = PRISM_MS_COARSE;

static bool prism_set_pending = false;
static bool matrix_set_pending = false;
static bool matrix_x_set_pending = false;
static bool matrix_y_set_pending = false;
static bool homing_active = false;

// --------------------------------------------------------------------------
static long scale_steps_rounded(long steps, long divisor) {
    int64_t s = (int64_t)steps;
    int64_t d = (int64_t)divisor;
    if (s >= 0) {
        return (long)((s + d / 2) / d);
    }
    return (long)((s - d / 2) / d);
}

static void prism_halt_now(void) {
    prismMotor.setCurrentPosition(prismMotor.currentPosition());
    prism_set_pending = false;
}

static void prism_encoder_zero(void) {
    prismEncoder.write(0);
    enc_filtered_pos = 0;
    enc_last_dir = 0;
}

static void start_limit_backoff(LimitBackoffState state, const char *limit_name, float speed) {
    Serial.print("Limit switch ");
    Serial.print(limit_name);
    Serial.println(" triggered! Backing off...");

    prism_halt_now();
    prismMotor.setSpeed(speed);
    backoff_state = state;
    backoff_start_ms = millis();
    backoff_release_ms = 0;
}

static void update_limit_backoff(void) {
    bool is_min = (backoff_state == BACKOFF_FROM_MIN);
    int active_pin = is_min ? PRISM_MIN_SWITCH : PRISM_MAX_SWITCH;
    int opposite_pin = is_min ? PRISM_MAX_SWITCH : PRISM_MIN_SWITCH;
    const char *active_name = is_min ? "MIN" : "MAX";
    const char *opposite_name = is_min ? "MAX" : "MIN";

    if (digitalRead(opposite_pin) == LOW) {
        Serial.print("ERROR: Opposite limit switch ");
        Serial.print(opposite_name);
        Serial.println(" triggered during backoff!");
        prism_halt_now();
        backoff_state = BACKOFF_NONE;
        backoff_release_ms = 0;
        motor_stop();
        return;
    }

    if (millis() - backoff_start_ms >= LIMIT_BACKOFF_TIMEOUT_MS) {
        Serial.print("ERROR: Backoff timeout from limit switch ");
        Serial.print(active_name);
        Serial.println("!");
        prism_halt_now();
        backoff_state = BACKOFF_NONE;
        backoff_release_ms = 0;
        motor_stop();
        return;
    }

    if (digitalRead(active_pin) == HIGH) {
        if (backoff_release_ms == 0) {
            backoff_release_ms = millis();
        } else if (millis() - backoff_release_ms >= LIMIT_BACKOFF_CLEAR_MS) {
            prism_halt_now();
            backoff_state = BACKOFF_NONE;
            backoff_release_ms = 0;
            min_printed = 0;
            max_printed = 0;
            motor_stop();
            Serial.print("Backoff from limit switch ");
            Serial.print(active_name);
            Serial.println(" complete.");
            return;
        }
    } else {
        backoff_release_ms = 0;
    }

    prismMotor.runSpeed();
}

// --------------------------------------------------------------------------
void motor_init(void) {
    pinMode(PRISM_MIN_SWITCH, INPUT);
    pinMode(PRISM_MAX_SWITCH, INPUT);
    pinMode(PRISM_MOTOR_MS, OUTPUT);
    pinMode(PRISM_MOTOR_EN, OUTPUT);
    pinMode(MATRIX_X_EN, OUTPUT);
    pinMode(MATRIX_Y_EN, OUTPUT);

    motor_set_ms(PRISM_MS_COARSE);
    motor_stop();

    prismEncoder.setInitConfig();
    prismEncoder.EncConfig.filterCount = PRISM_ENC_FILTER_COUNT;
    prismEncoder.EncConfig.filterSamplePeriod = PRISM_ENC_FILTER_PERIOD;
    prismEncoder.init();
    prism_encoder_zero();

    prismMotor.setMaxSpeed(PRISM_DEFAULT_SPEED);
    prismMotor.setAcceleration(PRISM_DEFAULT_ACCEL);
    matrixX.setMaxSpeed(MATRIX_X_DEFAULT_SPEED);
    matrixX.setAcceleration(MATRIX_X_DEFAULT_ACCEL);
    matrixY.setMaxSpeed(MATRIX_Y_DEFAULT_SPEED);
    matrixY.setAcceleration(MATRIX_Y_DEFAULT_ACCEL);

    min_printed = 0;
    max_printed = 0;
    backoff_state = BACKOFF_NONE;
    backoff_release_ms = 0;
    prism_set_pending = false;
    matrix_set_pending = false;
    matrix_x_set_pending = false;
    matrix_y_set_pending = false;
}

// --------------------------------------------------------------------------
void motor_start(void) {
    digitalWriteFast(PRISM_MOTOR_EN, DRIVER_EN_ON);
    digitalWriteFast(MATRIX_X_EN, DRIVER_EN_ON);
    digitalWriteFast(MATRIX_Y_EN, DRIVER_EN_ON);
    run_flag = 1;
}

// --------------------------------------------------------------------------
void motor_stop(void) {
    digitalWriteFast(PRISM_MOTOR_EN, DRIVER_EN_OFF);
    digitalWriteFast(MATRIX_X_EN, DRIVER_EN_OFF);
    digitalWriteFast(MATRIX_Y_EN, DRIVER_EN_OFF);
    run_flag = 0;
    backoff_state = BACKOFF_NONE;
    backoff_release_ms = 0;
}

// --------------------------------------------------------------------------
void motor_emergency_stop(void) {
    prism_halt_now();
    matrixX.setCurrentPosition(matrixX.currentPosition());
    matrixY.setCurrentPosition(matrixY.currentPosition());
    matrix_set_pending = false;
    matrix_x_set_pending = false;
    matrix_y_set_pending = false;
    motor_stop();
}

// --------------------------------------------------------------------------
void motor_update(void) {
    bool min_pressed = (digitalRead(PRISM_MIN_SWITCH) == LOW);
    bool max_pressed = (digitalRead(PRISM_MAX_SWITCH) == LOW);

    // Активный автоотъезд от концевика (неблокирующий, чтобы работали STOP и вывод POS)
    if (backoff_state != BACKOFF_NONE) {
        if (run_flag) {
            update_limit_backoff();
        } else {
            backoff_state = BACKOFF_NONE;
            backoff_release_ms = 0;
        }
        return;
    }

    // Аварийная ситуация: замкнуты оба концевика сразу
    if (min_pressed && max_pressed) {
        if (min_printed == 0 || max_printed == 0) {
            Serial.println("ERROR: Both MIN and MAX limit switches triggered!");
            min_printed = 1;
            max_printed = 1;
        }
        prism_halt_now();
        if (run_flag) {
            motor_stop();
        }
        return;
    }

    // Блок безопасности концевиков призмы (у матрицы концевиков нет)
    if (min_pressed) {
        if (run_flag) {
            min_printed = 1;
            start_limit_backoff(BACKOFF_FROM_MIN, "MIN", LIMIT_BACKOFF_SPEED);
            return;
        } else if (min_printed == 0) {
            Serial.println("Limit switch MIN triggered!");
            prism_halt_now();
            min_printed = 1;
        }
    } else if (min_printed == 1) {
        min_printed = 0;
    }

    if (max_pressed) {
        if (run_flag) {
            max_printed = 1;
            start_limit_backoff(BACKOFF_FROM_MAX, "MAX", -LIMIT_BACKOFF_SPEED);
            return;
        } else if (max_printed == 0) {
            Serial.println("Limit switch MAX triggered!");
            prism_halt_now();
            max_printed = 1;
        }
    } else if (max_printed == 1) {
        max_printed = 0;
    }

    // Генерация шагов
    if (run_flag) {
        matrixX.run();
        matrixY.run();
        prismMotor.run();

        if (prism_set_pending && prismMotor.distanceToGo() == 0) {
            prism_set_pending = false;
            Serial.print("Prism reached target: STEP=");
            Serial.print(motor_get_step(STP_PRISM));
            Serial.print(", ENC=");
            Serial.println(motor_get_encoder());
        }

        if (matrix_set_pending && matrixX.distanceToGo() == 0 && matrixY.distanceToGo() == 0) {
            matrix_set_pending = false;
            Serial.print("Matrix(X+Y) reached target: X=");
            Serial.print(matrixX.currentPosition());
            Serial.print(", Y=");
            Serial.println(matrixY.currentPosition());
        }

        if (matrix_x_set_pending && matrixX.distanceToGo() == 0) {
            matrix_x_set_pending = false;
            Serial.print("MatrixX reached target: X=");
            Serial.println(matrixX.currentPosition());
        }

        if (matrix_y_set_pending && matrixY.distanceToGo() == 0) {
            matrix_y_set_pending = false;
            Serial.print("MatrixY reached target: Y=");
            Serial.println(matrixY.currentPosition());
        }
    }
}

// --------------------------------------------------------------------------
bool motor_home_prism(void) {
    if (homing_active) {
        return false;
    }
    homing_active = true;

    int prev_ms = prism_ms_state;

    backoff_state = BACKOFF_NONE;
    backoff_release_ms = 0;
    motor_start();
    motor_set_ms(PRISM_MS_COARSE);
    prismMotor.setSpeed(HOMING_APPROACH_SPEED);

    unsigned long start_time = millis();
    bool homing_success = false;

    while (millis() - start_time < HOMING_APPROACH_TIMEOUT_MS) {
        serial_poll();
        if (!run_flag) {
            break;
        }
        if (digitalRead(PRISM_MIN_SWITCH) == LOW) {
            homing_success = true;
            break;
        }
        prismMotor.runSpeed();
    }

    prism_halt_now();

    if (homing_success) {
        // 1. Сначала отъезжаем от концевика до его устойчивого размыкания
        motor_set_ms(PRISM_MS_COARSE);
        prismMotor.setSpeed(LIMIT_BACKOFF_SPEED);

        unsigned long release_start = millis();
        unsigned long release_confirm_ms = 0;
        bool switch_released = false;

        while (millis() - release_start < LIMIT_BACKOFF_TIMEOUT_MS) {
            serial_poll();
            if (!run_flag || digitalRead(PRISM_MAX_SWITCH) == LOW) {
                break;
            }
            if (digitalRead(PRISM_MIN_SWITCH) == HIGH) {
                if (release_confirm_ms == 0) {
                    release_confirm_ms = millis();
                } else if (millis() - release_confirm_ms >= LIMIT_BACKOFF_CLEAR_MS) {
                    switch_released = true;
                    break;
                }
            } else {
                release_confirm_ms = 0;
            }
            prismMotor.runSpeed();
        }

        prism_halt_now();

        if (switch_released) {
            // 2. Сбрасываем позиции шаговика и энкодера после схода с концевика
            prismMotor.setCurrentPosition(0);
            prism_encoder_zero();

            // 3. Медленно доезжаем до целевой позиции по энкодеру
            motor_set_ms(PRISM_MS_FINE);
            prismMotor.setSpeed(HOMING_FINE_SPEED);

            unsigned long backoff_start = millis();
            bool backoff_success = false;

            while (millis() - backoff_start < HOMING_FINE_TIMEOUT_MS) {
                serial_poll();
                if (!run_flag || digitalRead(PRISM_MAX_SWITCH) == LOW) {
                    break;
                }
                if (prismEncoder.read() >= HOMING_TARGET_ENC_POS) {
                    backoff_success = true;
                    break;
                }
                prismMotor.runSpeed();
            }

            prism_halt_now();

            if (backoff_success) {
                // 4. Финальное обнуление в рабочий ноль
                prismMotor.setCurrentPosition(0);
                prism_encoder_zero();
            } else {
                homing_success = false;
            }
        } else {
            homing_success = false;
        }
    }

    min_printed = 0;
    max_printed = 0;
    motor_set_ms(prev_ms);
    homing_active = false;
    // motor_stop();
    return homing_success;
}

// --------------------------------------------------------------------------
static void motor_command_steps(int stp_index, long value, bool is_relative) {
    if (stp_index == STP_PRISM) {
        if (backoff_state == BACKOFF_NONE) {
            if (prism_ms_state == PRISM_MS_FINE) {
                value *= PRISM_MS_MULTIPLIER;
            }
            if (is_relative) {
                prismMotor.move(value);
            } else {
                prismMotor.moveTo(value);
            }
            prism_set_pending = true;
        }
    } else if (stp_index == STP_MATRIX) {
        if (is_relative) {
            matrixX.move(value);
            matrixY.move(value);
        } else {
            matrixX.moveTo(value);
            matrixY.moveTo(value);
        }
        matrix_set_pending = true;
        matrix_x_set_pending = false;
        matrix_y_set_pending = false;
    } else if (stp_index == STP_X) {
        if (is_relative) {
            matrixX.move(value);
        } else {
            matrixX.moveTo(value);
        }
        matrix_x_set_pending = true;
        matrix_set_pending = false;
    } else if (stp_index == STP_Y) {
        if (is_relative) {
            matrixY.move(value);
        } else {
            matrixY.moveTo(value);
        }
        matrix_y_set_pending = true;
        matrix_set_pending = false;
    }
}

void motor_set_step(int stp_index, long target) {
    motor_command_steps(stp_index, target, false);
}

// --------------------------------------------------------------------------
void motor_move_step(int stp_index, long delta) {
    motor_command_steps(stp_index, delta, true);
}

// --------------------------------------------------------------------------
void motor_zero(int stp_index) {
    if (stp_index == STP_PRISM) {
        prismMotor.setCurrentPosition(0);
        prism_encoder_zero();
        prism_set_pending = false;
    } else if (stp_index == STP_MATRIX) {
        // У моторов матрицы нет концевиков — обнуляется программная позиция
        matrixX.setCurrentPosition(0);
        matrixY.setCurrentPosition(0);
        matrix_set_pending = false;
        matrix_x_set_pending = false;
        matrix_y_set_pending = false;
    } else if (stp_index == STP_X) {
        matrixX.setCurrentPosition(0);
        matrix_x_set_pending = false;
        matrix_set_pending = false;
    } else if (stp_index == STP_Y) {
        matrixY.setCurrentPosition(0);
        matrix_y_set_pending = false;
        matrix_set_pending = false;
    }
}

// --------------------------------------------------------------------------
void motor_set_speed(int stp_index, float speed) {
    if (stp_index == STP_PRISM) {
        prismMotor.setMaxSpeed(speed);
    } else if (stp_index == STP_MATRIX) {
        matrixX.setMaxSpeed(speed);
        matrixY.setMaxSpeed(speed);
    } else if (stp_index == STP_X) {
        matrixX.setMaxSpeed(speed);
    } else if (stp_index == STP_Y) {
        matrixY.setMaxSpeed(speed);
    }
}

// --------------------------------------------------------------------------
void motor_set_accel(int stp_index, float accel) {
    if (stp_index == STP_PRISM) {
        prismMotor.setAcceleration(accel);
    } else if (stp_index == STP_MATRIX) {
        matrixX.setAcceleration(accel);
        matrixY.setAcceleration(accel);
    } else if (stp_index == STP_X) {
        matrixX.setAcceleration(accel);
    } else if (stp_index == STP_Y) {
        matrixY.setAcceleration(accel);
    }
}

// --------------------------------------------------------------------------
void motor_set_ms(int state) {
    int new_ms = state ? PRISM_MS_FINE : PRISM_MS_COARSE;

    if (new_ms != prism_ms_state) {
        long cur = prismMotor.currentPosition();
        long tgt = prismMotor.targetPosition();

        if (new_ms == PRISM_MS_FINE) {
            cur *= PRISM_MS_MULTIPLIER;
            tgt *= PRISM_MS_MULTIPLIER;
        } else {
            cur = scale_steps_rounded(cur, PRISM_MS_MULTIPLIER);
            tgt = scale_steps_rounded(tgt, PRISM_MS_MULTIPLIER);
        }

        if (backoff_state != BACKOFF_NONE) {
            float spd = prismMotor.speed();
            prismMotor.setCurrentPosition(cur);
            prismMotor.setSpeed(spd);
        } else {
            prismMotor.setCurrentPosition(cur);
            if (tgt != cur) {
                prismMotor.moveTo(tgt);
            }
        }

        prism_ms_state = new_ms;
    }

    digitalWrite(PRISM_MOTOR_MS, prism_ms_state);
}

// --------------------------------------------------------------------------
static long prism_to_user_steps(long raw_steps) {
    if (prism_ms_state == PRISM_MS_FINE) {
        return scale_steps_rounded(raw_steps, PRISM_MS_MULTIPLIER);
    }
    return raw_steps;
}

long motor_get_step(int stp_index) {
    switch (stp_index) {
        case STP_PRISM: return prism_to_user_steps(prismMotor.currentPosition());
        case STP_MATRIX:
        case STP_X:     return matrixX.currentPosition();
        case STP_Y:     return matrixY.currentPosition();
        default:        return 0;
    }
}

long motor_get_target(int stp_index) {
    switch (stp_index) {
        case STP_PRISM: return prism_to_user_steps(prismMotor.targetPosition());
        case STP_MATRIX:
        case STP_X:     return matrixX.targetPosition();
        case STP_Y:     return matrixY.targetPosition();
        default:        return 0;
    }
}

float motor_get_speed(int stp_index) {
    switch (stp_index) {
        case STP_PRISM: return prismMotor.maxSpeed();
        case STP_MATRIX:
        case STP_X:     return matrixX.maxSpeed();
        case STP_Y:     return matrixY.maxSpeed();
        default:        return 0.0f;
    }
}

long motor_get_encoder(void) {
    long raw = prismEncoder.read();
    long diff = raw - enc_filtered_pos;

    if (diff == 0) {
        return enc_filtered_pos;
    }

    if (enc_last_dir == 0) {
        if (diff >= ENC_HYSTERESIS) {
            enc_filtered_pos = raw;
            enc_last_dir = 1;
        } else if (diff <= -ENC_HYSTERESIS) {
            enc_filtered_pos = raw;
            enc_last_dir = -1;
        }
    } else if (enc_last_dir > 0) {
        if (diff > 0) {
            enc_filtered_pos = raw;
        } else if (diff <= -ENC_HYSTERESIS) {
            enc_filtered_pos = raw;
            enc_last_dir = -1;
        }
    } else {
        if (diff < 0) {
            enc_filtered_pos = raw;
        } else if (diff >= ENC_HYSTERESIS) {
            enc_filtered_pos = raw;
            enc_last_dir = 1;
        }
    }

    return enc_filtered_pos;
}

int motor_check_switch_min(void) {
    return digitalRead(PRISM_MIN_SWITCH);
}

int motor_check_switch_max(void) {
    return digitalRead(PRISM_MAX_SWITCH);
}
