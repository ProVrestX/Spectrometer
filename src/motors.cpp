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
static int matrix_min_printed = 0;

enum LimitBackoffState {
    BACKOFF_NONE = 0,
    BACKOFF_FROM_MIN,
    BACKOFF_FROM_MAX
};

static LimitBackoffState backoff_state = BACKOFF_NONE;
static unsigned long backoff_start_ms = 0;
static unsigned long backoff_release_ms = 0;

enum MatrixBackoffState {
    MATRIX_BACKOFF_NONE = 0,
    MATRIX_BACKOFF_WAIT_RELEASE,
    MATRIX_BACKOFF_CLEAR_STEPS
};

static MatrixBackoffState matrix_backoff_state = MATRIX_BACKOFF_NONE;
static unsigned long matrix_backoff_start_ms = 0;
static unsigned long matrix_backoff_release_ms = 0;
static bool matrix_backoff_speed_saved = false;
static float matrix_backoff_prev_max_x = MATRIX_X_DEFAULT_SPEED;
static float matrix_backoff_prev_max_y = MATRIX_Y_DEFAULT_SPEED;

static long enc_filtered_pos = 0;
static int enc_last_dir = 0; // -1, 0, +1
static int prism_ms_state = PRISM_MS_COARSE;

static bool prism_set_pending = false;
static bool prism_enc_move_active = false;
static long prism_enc_target = 0;
static int prism_enc_prev_ms = PRISM_MS_COARSE;
static bool prism_enc_ms_saved = false;
static int prism_enc_dir = 0;
static long prism_enc_last_raw = 0;
static unsigned long prism_enc_last_progress_ms = 0;
static bool matrix_set_pending = false;
static bool matrix_x_set_pending = false;
static bool matrix_y_set_pending = false;
static bool homing_active = false;

typedef struct {
    int en_pin;
    bool enabled;
    bool idle_timing;
    unsigned long idle_since_ms;
} DriverPowerState;

static DriverPowerState prism_drv    = {PRISM_MOTOR_EN, false, false, 0};
static DriverPowerState matrix_x_drv = {MATRIX_X_EN,    false, false, 0};
static DriverPowerState matrix_y_drv = {MATRIX_Y_EN,    false, false, 0};

// --------------------------------------------------------------------------
static void driver_enable(DriverPowerState &drv) {
    drv.idle_timing = false;
    if (!drv.enabled) {
        digitalWriteFast(drv.en_pin, DRIVER_EN_ON);
        drv.enabled = true;
        delayMicroseconds(DRIVER_WAKEUP_US);
    }
}

static void driver_disable(DriverPowerState &drv) {
    digitalWriteFast(drv.en_pin, DRIVER_EN_OFF);
    drv.enabled = false;
    drv.idle_timing = false;
    drv.idle_since_ms = 0;
}

static void driver_update_power(DriverPowerState &drv, bool active) {
    if (active) {
        driver_enable(drv);
    } else if (drv.enabled) {
        if (MOTOR_IDLE_DISABLE_MS == 0) {
            driver_disable(drv);
        } else if (!drv.idle_timing) {
            drv.idle_timing = true;
            drv.idle_since_ms = millis();
        } else if (millis() - drv.idle_since_ms >= MOTOR_IDLE_DISABLE_MS) {
            driver_disable(drv);
        }
    }
}

// --------------------------------------------------------------------------
static long scale_steps_rounded(long steps, long divisor) {
    int64_t s = (int64_t)steps;
    int64_t d = (int64_t)divisor;
    if (s >= 0) {
        return (long)((s + d / 2) / d);
    }
    return (long)((s - d / 2) / d);
}

static long clamp_matrix_pos(int64_t pos) {
    if (pos < (int64_t)MATRIX_POS_MIN) {
        return MATRIX_POS_MIN;
    }
    if (pos > (int64_t)MATRIX_POS_MAX) {
        return MATRIX_POS_MAX;
    }
    return (long)pos;
}

static void prism_enc_cancel(void) {
    prism_enc_move_active = false;
    prism_enc_dir = 0;
    if (prism_enc_ms_saved) {
        prism_enc_ms_saved = false;
        motor_set_ms(prism_enc_prev_ms);
    }
}

static void prism_halt_now(void) {
    prismMotor.setCurrentPosition(prismMotor.currentPosition());
    prism_set_pending = false;
    prism_enc_cancel();
}

static void matrix_halt_now(void) {
    matrixX.setCurrentPosition(matrixX.currentPosition());
    matrixY.setCurrentPosition(matrixY.currentPosition());
    matrix_set_pending = false;
    matrix_x_set_pending = false;
    matrix_y_set_pending = false;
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
    driver_enable(prism_drv);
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
        min_printed = 0;
        max_printed = 0;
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
        min_printed = 0;
        max_printed = 0;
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

static void restore_matrix_backoff_speed(void) {
    if (matrix_backoff_speed_saved) {
        matrixX.setMaxSpeed(matrix_backoff_prev_max_x);
        matrixY.setMaxSpeed(matrix_backoff_prev_max_y);
        matrix_backoff_speed_saved = false;
    }
}

static void start_matrix_limit_backoff(void) {
    Serial.println("Limit switch MATRIX_MIN triggered! Backing off...");

    if (!matrix_backoff_speed_saved) {
        matrix_backoff_prev_max_x = matrixX.maxSpeed();
        matrix_backoff_prev_max_y = matrixY.maxSpeed();
        matrix_backoff_speed_saved = true;
    }

    matrix_halt_now();
    driver_enable(matrix_x_drv);
    driver_enable(matrix_y_drv);
    matrixX.setMaxSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
    matrixY.setMaxSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
    matrixX.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
    matrixY.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
    matrix_backoff_state = MATRIX_BACKOFF_WAIT_RELEASE;
    matrix_backoff_start_ms = millis();
    matrix_backoff_release_ms = 0;
}

static void update_matrix_limit_backoff(void) {
    if (millis() - matrix_backoff_start_ms >= LIMIT_BACKOFF_TIMEOUT_MS) {
        Serial.println("ERROR: Backoff timeout from limit switch MATRIX_MIN!");
        matrix_halt_now();
        matrix_backoff_state = MATRIX_BACKOFF_NONE;
        matrix_backoff_release_ms = 0;
        matrix_min_printed = 0;
        restore_matrix_backoff_speed();
        motor_stop();
        return;
    }

    if (matrix_backoff_state == MATRIX_BACKOFF_WAIT_RELEASE) {
        if (digitalRead(MATRIX_MIN_SWITCH) == HIGH) {
            if (matrix_backoff_release_ms == 0) {
                matrix_backoff_release_ms = millis();
            } else if (millis() - matrix_backoff_release_ms >= LIMIT_BACKOFF_CLEAR_MS) {
                matrix_halt_now();
                matrixX.move(MATRIX_LIMIT_BACKOFF_STEPS);
                matrixY.move(MATRIX_LIMIT_BACKOFF_STEPS);
                matrixX.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
                matrixY.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
                matrix_backoff_state = MATRIX_BACKOFF_CLEAR_STEPS;
                matrix_backoff_start_ms = millis();
                matrix_backoff_release_ms = 0;
                return;
            }
        } else {
            matrix_backoff_release_ms = 0;
        }

        matrixX.runSpeed();
        matrixY.runSpeed();
    } else if (matrix_backoff_state == MATRIX_BACKOFF_CLEAR_STEPS) {
        if (digitalRead(MATRIX_MIN_SWITCH) == LOW) {
            start_matrix_limit_backoff();
            return;
        }

        matrixX.runSpeedToPosition();
        matrixY.runSpeedToPosition();

        if (matrixX.distanceToGo() == 0 && matrixY.distanceToGo() == 0) {
            matrix_halt_now();
            matrix_backoff_state = MATRIX_BACKOFF_NONE;
            matrix_backoff_release_ms = 0;
            matrix_min_printed = 0;
            restore_matrix_backoff_speed();
            Serial.println("Backoff from limit switch MATRIX_MIN complete.");
        }
    }
}

// --------------------------------------------------------------------------
void motor_init(void) {
    pinMode(PRISM_MIN_SWITCH, INPUT);
    pinMode(PRISM_MAX_SWITCH, INPUT);
    pinMode(MATRIX_MIN_SWITCH, INPUT_PULLUP);
    pinMode(PRISM_MOTOR_MS, OUTPUT);
    pinMode(PRISM_MOTOR_EN, OUTPUT);
    pinMode(MATRIX_X_EN, OUTPUT);
    pinMode(MATRIX_Y_EN, OUTPUT);

    motor_set_ms(PRISM_MS_COARSE);
    matrix_backoff_speed_saved = false;
    prism_enc_move_active = false;
    prism_enc_ms_saved = false;
    prism_enc_dir = 0;
    motor_stop();

    prismEncoder.setInitConfig();
    prismEncoder.EncConfig.filterCount = PRISM_ENC_FILTER_COUNT;
    prismEncoder.EncConfig.filterSamplePeriod = PRISM_ENC_FILTER_PERIOD;
    prismEncoder.init();
    prism_encoder_zero();

    prismMotor.setMaxSpeed(PRISM_DEFAULT_SPEED);
    prismMotor.setAcceleration(PRISM_DEFAULT_ACCEL);
    matrixX.setPinsInverted(true, false, false);
    matrixY.setPinsInverted(true, false, false);
    matrixX.setMaxSpeed(MATRIX_X_DEFAULT_SPEED);
    matrixX.setAcceleration(MATRIX_X_DEFAULT_ACCEL);
    matrixY.setMaxSpeed(MATRIX_Y_DEFAULT_SPEED);
    matrixY.setAcceleration(MATRIX_Y_DEFAULT_ACCEL);

    min_printed = 0;
    max_printed = 0;
    matrix_min_printed = 0;
    backoff_state = BACKOFF_NONE;
    backoff_release_ms = 0;
    matrix_backoff_state = MATRIX_BACKOFF_NONE;
    matrix_backoff_release_ms = 0;
    prism_set_pending = false;
    matrix_set_pending = false;
    matrix_x_set_pending = false;
    matrix_y_set_pending = false;
}

// --------------------------------------------------------------------------
void motor_start(void) {
    run_flag = 1;
    if (prismMotor.distanceToGo() != 0 || prism_enc_move_active || backoff_state != BACKOFF_NONE) {
        driver_enable(prism_drv);
    }
    if (prism_enc_move_active) {
        prism_enc_last_raw = prismEncoder.read();
        prism_enc_last_progress_ms = millis();
    }
    if (matrixX.distanceToGo() != 0 || matrix_backoff_state != MATRIX_BACKOFF_NONE) {
        driver_enable(matrix_x_drv);
    }
    if (matrixY.distanceToGo() != 0 || matrix_backoff_state != MATRIX_BACKOFF_NONE) {
        driver_enable(matrix_y_drv);
    }
}

// --------------------------------------------------------------------------
void motor_stop(void) {
    driver_disable(prism_drv);
    driver_disable(matrix_x_drv);
    driver_disable(matrix_y_drv);
    run_flag = 0;
    backoff_state = BACKOFF_NONE;
    backoff_release_ms = 0;
    matrix_backoff_state = MATRIX_BACKOFF_NONE;
    matrix_backoff_release_ms = 0;
    restore_matrix_backoff_speed();
}

// --------------------------------------------------------------------------
void motor_emergency_stop(void) {
    prism_halt_now();
    matrix_halt_now();
    motor_stop();
}

static void update_prism_encoder_move(void) {
    long raw = prismEncoder.read();
    long err = prism_enc_target - raw;

    bool reached = (err == 0) ||
                   (prism_ms_state == PRISM_MS_FINE &&
                    ((prism_enc_dir > 0 && err < 0) || (prism_enc_dir < 0 && err > 0)));

    if (reached) {
        int done_dir = prism_enc_dir;
        prism_halt_now();
        enc_filtered_pos = raw;
        if (done_dir != 0) {
            enc_last_dir = done_dir;
        }
        Serial.print("Prism reached target: STEP=");
        Serial.print(motor_get_step(STP_PRISM));
        Serial.print(", ENC=");
        Serial.println(motor_get_encoder());
        return;
    }

    unsigned long now = millis();
    if (raw != prism_enc_last_raw) {
        prism_enc_last_raw = raw;
        prism_enc_last_progress_ms = now;
    } else if (now - prism_enc_last_progress_ms >= PRISM_ENC_STALL_TIMEOUT_MS) {
        prism_halt_now();
        Serial.println("ERROR: Prism encoder move timeout!");
        return;
    }

    int dir = (err > 0) ? 1 : -1;
    long abs_err = (err > 0) ? err : -err;

    bool use_fine = (abs_err <= PRISM_ENC_FINE_ZONE);
    if (use_fine && prism_ms_state != PRISM_MS_FINE) {
        if (!prism_enc_ms_saved) {
            prism_enc_prev_ms = prism_ms_state;
            prism_enc_ms_saved = true;
        }
        motor_set_ms(PRISM_MS_FINE);
    }

    float max_spd = prismMotor.maxSpeed();
    float spd = use_fine
        ? ((max_spd < PRISM_ENC_FINE_SPEED) ? max_spd : PRISM_ENC_FINE_SPEED)
        : max_spd;
    float signed_spd = (dir > 0) ? spd : -spd;

    driver_enable(prism_drv);
    if (prism_enc_dir != dir || prismMotor.speed() != signed_spd) {
        prismMotor.setSpeed(signed_spd);
        prism_enc_dir = dir;
    }
    prismMotor.runSpeed();
}

// --------------------------------------------------------------------------
void motor_update(void) {
    bool min_pressed = (digitalRead(PRISM_MIN_SWITCH) == LOW);
    bool max_pressed = (digitalRead(PRISM_MAX_SWITCH) == LOW);
    bool matrix_min_pressed = (digitalRead(MATRIX_MIN_SWITCH) == LOW);

    // --- Призма: концевики, неблокирующий отъезд и генерация шагов ---
    if (backoff_state != BACKOFF_NONE) {
        if (run_flag) {
            driver_enable(prism_drv);
            update_limit_backoff();
        } else {
            backoff_state = BACKOFF_NONE;
            backoff_release_ms = 0;
            min_printed = 0;
            max_printed = 0;
        }
    } else if (min_pressed && max_pressed) {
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
    } else {
        if (min_pressed) {
            if (run_flag) {
                min_printed = 1;
                start_limit_backoff(BACKOFF_FROM_MIN, "MIN", LIMIT_BACKOFF_SPEED);
            } else if (min_printed == 0) {
                Serial.println("Limit switch MIN triggered!");
                prism_halt_now();
                min_printed = 1;
            }
        } else if (min_printed == 1) {
            min_printed = 0;
        }

        if (max_pressed && backoff_state == BACKOFF_NONE) {
            if (run_flag) {
                max_printed = 1;
                start_limit_backoff(BACKOFF_FROM_MAX, "MAX", -LIMIT_BACKOFF_SPEED);
            } else if (max_printed == 0) {
                Serial.println("Limit switch MAX triggered!");
                prism_halt_now();
                max_printed = 1;
            }
        } else if (!max_pressed && max_printed == 1) {
            max_printed = 0;
        }

        if (run_flag && backoff_state == BACKOFF_NONE && !min_pressed && !max_pressed) {
            if (prism_enc_move_active) {
                update_prism_encoder_move();
            } else {
                driver_update_power(prism_drv, prismMotor.distanceToGo() != 0);
                prismMotor.run();

                if (prism_set_pending && prismMotor.distanceToGo() == 0) {
                    prism_set_pending = false;
                    Serial.print("Prism reached target: STEP=");
                    Serial.print(motor_get_step(STP_PRISM));
                    Serial.print(", ENC=");
                    Serial.println(motor_get_encoder());
                }
            }
        } else if (!run_flag && prism_enc_move_active) {
            prism_enc_last_raw = prismEncoder.read();
            prism_enc_last_progress_ms = millis();
        }
    }

    // --- Матрица: концевик, неблокирующий отъезд и генерация шагов ---
    if (matrix_backoff_state != MATRIX_BACKOFF_NONE) {
        if (run_flag) {
            driver_enable(matrix_x_drv);
            driver_enable(matrix_y_drv);
            update_matrix_limit_backoff();
        } else {
            matrix_backoff_state = MATRIX_BACKOFF_NONE;
            matrix_backoff_release_ms = 0;
            matrix_min_printed = 0;
            restore_matrix_backoff_speed();
        }
    } else if (matrix_min_pressed) {
        if (run_flag) {
            matrix_min_printed = 1;
            start_matrix_limit_backoff();
        } else if (matrix_min_printed == 0) {
            Serial.println("Limit switch MATRIX_MIN triggered!");
            matrix_halt_now();
            matrix_min_printed = 1;
        }
    } else {
        if (matrix_min_printed == 1) {
            matrix_min_printed = 0;
        }

        if (run_flag) {
            driver_update_power(matrix_x_drv, matrixX.distanceToGo() != 0);
            driver_update_power(matrix_y_drv, matrixY.distanceToGo() != 0);

            matrixX.run();
            matrixY.run();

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
    driver_enable(prism_drv);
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
bool motor_home_matrix(void) {
    if (homing_active) {
        return false;
    }
    homing_active = true;

    restore_matrix_backoff_speed();
    float prev_max_x = matrixX.maxSpeed();
    float prev_max_y = matrixY.maxSpeed();

    matrix_backoff_state = MATRIX_BACKOFF_NONE;
    matrix_backoff_release_ms = 0;
    motor_start();
    driver_enable(matrix_x_drv);
    driver_enable(matrix_y_drv);
    matrixX.setMaxSpeed(fabsf(MATRIX_HOMING_APPROACH_SPEED));
    matrixY.setMaxSpeed(fabsf(MATRIX_HOMING_APPROACH_SPEED));
    matrixX.setSpeed(MATRIX_HOMING_APPROACH_SPEED);
    matrixY.setSpeed(MATRIX_HOMING_APPROACH_SPEED);

    unsigned long start_time = millis();
    bool homing_success = false;

    while (millis() - start_time < MATRIX_HOMING_APPROACH_TIMEOUT_MS) {
        serial_poll();
        if (!run_flag) {
            break;
        }
        if (digitalRead(MATRIX_MIN_SWITCH) == LOW) {
            homing_success = true;
            break;
        }
        matrixX.runSpeed();
        matrixY.runSpeed();
    }

    matrix_halt_now();

    if (homing_success) {
        // Отъезд от концевика в положительном направлении до устойчивого размыкания
        matrixX.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
        matrixY.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);

        unsigned long release_start = millis();
        unsigned long release_confirm_ms = 0;
        bool switch_released = false;

        while (millis() - release_start < LIMIT_BACKOFF_TIMEOUT_MS) {
            serial_poll();
            if (!run_flag) {
                break;
            }
            if (digitalRead(MATRIX_MIN_SWITCH) == HIGH) {
                if (release_confirm_ms == 0) {
                    release_confirm_ms = millis();
                } else if (millis() - release_confirm_ms >= LIMIT_BACKOFF_CLEAR_MS) {
                    switch_released = true;
                    break;
                }
            } else {
                release_confirm_ms = 0;
            }
            matrixX.runSpeed();
            matrixY.runSpeed();
        }

        matrix_halt_now();

        if (switch_released) {
            // Доезжаем ещё MATRIX_LIMIT_BACKOFF_STEPS шагов в плюс от точки размыкания
            matrixX.setMaxSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
            matrixY.setMaxSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
            matrixX.move(MATRIX_LIMIT_BACKOFF_STEPS);
            matrixY.move(MATRIX_LIMIT_BACKOFF_STEPS);
            matrixX.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);
            matrixY.setSpeed(MATRIX_LIMIT_BACKOFF_SPEED);

            unsigned long clear_start = millis();
            bool clear_done = false;

            while (millis() - clear_start < LIMIT_BACKOFF_TIMEOUT_MS) {
                serial_poll();
                if (!run_flag) {
                    break;
                }
                matrixX.runSpeedToPosition();
                matrixY.runSpeedToPosition();
                if (matrixX.distanceToGo() == 0 && matrixY.distanceToGo() == 0) {
                    clear_done = true;
                    break;
                }
            }

            matrix_halt_now();

            if (clear_done) {
                matrixX.setCurrentPosition(0);
                matrixY.setCurrentPosition(0);
            } else {
                homing_success = false;
            }
        } else {
            homing_success = false;
        }
    }

    matrixX.setMaxSpeed(prev_max_x);
    matrixY.setMaxSpeed(prev_max_y);
    matrix_min_printed = 0;
    homing_active = false;
    return homing_success;
}

// --------------------------------------------------------------------------
static void motor_command_steps(int stp_index, long value, bool is_relative) {
    if (stp_index == STP_PRISM) {
        if (backoff_state == BACKOFF_NONE) {
            prism_enc_cancel();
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
        if (matrix_backoff_state == MATRIX_BACKOFF_NONE) {
            int64_t raw_x = is_relative
                ? ((int64_t)matrixX.currentPosition() + (int64_t)value)
                : (int64_t)value;
            int64_t raw_y = is_relative
                ? ((int64_t)matrixY.currentPosition() + (int64_t)value)
                : (int64_t)value;
            long tgt_x = clamp_matrix_pos(raw_x);
            long tgt_y = clamp_matrix_pos(raw_y);
            if (tgt_x != raw_x || tgt_y != raw_y) {
                Serial.print("Matrix target clamped to range 0..7400: X=");
                Serial.print(tgt_x);
                Serial.print(", Y=");
                Serial.println(tgt_y);
            }
            matrixX.moveTo(tgt_x);
            matrixY.moveTo(tgt_y);
            matrix_set_pending = true;
            matrix_x_set_pending = false;
            matrix_y_set_pending = false;
        }
    } else if (stp_index == STP_X) {
        if (matrix_backoff_state == MATRIX_BACKOFF_NONE) {
            int64_t raw_x = is_relative
                ? ((int64_t)matrixX.currentPosition() + (int64_t)value)
                : (int64_t)value;
            long tgt_x = clamp_matrix_pos(raw_x);
            if (tgt_x != raw_x) {
                Serial.print("MatrixX target clamped to range 0..7400: X=");
                Serial.println(tgt_x);
            }
            matrixX.moveTo(tgt_x);
            matrix_x_set_pending = true;
            matrix_set_pending = false;
        }
    } else if (stp_index == STP_Y) {
        if (matrix_backoff_state == MATRIX_BACKOFF_NONE) {
            int64_t raw_y = is_relative
                ? ((int64_t)matrixY.currentPosition() + (int64_t)value)
                : (int64_t)value;
            long tgt_y = clamp_matrix_pos(raw_y);
            if (tgt_y != raw_y) {
                Serial.print("MatrixY target clamped to range 0..7400: Y=");
                Serial.println(tgt_y);
            }
            matrixY.moveTo(tgt_y);
            matrix_y_set_pending = true;
            matrix_set_pending = false;
        }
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
void motor_set_encoder(long target) {
    if (backoff_state != BACKOFF_NONE) {
        return;
    }
    prism_halt_now();
    prism_enc_target = target;
    prism_enc_move_active = true;
    prism_enc_dir = 0;
    prism_enc_last_raw = prismEncoder.read();
    prism_enc_last_progress_ms = millis();
}

// --------------------------------------------------------------------------
void motor_move_encoder(long delta) {
    motor_set_encoder(motor_get_encoder() + delta);
}

// --------------------------------------------------------------------------
void motor_zero(int stp_index) {
    if (stp_index == STP_PRISM) {
        prismMotor.setCurrentPosition(0);
        prism_encoder_zero();
        prism_set_pending = false;
        prism_enc_cancel();
    } else if (stp_index == STP_MATRIX) {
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

        if (backoff_state != BACKOFF_NONE || prism_enc_move_active) {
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

int motor_check_switch_matrix_min(void) {
    return digitalRead(MATRIX_MIN_SWITCH);
}
