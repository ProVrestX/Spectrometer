/**
 * @file motors.cpp
 * @brief Реализация управления шаговыми двигателями, энкодером и концевиками.
 *
 * Подсистемы модуля:
 *   1. Питание драйверов (EN): раздельное автовключение при движении и
 *      автоотключение через MOTOR_IDLE_DISABLE_MS мс простоя (убирает гул и нагрев).
 *   2. Энкодер призмы: аппаратная фильтрация QuadEncoder + программный гистерезис.
 *   3. Концевики и автоотъезд: независимая неблокирующая защита для призмы и
 *      матрицы; при штатном завершении отъезда флаг run_flag сохраняется.
 *   4. Поиск нуля: HOME (призма, 4 этапа с доездом по энкодеру) и HOMEM
 *      (матрица, 3 этапа с отъездом на MATRIX_LIMIT_BACKOFF_STEPS шагов).
 *   5. Позиционирование призмы по энкодеру (SETPE / MOVPE): неблокирующий доезд
 *      с автопереключением на микрошаг 1/16 вблизи цели и таймаутом заклинивания.
 *   6. Масштабирование микрошага призмы (MS 0/1) и ограничение хода матрицы 0..7400.
 */

#include "motors.h"
#include "cmd.h"

// ==========================================================================
// Объекты периферии и внутреннее состояние
// ==========================================================================

QuadEncoder prismEncoder(PRISM_ENC_CHANNEL, PRISM_ENC_PIN_A, PRISM_ENC_PIN_B, PRISM_ENC_PULLUPS);

AccelStepper prismMotor(AccelStepper::DRIVER, PRISM_MOTOR_STEP, PRISM_MOTOR_DIR);
AccelStepper matrixX(AccelStepper::DRIVER, MATRIX_X_STEP, MATRIX_X_DIR);
AccelStepper matrixY(AccelStepper::DRIVER, MATRIX_Y_STEP, MATRIX_Y_DIR);

int run_flag = 0; // Общий флаг разрешения работы (управляется RUN 0/1 и STOP)

static int prism_ms_state = PRISM_MS_COARSE; // Текущий режим микрошага призмы (0 или 1)
static bool homing_active = false;           // Защита от повторного входа в HOME/HOMEM

// Состояние питания одного драйвера (пин EN, active LOW).
typedef struct {
    int en_pin;
    bool enabled;
    bool idle_timing;
    unsigned long idle_since_ms;
} DriverPowerState;

static DriverPowerState prism_drv    = {PRISM_MOTOR_EN, false, false, 0};
static DriverPowerState matrix_x_drv = {MATRIX_X_EN,    false, false, 0};
static DriverPowerState matrix_y_drv = {MATRIX_Y_EN,    false, false, 0};

// Состояние программного фильтра гистерезиса энкодера.
typedef struct {
    long pos;
    int last_dir; // -1, 0, +1
} EncFilterState;

static EncFilterState enc_filter = {0, 0};

// Состояние автоотъезда призмы от концевиков MIN / MAX.
enum LimitBackoffState {
    BACKOFF_NONE = 0,
    BACKOFF_FROM_MIN,
    BACKOFF_FROM_MAX
};

typedef struct {
    LimitBackoffState state;
    unsigned long start_ms;
    unsigned long release_ms; // Момент начала устойчивого размыкания концевика
    int min_printed;          // Антиспам сообщений при RUN 0
    int max_printed;
} PrismBackoffState;

static PrismBackoffState prism_backoff = {BACKOFF_NONE, 0, 0, 0, 0};

// Состояние двухэтапного автоотъезда матрицы от MATRIX_MIN_SWITCH.
enum MatrixBackoffState {
    MATRIX_BACKOFF_NONE = 0,
    MATRIX_BACKOFF_WAIT_RELEASE, // Едем в "+" до устойчивого размыкания кнопки
    MATRIX_BACKOFF_CLEAR_STEPS   // Доезжаем ещё MATRIX_LIMIT_BACKOFF_STEPS шагов в "+"
};

typedef struct {
    MatrixBackoffState state;
    unsigned long start_ms;
    unsigned long release_ms;
    int min_printed;
    bool speed_saved;
    float prev_max_x;
    float prev_max_y;
} MatrixBackoffStateData;

static MatrixBackoffStateData matrix_backoff = {
    MATRIX_BACKOFF_NONE, 0, 0, 0, false,
    MATRIX_X_DEFAULT_SPEED, MATRIX_Y_DEFAULT_SPEED
};

// Состояние активного позиционирования призмы по энкодеру (SETPE / MOVPE).
typedef struct {
    bool active;
    long target;
    int prev_ms;                    // Исходный режим MS до входа в зону точного доезда
    bool ms_saved;
    int dir;                        // Текущее направление движения (-1, 0, +1)
    long last_raw;                  // Последнее сырое показание энкодера для контроля прогресса
    unsigned long last_progress_ms;
} PrismEncMoveState;

static PrismEncMoveState prism_enc = {false, 0, PRISM_MS_COARSE, false, 0, 0, 0};

// Флаги ожидания вывода сообщения "reached target" после завершения движения по шагам.
typedef struct {
    bool prism;
    bool matrix;
    bool x;
    bool y;
} TargetPendingState;

static TargetPendingState pending = {false, false, false, false};

// ==========================================================================
// 1. Управление питанием драйверов (автоотключение при простое)
// ==========================================================================

static void driver_enable(DriverPowerState &drv) {
    drv.idle_timing = false;
    if (!drv.enabled) {
        digitalWriteFast(drv.en_pin, DRIVER_EN_ON);
        drv.enabled = true;
        delayMicroseconds(DRIVER_WAKEUP_US); // Короткая пауза перед первым STEP
    }
}

static void driver_disable(DriverPowerState &drv) {
    digitalWriteFast(drv.en_pin, DRIVER_EN_OFF);
    drv.enabled = false;
    drv.idle_timing = false;
    drv.idle_since_ms = 0;
}

// Включает драйвер при active == true или отключает его после задержки простоя.
static void driver_update_power(DriverPowerState &drv, bool active) {
    if (active) {
        driver_enable(drv);
        return;
    }
    if (!drv.enabled) {
        return;
    }
    if (MOTOR_IDLE_DISABLE_MS == 0) {
        driver_disable(drv);
    } else if (!drv.idle_timing) {
        drv.idle_timing = true;
        drv.idle_since_ms = millis();
    } else if (millis() - drv.idle_since_ms >= MOTOR_IDLE_DISABLE_MS) {
        driver_disable(drv);
    }
}

// ==========================================================================
// 2. Вспомогательные функции осей, координат и антидребезга
// ==========================================================================

// Деление со стандартным математическим округлением (используется для MS 1/16).
static long scale_steps_rounded(long steps, long divisor) {
    int64_t s = (int64_t)steps;
    int64_t d = (int64_t)divisor;
    return (s >= 0) ? (long)((s + d / 2) / d) : (long)((s - d / 2) / d);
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

// Вычисляет абсолютную цель оси матрицы и ограничивает её диапазоном 0..7400.
static long compute_matrix_target(AccelStepper &motor, long value, bool is_relative, bool &clamped) {
    int64_t raw = is_relative
        ? ((int64_t)motor.currentPosition() + (int64_t)value)
        : (int64_t)value;
    long tgt = clamp_matrix_pos(raw);
    clamped = (tgt != raw);
    return tgt;
}

static void matrix_set_max_speed(float speed) {
    matrixX.setMaxSpeed(speed);
    matrixY.setMaxSpeed(speed);
}

static void matrix_set_speed(float speed) {
    matrixX.setSpeed(speed);
    matrixY.setSpeed(speed);
}

static void matrix_run_speed(void) {
    matrixX.runSpeed();
    matrixY.runSpeed();
}

static void matrix_run_speed_to_pos(void) {
    matrixX.runSpeedToPosition();
    matrixY.runSpeedToPosition();
}

static bool matrix_at_target(void) {
    return matrixX.distanceToGo() == 0 && matrixY.distanceToGo() == 0;
}

// Возвращает true, когда концевик непрерывно разомкнут (HIGH) >= LIMIT_BACKOFF_CLEAR_MS мс.
static bool switch_released_stable(int pin, unsigned long &release_ms) {
    if (digitalRead(pin) == HIGH) {
        if (release_ms == 0) {
            release_ms = millis();
        } else if (millis() - release_ms >= LIMIT_BACKOFF_CLEAR_MS) {
            return true;
        }
    } else {
        release_ms = 0;
    }
    return false;
}

static void prism_encoder_zero(void) {
    prismEncoder.write(0);
    enc_filter.pos = 0;
    enc_filter.last_dir = 0;
}

static void prism_enc_cancel(void) {
    prism_enc.active = false;
    prism_enc.dir = 0;
    if (prism_enc.ms_saved) {
        prism_enc.ms_saved = false;
        motor_set_ms(prism_enc.prev_ms);
    }
}

static void prism_halt_now(void) {
    prismMotor.setCurrentPosition(prismMotor.currentPosition());
    pending.prism = false;
    prism_enc_cancel();
}

static void matrix_halt_now(void) {
    matrixX.setCurrentPosition(matrixX.currentPosition());
    matrixY.setCurrentPosition(matrixY.currentPosition());
    pending.matrix = false;
    pending.x = false;
    pending.y = false;
}

static void print_prism_reached(void) {
    Serial.print("Prism reached target: STEP=");
    Serial.print(motor_get_step(STP_PRISM));
    Serial.print(", ENC=");
    Serial.println(motor_get_encoder());
}

// ==========================================================================
// 3. Неблокирующий автоотъезд от концевиков
// ==========================================================================

static void prism_backoff_clear(void) {
    prism_backoff.state = BACKOFF_NONE;
    prism_backoff.release_ms = 0;
    prism_backoff.min_printed = 0;
    prism_backoff.max_printed = 0;
}

static void start_limit_backoff(LimitBackoffState state, const char *limit_name, float speed) {
    Serial.print("Limit switch ");
    Serial.print(limit_name);
    Serial.println(" triggered! Backing off...");

    prism_halt_now();
    driver_enable(prism_drv);
    prismMotor.setSpeed(speed);
    prism_backoff.state = state;
    prism_backoff.start_ms = millis();
    prism_backoff.release_ms = 0;
}

static void update_limit_backoff(void) {
    bool is_min = (prism_backoff.state == BACKOFF_FROM_MIN);
    int active_pin = is_min ? PRISM_MIN_SWITCH : PRISM_MAX_SWITCH;
    int opposite_pin = is_min ? PRISM_MAX_SWITCH : PRISM_MIN_SWITCH;
    const char *active_name = is_min ? "MIN" : "MAX";
    const char *opposite_name = is_min ? "MAX" : "MIN";

    if (digitalRead(opposite_pin) == LOW) {
        Serial.print("ERROR: Opposite limit switch ");
        Serial.print(opposite_name);
        Serial.println(" triggered during backoff!");
        prism_halt_now();
        prism_backoff_clear();
        motor_stop();
        return;
    }

    if (millis() - prism_backoff.start_ms >= LIMIT_BACKOFF_TIMEOUT_MS) {
        Serial.print("ERROR: Backoff timeout from limit switch ");
        Serial.print(active_name);
        Serial.println("!");
        prism_halt_now();
        prism_backoff_clear();
        motor_stop();
        return;
    }

    if (switch_released_stable(active_pin, prism_backoff.release_ms)) {
        prism_halt_now();
        prism_backoff_clear();
        // motor_stop() не вызывается намеренно: состояние run_flag сохраняется как до нажатия.
        Serial.print("Backoff from limit switch ");
        Serial.print(active_name);
        Serial.println(" complete.");
        return;
    }

    prismMotor.runSpeed();
}

static void restore_matrix_backoff_speed(void) {
    if (matrix_backoff.speed_saved) {
        matrixX.setMaxSpeed(matrix_backoff.prev_max_x);
        matrixY.setMaxSpeed(matrix_backoff.prev_max_y);
        matrix_backoff.speed_saved = false;
    }
}

static void matrix_backoff_clear(void) {
    matrix_backoff.state = MATRIX_BACKOFF_NONE;
    matrix_backoff.release_ms = 0;
    matrix_backoff.min_printed = 0;
    restore_matrix_backoff_speed();
}

static void start_matrix_limit_backoff(void) {
    Serial.println("Limit switch MATRIX_MIN triggered! Backing off...");

    if (!matrix_backoff.speed_saved) {
        matrix_backoff.prev_max_x = matrixX.maxSpeed();
        matrix_backoff.prev_max_y = matrixY.maxSpeed();
        matrix_backoff.speed_saved = true;
    }

    matrix_halt_now();
    driver_enable(matrix_x_drv);
    driver_enable(matrix_y_drv);
    matrix_set_max_speed(MATRIX_LIMIT_BACKOFF_SPEED);
    matrix_set_speed(MATRIX_LIMIT_BACKOFF_SPEED);
    matrix_backoff.state = MATRIX_BACKOFF_WAIT_RELEASE;
    matrix_backoff.start_ms = millis();
    matrix_backoff.release_ms = 0;
}

static void update_matrix_limit_backoff(void) {
    if (millis() - matrix_backoff.start_ms >= LIMIT_BACKOFF_TIMEOUT_MS) {
        Serial.println("ERROR: Backoff timeout from limit switch MATRIX_MIN!");
        matrix_halt_now();
        matrix_backoff_clear();
        motor_stop();
        return;
    }

    if (matrix_backoff.state == MATRIX_BACKOFF_WAIT_RELEASE) {
        if (switch_released_stable(MATRIX_MIN_SWITCH, matrix_backoff.release_ms)) {
            matrix_halt_now();
            matrixX.move(MATRIX_LIMIT_BACKOFF_STEPS);
            matrixY.move(MATRIX_LIMIT_BACKOFF_STEPS);
            matrix_set_speed(MATRIX_LIMIT_BACKOFF_SPEED);
            matrix_backoff.state = MATRIX_BACKOFF_CLEAR_STEPS;
            matrix_backoff.start_ms = millis();
            matrix_backoff.release_ms = 0;
            return;
        }
        matrix_run_speed();
    } else if (matrix_backoff.state == MATRIX_BACKOFF_CLEAR_STEPS) {
        // Повторное нажатие во время доезда перезапускает отъезд с первого этапа.
        if (digitalRead(MATRIX_MIN_SWITCH) == LOW) {
            start_matrix_limit_backoff();
            return;
        }
        matrix_run_speed_to_pos();
        if (matrix_at_target()) {
            matrix_halt_now();
            matrix_backoff_clear();
            // run_flag сохраняется как до нажатия; драйверы отключатся по простою.
            Serial.println("Backoff from limit switch MATRIX_MIN complete.");
        }
    }
}

// ==========================================================================
// 4. Инициализация, старт и остановка
// ==========================================================================

void motor_init(void) {
    pinMode(PRISM_MIN_SWITCH, INPUT);
    pinMode(PRISM_MAX_SWITCH, INPUT);
    pinMode(MATRIX_MIN_SWITCH, INPUT_PULLUP);
    pinMode(PRISM_MOTOR_MS, OUTPUT);
    pinMode(PRISM_MOTOR_EN, OUTPUT);
    pinMode(MATRIX_X_EN, OUTPUT);
    pinMode(MATRIX_Y_EN, OUTPUT);

    motor_set_ms(PRISM_MS_COARSE);
    matrix_backoff.speed_saved = false;
    prism_enc.active = false;
    prism_enc.ms_saved = false;
    prism_enc.dir = 0;
    motor_stop();

    // Настройка аппаратного квадратурного энкодера и его входного фильтра.
    prismEncoder.setInitConfig();
    prismEncoder.EncConfig.filterCount = PRISM_ENC_FILTER_COUNT;
    prismEncoder.EncConfig.filterSamplePeriod = PRISM_ENC_FILTER_PERIOD;
    prismEncoder.init();
    prism_encoder_zero();

    prismMotor.setMaxSpeed(PRISM_DEFAULT_SPEED);
    prismMotor.setAcceleration(PRISM_DEFAULT_ACCEL);
    // Инвертируем DIR обеих осей матрицы, чтобы концевик MIN находился в отрицательном направлении.
    matrixX.setPinsInverted(true, false, false);
    matrixY.setPinsInverted(true, false, false);
    matrixX.setMaxSpeed(MATRIX_X_DEFAULT_SPEED);
    matrixX.setAcceleration(MATRIX_X_DEFAULT_ACCEL);
    matrixY.setMaxSpeed(MATRIX_Y_DEFAULT_SPEED);
    matrixY.setAcceleration(MATRIX_Y_DEFAULT_ACCEL);

    prism_backoff_clear();
    matrix_backoff_clear();
    pending = {false, false, false, false};
}

void motor_start(void) {
    run_flag = 1;
    // Включаем только те драйверы, у которых есть активная задача движения.
    if (prismMotor.distanceToGo() != 0 || prism_enc.active || prism_backoff.state != BACKOFF_NONE) {
        driver_enable(prism_drv);
    }
    if (prism_enc.active) {
        prism_enc.last_raw = prismEncoder.read();
        prism_enc.last_progress_ms = millis();
    }
    if (matrixX.distanceToGo() != 0 || matrix_backoff.state != MATRIX_BACKOFF_NONE) {
        driver_enable(matrix_x_drv);
    }
    if (matrixY.distanceToGo() != 0 || matrix_backoff.state != MATRIX_BACKOFF_NONE) {
        driver_enable(matrix_y_drv);
    }
}

void motor_stop(void) {
    driver_disable(prism_drv);
    driver_disable(matrix_x_drv);
    driver_disable(matrix_y_drv);
    run_flag = 0;
    prism_backoff.state = BACKOFF_NONE;
    prism_backoff.release_ms = 0;
    matrix_backoff.state = MATRIX_BACKOFF_NONE;
    matrix_backoff.release_ms = 0;
    restore_matrix_backoff_speed();
}

void motor_emergency_stop(void) {
    prism_halt_now();
    matrix_halt_now();
    motor_stop();
}

// ==========================================================================
// 5. Неблокирующее обновление в loop()
// ==========================================================================

// Замкнутый контур позиционирования призмы по сырым показаниям энкодера.
static void update_prism_encoder_move(void) {
    long raw = prismEncoder.read();
    long err = prism_enc.target - raw;

    bool reached = (err == 0) ||
                   (prism_ms_state == PRISM_MS_FINE &&
                    ((prism_enc.dir > 0 && err < 0) || (prism_enc.dir < 0 && err > 0)));
    if (reached) {
        int done_dir = prism_enc.dir;
        prism_halt_now();
        enc_filter.pos = raw;
        if (done_dir != 0) {
            enc_filter.last_dir = done_dir;
        }
        print_prism_reached();
        return;
    }

    // Контроль заклинивания / обрыва энкодера.
    unsigned long now = millis();
    if (raw != prism_enc.last_raw) {
        prism_enc.last_raw = raw;
        prism_enc.last_progress_ms = now;
    } else if (now - prism_enc.last_progress_ms >= PRISM_ENC_STALL_TIMEOUT_MS) {
        prism_halt_now();
        Serial.println("ERROR: Prism encoder move timeout!");
        return;
    }

    int dir = (err > 0) ? 1 : -1;
    long abs_err = (err > 0) ? err : -err;

    // Вблизи цели автоматически переходим на микрошаг 1/16 и ограничиваем скорость.
    bool use_fine = (abs_err <= PRISM_ENC_FINE_ZONE);
    if (use_fine && prism_ms_state != PRISM_MS_FINE) {
        if (!prism_enc.ms_saved) {
            prism_enc.prev_ms = prism_ms_state;
            prism_enc.ms_saved = true;
        }
        motor_set_ms(PRISM_MS_FINE);
    }

    float max_spd = prismMotor.maxSpeed();
    float spd = use_fine
        ? ((max_spd < PRISM_ENC_FINE_SPEED) ? max_spd : PRISM_ENC_FINE_SPEED)
        : max_spd;
    float signed_spd = (dir > 0) ? spd : -spd;

    driver_enable(prism_drv);
    if (prism_enc.dir != dir || prismMotor.speed() != signed_spd) {
        prismMotor.setSpeed(signed_spd);
        prism_enc.dir = dir;
    }
    prismMotor.runSpeed();
}

static void handle_prism_limit(bool pressed, int &printed_flag, LimitBackoffState state,
                               const char *name, float speed) {
    if (pressed) {
        if (run_flag) {
            printed_flag = 1;
            start_limit_backoff(state, name, speed);
        } else if (printed_flag == 0) {
            Serial.print("Limit switch ");
            Serial.print(name);
            Serial.println(" triggered!");
            prism_halt_now();
            printed_flag = 1;
        }
    } else if (printed_flag == 1) {
        printed_flag = 0;
    }
}

// Возвращает false только при аварийном замыкании обоих концевиков призмы (ранний выход).
static bool update_prism(bool min_pressed, bool max_pressed) {
    if (prism_backoff.state != BACKOFF_NONE) {
        if (run_flag) {
            driver_enable(prism_drv);
            update_limit_backoff();
        } else {
            prism_backoff_clear();
        }
        return true;
    }

    if (min_pressed && max_pressed) {
        if (prism_backoff.min_printed == 0 || prism_backoff.max_printed == 0) {
            Serial.println("ERROR: Both MIN and MAX limit switches triggered!");
            prism_backoff.min_printed = 1;
            prism_backoff.max_printed = 1;
        }
        prism_halt_now();
        if (run_flag) {
            motor_stop();
        }
        return false;
    }

    handle_prism_limit(min_pressed, prism_backoff.min_printed, BACKOFF_FROM_MIN, "MIN", LIMIT_BACKOFF_SPEED);
    if (prism_backoff.state == BACKOFF_NONE) {
        handle_prism_limit(max_pressed, prism_backoff.max_printed, BACKOFF_FROM_MAX, "MAX", -LIMIT_BACKOFF_SPEED);
    } else if (!max_pressed) {
        prism_backoff.max_printed = 0;
    }

    if (run_flag && prism_backoff.state == BACKOFF_NONE && !min_pressed && !max_pressed) {
        if (prism_enc.active) {
            update_prism_encoder_move();
        } else {
            driver_update_power(prism_drv, prismMotor.distanceToGo() != 0);
            prismMotor.run();
            if (pending.prism && prismMotor.distanceToGo() == 0) {
                pending.prism = false;
                print_prism_reached();
            }
        }
    } else if (!run_flag && prism_enc.active) {
        // Не копим таймаут заклинивания, пока движение приостановлено командой RUN 0.
        prism_enc.last_raw = prismEncoder.read();
        prism_enc.last_progress_ms = millis();
    }

    return true;
}

static void update_matrix(bool matrix_min_pressed) {
    if (matrix_backoff.state != MATRIX_BACKOFF_NONE) {
        if (run_flag) {
            driver_enable(matrix_x_drv);
            driver_enable(matrix_y_drv);
            update_matrix_limit_backoff();
        } else {
            matrix_backoff_clear();
        }
        return;
    }

    if (matrix_min_pressed) {
        if (run_flag) {
            matrix_backoff.min_printed = 1;
            start_matrix_limit_backoff();
        } else if (matrix_backoff.min_printed == 0) {
            Serial.println("Limit switch MATRIX_MIN triggered!");
            matrix_halt_now();
            matrix_backoff.min_printed = 1;
        }
        return;
    }

    matrix_backoff.min_printed = 0;
    if (!run_flag) {
        return;
    }

    driver_update_power(matrix_x_drv, matrixX.distanceToGo() != 0);
    driver_update_power(matrix_y_drv, matrixY.distanceToGo() != 0);
    matrixX.run();
    matrixY.run();

    if (pending.matrix && matrix_at_target()) {
        pending.matrix = false;
        Serial.print("Matrix(X+Y) reached target: X=");
        Serial.print(matrixX.currentPosition());
        Serial.print(", Y=");
        Serial.println(matrixY.currentPosition());
    }
    if (pending.x && matrixX.distanceToGo() == 0) {
        pending.x = false;
        Serial.print("MatrixX reached target: X=");
        Serial.println(matrixX.currentPosition());
    }
    if (pending.y && matrixY.distanceToGo() == 0) {
        pending.y = false;
        Serial.print("MatrixY reached target: Y=");
        Serial.println(matrixY.currentPosition());
    }
}

void motor_update(void) {
    bool min_pressed        = (digitalRead(PRISM_MIN_SWITCH) == LOW);
    bool max_pressed        = (digitalRead(PRISM_MAX_SWITCH) == LOW);
    bool matrix_min_pressed = (digitalRead(MATRIX_MIN_SWITCH) == LOW);

    if (update_prism(min_pressed, max_pressed)) {
        update_matrix(matrix_min_pressed);
    }
}

// ==========================================================================
// 6. Поиск нуля (HOME и HOMEM)
// ==========================================================================

bool motor_home_prism(void) {
    if (homing_active) {
        return false;
    }
    homing_active = true;

    int prev_ms = prism_ms_state;
    prism_backoff.state = BACKOFF_NONE;
    prism_backoff.release_ms = 0;
    motor_start();
    driver_enable(prism_drv);

    // Этап 1. Быстрый подход к концевику MIN на крупном шаге.
    motor_set_ms(PRISM_MS_COARSE);
    prismMotor.setSpeed(HOMING_APPROACH_SPEED);
    unsigned long start_time = millis();
    bool ok = false;

    while (millis() - start_time < HOMING_APPROACH_TIMEOUT_MS) {
        serial_poll();
        if (!run_flag) {
            break;
        }
        if (digitalRead(PRISM_MIN_SWITCH) == LOW) {
            ok = true;
            break;
        }
        prismMotor.runSpeed();
    }
    prism_halt_now();

    // Этап 2. Отъезд от концевика до его устойчивого размыкания (защита от дребезга).
    if (ok) {
        motor_set_ms(PRISM_MS_COARSE);
        prismMotor.setSpeed(LIMIT_BACKOFF_SPEED);
        unsigned long release_start = millis();
        unsigned long release_confirm_ms = 0;
        ok = false;

        while (millis() - release_start < LIMIT_BACKOFF_TIMEOUT_MS) {
            serial_poll();
            if (!run_flag || digitalRead(PRISM_MAX_SWITCH) == LOW) {
                break;
            }
            if (switch_released_stable(PRISM_MIN_SWITCH, release_confirm_ms)) {
                ok = true;
                break;
            }
            prismMotor.runSpeed();
        }
        prism_halt_now();
    }

    // Этап 3. Промежуточное обнуление и медленный доезд в режиме 1/16 до HOMING_TARGET_ENC_POS.
    if (ok) {
        prismMotor.setCurrentPosition(0);
        prism_encoder_zero();
        motor_set_ms(PRISM_MS_FINE);
        prismMotor.setSpeed(HOMING_FINE_SPEED);
        unsigned long fine_start = millis();
        ok = false;

        while (millis() - fine_start < HOMING_FINE_TIMEOUT_MS) {
            serial_poll();
            if (!run_flag || digitalRead(PRISM_MAX_SWITCH) == LOW) {
                break;
            }
            if (prismEncoder.read() >= HOMING_TARGET_ENC_POS) {
                ok = true;
                break;
            }
            prismMotor.runSpeed();
        }
        prism_halt_now();
    }

    // Этап 4. Финальное обнуление шаговика и энкодера в рабочий ноль.
    if (ok) {
        prismMotor.setCurrentPosition(0);
        prism_encoder_zero();
    }

    prism_backoff.min_printed = 0;
    prism_backoff.max_printed = 0;
    motor_set_ms(prev_ms);
    homing_active = false;
    return ok;
}

bool motor_home_matrix(void) {
    if (homing_active) {
        return false;
    }
    homing_active = true;

    restore_matrix_backoff_speed();
    float prev_max_x = matrixX.maxSpeed();
    float prev_max_y = matrixY.maxSpeed();

    matrix_backoff.state = MATRIX_BACKOFF_NONE;
    matrix_backoff.release_ms = 0;
    motor_start();
    driver_enable(matrix_x_drv);
    driver_enable(matrix_y_drv);

    // Этап 1. Поиск концевика MATRIX_MIN_SWITCH в отрицательном направлении.
    matrix_set_max_speed(fabsf(MATRIX_HOMING_APPROACH_SPEED));
    matrix_set_speed(MATRIX_HOMING_APPROACH_SPEED);
    unsigned long start_time = millis();
    bool ok = false;

    while (millis() - start_time < MATRIX_HOMING_APPROACH_TIMEOUT_MS) {
        serial_poll();
        if (!run_flag) {
            break;
        }
        if (digitalRead(MATRIX_MIN_SWITCH) == LOW) {
            ok = true;
            break;
        }
        matrix_run_speed();
    }
    matrix_halt_now();

    // Этап 2. Отъезд в положительном направлении до устойчивого размыкания концевика.
    if (ok) {
        matrix_set_speed(MATRIX_LIMIT_BACKOFF_SPEED);
        unsigned long release_start = millis();
        unsigned long release_confirm_ms = 0;
        ok = false;

        while (millis() - release_start < LIMIT_BACKOFF_TIMEOUT_MS) {
            serial_poll();
            if (!run_flag) {
                break;
            }
            if (switch_released_stable(MATRIX_MIN_SWITCH, release_confirm_ms)) {
                ok = true;
                break;
            }
            matrix_run_speed();
        }
        matrix_halt_now();
    }

    // Этап 3. Дополнительный отъезд на MATRIX_LIMIT_BACKOFF_STEPS шагов в "+" и обнуление.
    if (ok) {
        matrix_set_max_speed(MATRIX_LIMIT_BACKOFF_SPEED);
        matrixX.move(MATRIX_LIMIT_BACKOFF_STEPS);
        matrixY.move(MATRIX_LIMIT_BACKOFF_STEPS);
        matrix_set_speed(MATRIX_LIMIT_BACKOFF_SPEED);
        unsigned long clear_start = millis();
        ok = false;

        while (millis() - clear_start < LIMIT_BACKOFF_TIMEOUT_MS) {
            serial_poll();
            if (!run_flag) {
                break;
            }
            matrix_run_speed_to_pos();
            if (matrix_at_target()) {
                ok = true;
                break;
            }
        }
        matrix_halt_now();
    }

    if (ok) {
        matrixX.setCurrentPosition(0);
        matrixY.setCurrentPosition(0);
    }

    matrixX.setMaxSpeed(prev_max_x);
    matrixY.setMaxSpeed(prev_max_y);
    matrix_backoff.min_printed = 0;
    homing_active = false;
    return ok;
}

// ==========================================================================
// 7. Команды перемещения, параметров и микрошага
// ==========================================================================

static void motor_command_steps(int stp_index, long value, bool is_relative) {
    if (stp_index == STP_PRISM) {
        if (prism_backoff.state != BACKOFF_NONE) {
            return;
        }
        prism_enc_cancel();
        if (prism_ms_state == PRISM_MS_FINE) {
            value *= PRISM_MS_MULTIPLIER;
        }
        if (is_relative) {
            prismMotor.move(value);
        } else {
            prismMotor.moveTo(value);
        }
        pending.prism = true;
        return;
    }

    if (matrix_backoff.state != MATRIX_BACKOFF_NONE) {
        return;
    }

    if (stp_index == STP_MATRIX) {
        bool cx = false, cy = false;
        long tgt_x = compute_matrix_target(matrixX, value, is_relative, cx);
        long tgt_y = compute_matrix_target(matrixY, value, is_relative, cy);
        if (cx || cy) {
            Serial.print("Matrix target clamped to range 0..7400: X=");
            Serial.print(tgt_x);
            Serial.print(", Y=");
            Serial.println(tgt_y);
        }
        matrixX.moveTo(tgt_x);
        matrixY.moveTo(tgt_y);
        pending.matrix = true;
        pending.x = false;
        pending.y = false;
    } else if (stp_index == STP_X) {
        bool cx = false;
        long tgt_x = compute_matrix_target(matrixX, value, is_relative, cx);
        if (cx) {
            Serial.print("MatrixX target clamped to range 0..7400: X=");
            Serial.println(tgt_x);
        }
        matrixX.moveTo(tgt_x);
        pending.x = true;
        pending.matrix = false;
    } else if (stp_index == STP_Y) {
        bool cy = false;
        long tgt_y = compute_matrix_target(matrixY, value, is_relative, cy);
        if (cy) {
            Serial.print("MatrixY target clamped to range 0..7400: Y=");
            Serial.println(tgt_y);
        }
        matrixY.moveTo(tgt_y);
        pending.y = true;
        pending.matrix = false;
    }
}

void motor_set_step(int stp_index, long target) {
    motor_command_steps(stp_index, target, false);
}

void motor_move_step(int stp_index, long delta) {
    motor_command_steps(stp_index, delta, true);
}

void motor_set_encoder(long target) {
    if (prism_backoff.state != BACKOFF_NONE) {
        return;
    }
    prism_halt_now();
    prism_enc.target = target;
    prism_enc.active = true;
    prism_enc.dir = 0;
    prism_enc.last_raw = prismEncoder.read();
    prism_enc.last_progress_ms = millis();
}

void motor_move_encoder(long delta) {
    motor_set_encoder(motor_get_encoder() + delta);
}

void motor_zero(int stp_index) {
    switch (stp_index) {
        case STP_PRISM:
            prismMotor.setCurrentPosition(0);
            prism_encoder_zero();
            pending.prism = false;
            prism_enc_cancel();
            break;
        case STP_MATRIX:
            matrixX.setCurrentPosition(0);
            matrixY.setCurrentPosition(0);
            pending.matrix = false;
            pending.x = false;
            pending.y = false;
            break;
        case STP_X:
            matrixX.setCurrentPosition(0);
            pending.x = false;
            pending.matrix = false;
            break;
        case STP_Y:
            matrixY.setCurrentPosition(0);
            pending.y = false;
            pending.matrix = false;
            break;
        default:
            break;
    }
}

void motor_set_speed(int stp_index, float speed) {
    switch (stp_index) {
        case STP_PRISM:  prismMotor.setMaxSpeed(speed); break;
        case STP_MATRIX: matrix_set_max_speed(speed);   break;
        case STP_X:      matrixX.setMaxSpeed(speed);    break;
        case STP_Y:      matrixY.setMaxSpeed(speed);    break;
        default:         break;
    }
}

void motor_set_accel(int stp_index, float accel) {
    switch (stp_index) {
        case STP_PRISM:  prismMotor.setAcceleration(accel); break;
        case STP_MATRIX: matrixX.setAcceleration(accel);
                         matrixY.setAcceleration(accel);    break;
        case STP_X:      matrixX.setAcceleration(accel);    break;
        case STP_Y:      matrixY.setAcceleration(accel);    break;
        default:         break;
    }
}

// Переключает пин MS призмы с пересчётом внутренних координат в пользовательские шаги.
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

        if (prism_backoff.state != BACKOFF_NONE || prism_enc.active) {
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

// ==========================================================================
// 8. Чтение состояния осей, энкодера и концевиков
// ==========================================================================

static long prism_to_user_steps(long raw_steps) {
    return (prism_ms_state == PRISM_MS_FINE)
        ? scale_steps_rounded(raw_steps, PRISM_MS_MULTIPLIER)
        : raw_steps;
}

long motor_get_step(int stp_index) {
    switch (stp_index) {
        case STP_PRISM:  return prism_to_user_steps(prismMotor.currentPosition());
        case STP_MATRIX:
        case STP_X:      return matrixX.currentPosition();
        case STP_Y:      return matrixY.currentPosition();
        default:         return 0;
    }
}

long motor_get_target(int stp_index) {
    switch (stp_index) {
        case STP_PRISM:  return prism_to_user_steps(prismMotor.targetPosition());
        case STP_MATRIX:
        case STP_X:      return matrixX.targetPosition();
        case STP_Y:      return matrixY.targetPosition();
        default:         return 0;
    }
}

float motor_get_speed(int stp_index) {
    switch (stp_index) {
        case STP_PRISM:  return prismMotor.maxSpeed();
        case STP_MATRIX:
        case STP_X:      return matrixX.maxSpeed();
        case STP_Y:      return matrixY.maxSpeed();
        default:         return 0.0f;
    }
}

// Чтение энкодера с направленным гистерезисом (подавляет дребезг +-1 тик при развороте).
long motor_get_encoder(void) {
    long raw = prismEncoder.read();
    long diff = raw - enc_filter.pos;
    if (diff == 0) {
        return enc_filter.pos;
    }

    int dir = (diff > 0) ? 1 : -1;
    long abs_diff = (diff > 0) ? diff : -diff;
    if (dir == enc_filter.last_dir || abs_diff >= ENC_HYSTERESIS) {
        enc_filter.pos = raw;
        enc_filter.last_dir = dir;
    }
    return enc_filter.pos;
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
