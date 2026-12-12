#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>
#include <AccelStepper.h>
#include "QuadEncoder.h"

// --- Пины концевых выключателей ---
const int PRISM_MIN_SWITCH = 4;
const int PRISM_MAX_SWITCH = 5;
const int MATRIX_MIN_SWITCH = 6;

// --- Пины управления драйверами ---
const int PRISM_MOTOR_MS = 7;
const int PRISM_MOTOR_EN = 10;
const int MATRIX_X_EN = 27;
const int MATRIX_Y_EN = 32;

// --- Пины STEP / DIR ---
const int PRISM_MOTOR_STEP = 8;
const int PRISM_MOTOR_DIR = 9;
const int MATRIX_X_STEP = 25;
const int MATRIX_X_DIR = 26;
const int MATRIX_Y_STEP = 30;
const int MATRIX_Y_DIR = 31;

// --- Настройки аппаратного энкодера призмы ---
#define PRISM_ENC_CHANNEL           2     // Аппаратный канал QuadEncoder (1..4)
#define PRISM_ENC_PIN_A             2     // Пин фазы A энкодера призмы
#define PRISM_ENC_PIN_B             3     // Пин фазы B энкодера призмы
#define PRISM_ENC_PULLUPS           0     // Внутренняя подтяжка пинов энкодера (0 = выкл, 1 = вкл)
#define PRISM_ENC_FILTER_COUNT      7     // Аппаратный фильтр энкодера: число совпадений подряд (0..7 -> 3..10 выборок)
#define PRISM_ENC_FILTER_PERIOD     255   // Период выборки аппаратного фильтра энкодера в тактах IPBus (0..255)
#define ENC_HYSTERESIS              2L    // Программный гистерезис энкодера в тиках (2 подавляет дребезг +-1 тик, 1 = выкл)

// --- Уровни управления драйверами и режимы микрошага ---
#define DRIVER_EN_ON                0     // Уровень включения драйвера на пине EN (active LOW)
#define DRIVER_EN_OFF               1     // Уровень выключения драйвера на пине EN
#define PRISM_MS_COARSE             0     // Крупный шаг мотора призмы (состояние пина MS = 0)
#define PRISM_MS_FINE               1     // Дробный микрошаг мотора призмы (состояние пина MS = 1)
#define PRISM_MS_MULTIPLIER         16L   // Множитель шагов призмы при MS1=MS2=MS3=1 (дробление 1/16 шага)

// --- Автоотключение драйверов при простое ---
#define MOTOR_IDLE_DISABLE_MS       200UL // Задержка отключения EN после остановки мотора (мс; 0 = сразу)
#define DRIVER_WAKEUP_US            5U    // Пауза после включения EN перед первым импульсом STEP (мкс)

// --- Скорости и ускорения по умолчанию ---
#define PRISM_DEFAULT_SPEED         1000.0f // Максимальная скорость мотора призмы по умолчанию (шаг/с)
#define PRISM_DEFAULT_ACCEL         5000.0f // Ускорение мотора призмы по умолчанию (шаг/с^2)
#define MATRIX_X_DEFAULT_SPEED      500.0f // Максимальная скорость мотора матрицы X по умолчанию (шаг/с)
#define MATRIX_X_DEFAULT_ACCEL      5000.0f // Ускорение мотора матрицы X по умолчанию (шаг/с^2)
#define MATRIX_Y_DEFAULT_SPEED      500.0f // Максимальная скорость мотора матрицы Y по умолчанию (шаг/с)
#define MATRIX_Y_DEFAULT_ACCEL      5000.0f // Ускорение мотора матрицы Y по умолчанию (шаг/с^2)

// --- Параметры автоотъезда от концевых выключателей ---
#define LIMIT_BACKOFF_SPEED         500.0f // Скорость автоотъезда от концевого выключателя (шаг/с)
#define LIMIT_BACKOFF_TIMEOUT_MS    5000UL // Таймаут автоотъезда от концевого выключателя (мс)
#define LIMIT_BACKOFF_CLEAR_MS      50UL  // Время доезда после размыкания концевика для защиты от дребезга (мс)

// --- Параметры поиска нуля призмы (HOME) ---
#define HOMING_APPROACH_SPEED       (-1500.0f) // Скорость поиска концевика MIN (шаг/с)
#define HOMING_APPROACH_TIMEOUT_MS  60000UL   // Таймаут движения к концевику MIN при поиске нуля (мс)
#define HOMING_FINE_SPEED           500.0f    // Скорость точного доезда до первого тика энкодера (шаг/с)
#define HOMING_FINE_TIMEOUT_MS      3000UL    // Таймаут точного доезда до первого тика энкодера (мс)
#define HOMING_TARGET_ENC_POS       1L        // Целевая позиция энкодера перед финальным обнулением (тики)

// --- Параметры позиционирования призмы по энкодеру (SETPE / MOVPE) ---
#define PRISM_ENC_FINE_ZONE         1L      // Зона перехода на микрошаг 1/16 при приближении к цели (тики)
#define PRISM_ENC_FINE_SPEED        500.0f  // Скорость точного доезда в зоне микрошага (шаг/с)
#define PRISM_ENC_STALL_TIMEOUT_MS  2000UL  // Таймаут отсутствия изменения энкодера при движении (мс)

// --- Программные пределы перемещения матрицы ---
#define MATRIX_POS_MIN                     0L         // Минимальная позиция матрицы (у концевика, шаги)
#define MATRIX_POS_MAX                     7400L      // Максимальная позиция матрицы (шаги)

// --- Параметры поиска нуля матрицы (HOMEM) ---
#define MATRIX_HOMING_APPROACH_SPEED       (-2000.0f) // Скорость поиска концевика матрицы (отрицательное направление, шаг/с)
#define MATRIX_HOMING_APPROACH_TIMEOUT_MS  15000UL    // Таймаут движения к концевику матрицы при поиске нуля (мс)
#define MATRIX_LIMIT_BACKOFF_SPEED         1000.0f    // Скорость отъезда от концевика матрицы (положительное направление, шаг/с)
#define MATRIX_LIMIT_BACKOFF_STEPS         500L      // Отъезд от концевика матрицы после его размыкания (шаги)

// --- Целевые оси ---
enum {
    STP_PRISM = 0,
    STP_MATRIX = 1,
    STP_X = 2,
    STP_Y = 3
};

// --- Объекты и состояние ---
extern AccelStepper prismMotor;
extern AccelStepper matrixX;
extern AccelStepper matrixY;
extern QuadEncoder prismEncoder;
extern int run_flag;

// --- Инициализация и цикл обновления ---
void motor_init(void);
void motor_start(void);
void motor_stop(void);
void motor_emergency_stop(void);
void motor_update(void);

// --- Поиск нуля ---
bool motor_home_prism(void);
bool motor_home_matrix(void);

// --- Управление движением и параметрами ---
void motor_set_step(int stp_index, long target);
void motor_move_step(int stp_index, long delta);
void motor_set_encoder(long target);
void motor_move_encoder(long delta);
void motor_zero(int stp_index);
void motor_set_speed(int stp_index, float speed);
void motor_set_accel(int stp_index, float accel);
void motor_set_ms(int state);

// --- Чтение состояния ---
long motor_get_step(int stp_index);
long motor_get_target(int stp_index);
float motor_get_speed(int stp_index);
long motor_get_encoder(void);
int motor_check_switch_min(void);
int motor_check_switch_max(void);
int motor_check_switch_matrix_min(void);

#endif // MOTORS_H
