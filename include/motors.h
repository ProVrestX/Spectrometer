#ifndef MOTORS_H
#define MOTORS_H

/**
 * @file motors.h
 * @brief Конфигурация железа и публичный API управления осями спектрометра.
 *
 * Управляемые узлы (Teensy 4.1):
 *   - Призма: 1 шаговый двигатель (с переключаемым микрошагом 1 / 1/16),
 *     аппаратный квадратурный энкодер (QuadEncoder) и два концевика (MIN/MAX).
 *   - Матрица: 2 синхронных шаговых двигателя (X и Y) с инвертированным DIR,
 *     общим концевиком MIN (в отрицательном направлении) и программными
 *     пределами хода 0..7400 шагов.
 *
 * Реализованы автоотключение драйверов (EN) при простое, неблокирующий отъезд
 * от концевиков с сохранением состояния RUN, поиск нуля (HOME / HOMEM) и
 * позиционирование призмы по энкодеру с автопереходом на микрошаг (SETPE / MOVPE).
 */

#include <Arduino.h>
#include <AccelStepper.h>
#include "QuadEncoder.h"

// --- Пины концевых выключателей (активный уровень LOW) ---
const int PRISM_MIN_SWITCH  = 4;
const int PRISM_MAX_SWITCH  = 5;
const int MATRIX_MIN_SWITCH = 6; // С внутренней подтяжкой INPUT_PULLUP

// --- Пины управления драйверами ---
const int PRISM_MOTOR_MS = 7;  // Переключение дробления шага призмы (0 = крупный, 1 = 1/16)
const int PRISM_MOTOR_EN = 10; // Включение драйвера призмы (active LOW)
const int MATRIX_X_EN    = 27; // Включение драйвера матрицы X (active LOW)
const int MATRIX_Y_EN    = 32; // Включение драйвера матрицы Y (active LOW)

// --- Пины STEP / DIR ---
const int PRISM_MOTOR_STEP = 8;
const int PRISM_MOTOR_DIR  = 9;
const int MATRIX_X_STEP    = 25;
const int MATRIX_X_DIR     = 26;
const int MATRIX_Y_STEP    = 30;
const int MATRIX_Y_DIR     = 31;

// --- Настройки аппаратного энкодера призмы ---
#define PRISM_ENC_CHANNEL           2     // Аппаратный канал QuadEncoder (1..4)
#define PRISM_ENC_PIN_A             2     // Пин фазы A энкодера призмы
#define PRISM_ENC_PIN_B             3     // Пин фазы B энкодера призмы
#define PRISM_ENC_PULLUPS           0     // Внутренняя подтяжка пинов энкодера (0 = выкл, 1 = вкл)
#define PRISM_ENC_FILTER_COUNT      7     // Аппаратный фильтр: число совпадений подряд (0..7 -> 3..10 выборок)
#define PRISM_ENC_FILTER_PERIOD     255   // Период выборки аппаратного фильтра в тактах IPBus (0..255)
#define ENC_HYSTERESIS              2L    // Программный гистерезис в тиках (2 подавляет дребезг +-1 тик, 1 = выкл)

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
#define PRISM_DEFAULT_SPEED         1000.0f // Макс. скорость мотора призмы (шаг/с)
#define PRISM_DEFAULT_ACCEL         5000.0f // Ускорение мотора призмы (шаг/с^2)
#define MATRIX_X_DEFAULT_SPEED      500.0f  // Макс. скорость мотора матрицы X (шаг/с)
#define MATRIX_X_DEFAULT_ACCEL      5000.0f // Ускорение мотора матрицы X (шаг/с^2)
#define MATRIX_Y_DEFAULT_SPEED      500.0f  // Макс. скорость мотора матрицы Y (шаг/с)
#define MATRIX_Y_DEFAULT_ACCEL      5000.0f // Ускорение мотора матрицы Y (шаг/с^2)

// --- Параметры автоотъезда от концевых выключателей ---
#define LIMIT_BACKOFF_SPEED         500.0f // Скорость автоотъезда призмы от концевика (шаг/с)
#define LIMIT_BACKOFF_TIMEOUT_MS    5000UL // Таймаут этапа автоотъезда от концевика (мс)
#define LIMIT_BACKOFF_CLEAR_MS      50UL   // Время устойчивого HIGH для защиты от дребезга (мс)

// --- Параметры поиска нуля призмы (HOME) ---
#define HOMING_APPROACH_SPEED       (-1500.0f) // Скорость поиска концевика MIN (шаг/с)
#define HOMING_APPROACH_TIMEOUT_MS  60000UL    // Таймаут движения к концевику MIN (мс)
#define HOMING_FINE_SPEED           500.0f     // Скорость точного доезда до первого тика энкодера (шаг/с)
#define HOMING_FINE_TIMEOUT_MS      3000UL     // Таймаут точного доезда (мс)
#define HOMING_TARGET_ENC_POS       1L         // Целевая позиция энкодера перед финальным обнулением (тики)

// --- Параметры позиционирования призмы по энкодеру (SETPE / MOVPE) ---
#define PRISM_ENC_FINE_ZONE         1L     // Зона перехода на микрошаг 1/16 у цели (тики)
#define PRISM_ENC_FINE_SPEED        500.0f // Скорость точного доезда в зоне микрошага (шаг/с)
#define PRISM_ENC_STALL_TIMEOUT_MS  2000UL // Таймаут отсутствия изменения энкодера при движении (мс)

// --- Программные пределы перемещения матрицы ---
#define MATRIX_POS_MIN                     0L    // Минимальная позиция матрицы (у концевика, шаги)
#define MATRIX_POS_MAX                     7400L // Максимальная позиция матрицы (шаги)

// --- Параметры поиска нуля матрицы (HOMEM) ---
#define MATRIX_HOMING_APPROACH_SPEED       (-2000.0f) // Скорость поиска концевика (отрицательное направление, шаг/с)
#define MATRIX_HOMING_APPROACH_TIMEOUT_MS  15000UL    // Таймаут движения к концевику (мс)
#define MATRIX_LIMIT_BACKOFF_SPEED         1000.0f    // Скорость отъезда от концевика (положительное направление, шаг/с)
#define MATRIX_LIMIT_BACKOFF_STEPS         500L       // Дополнительный отъезд после размыкания концевика (шаги)

// --- Целевые оси для общих функций управления ---
enum {
    STP_PRISM  = 0,
    STP_MATRIX = 1,
    STP_X      = 2,
    STP_Y      = 3
};

// --- Объекты и общее состояние ---
extern AccelStepper prismMotor;
extern AccelStepper matrixX;
extern AccelStepper matrixY;
extern QuadEncoder prismEncoder;
extern int run_flag; // 1 = выполнение движений разрешено, 0 = остановлено

// --- Инициализация и главный цикл ---
void motor_init(void);           // Настройка пинов, драйверов, энкодера и параметров по умолчанию
void motor_start(void);          // Разрешение движения (RUN 1); включает нужные драйверы
void motor_stop(void);           // Выключение драйверов и сброс RUN 0 (цели шагов сохраняются)
void motor_emergency_stop(void); // Немедленный сброс всех целей + motor_stop()
void motor_update(void);         // Неблокирующее обновление концевиков, питания и шагов (в loop())

// --- Поиск нуля (блокирующие с опросом STOP через serial_poll()) ---
bool motor_home_prism(void);     // 4 этапа: подход к MIN -> сход -> обнуление -> точный доезд по энкодеру
bool motor_home_matrix(void);    // 3 этапа: подход к MIN -> сход -> отъезд на 500 шагов и обнуление

// --- Управление движением и параметрами ---
void motor_set_step(int stp_index, long target);  // Абсолютная цель в пользовательских шагах
void motor_move_step(int stp_index, long delta);  // Относительное смещение в пользовательских шагах
void motor_set_encoder(long target);              // Абсолютная цель призмы по энкодеру (тики)
void motor_move_encoder(long delta);              // Относительное смещение призмы по энкодеру (тики)
void motor_zero(int stp_index);                   // Обнуление текущей координаты оси (и энкодера для призмы)
void motor_set_speed(int stp_index, float speed); // Установка максимальной скорости (шаг/с)
void motor_set_accel(int stp_index, float accel); // Установка ускорения (шаг/с^2)
void motor_set_ms(int state);                     // Режим микрошага призмы (0/1) с пересчётом координат

// --- Чтение состояния ---
long  motor_get_step(int stp_index);     // Текущая позиция (пользовательские шаги)
long  motor_get_target(int stp_index);   // Целевая позиция (пользовательские шаги)
float motor_get_speed(int stp_index);    // Заданная максимальная скорость (шаг/с)
long  motor_get_encoder(void);           // Отфильтрованное показание энкодера призмы (тики)
int   motor_check_switch_min(void);      // Уровень концевика призмы MIN (0 = нажат, 1 = отпущен)
int   motor_check_switch_max(void);      // Уровень концевика призмы MAX (0 = нажат, 1 = отпущен)
int   motor_check_switch_matrix_min(void); // Уровень концевика матрицы MIN (0 = нажат, 1 = отпущен)

#endif // MOTORS_H
