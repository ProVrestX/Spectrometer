/**
 * @file main.cpp
 * @brief Точка входа прошивки спектрометра для Teensy 4.1.
 *
 * Жизненный цикл:
 *   - setup(): открывает Serial (115200 бод) и инициализирует моторы/энкодер.
 *   - loop(): непрерывно отправляет изменения позиции энкодера ("POS: <тики>"),
 *     неблокирующе читает текстовые команды из Serial и обновляет состояние осей.
 */

#include <Arduino.h>
#include "motors.h"
#include "cmd.h"

#define SERIAL_BAUD_RATE 115200 // Скорость обмена данными по Serial (бод)
#define CMD_BUF_SIZE     128    // Максимальная длина одной входящей команды (байт)

static char cmd_buf[CMD_BUF_SIZE];
static size_t cmd_idx = 0;
static long old_position = 0; // Последнее отправленное показание энкодера

// Неблокирующее накопление строки из Serial до CR/LF и передача в парсер команд.
void serial_poll(void) {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (c == '\r' || c == '\n') {
            if (cmd_idx > 0) {
                // Копируем команду в локальный буфер, чтобы вложенный вызов serial_poll()
                // внутри HOME/HOMEM (для обработки STOP) не перезаписал разбираемую строку.
                char line[CMD_BUF_SIZE];
                cmd_buf[cmd_idx] = '\0';
                memcpy(line, cmd_buf, cmd_idx + 1);
                cmd_idx = 0;
                process_cmd(line);
            }
        } else if (cmd_idx < sizeof(cmd_buf) - 1) {
            cmd_buf[cmd_idx++] = c;
        } else {
            // Защита от переполнения: отбрасываем остаток строки до перевода строки.
            cmd_idx = 0;
            Serial.println("**Error**: Command too long!");
            while (Serial.available() > 0) {
                char drop = (char)Serial.read();
                if (drop == '\r' || drop == '\n') {
                    break;
                }
            }
        }
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    motor_init();
}

void loop() {
    // Потоковая телеметрия энкодера: отправляем только при фактическом изменении.
    long new_position = motor_get_encoder();
    if (new_position != old_position) {
        Serial.print("POS: ");
        Serial.println(new_position);
        old_position = new_position;
    }

    serial_poll();
    motor_update();
}
