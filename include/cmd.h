#ifndef CMD_H
#define CMD_H

/**
 * @file cmd.h
 * @brief Текстовый командный интерфейс по Serial (UART/USB).
 *
 * Парсит входящие строки, сопоставляет имя команды с таблицей обработчиков
 * в cmd.cpp и отправляет текстовые ответы обратно в Serial.
 */

#include <Arduino.h>

// Неблокирующее чтение байт из Serial; вызывается в loop() и внутри циклов
// ожидания HOME/HOMEM, чтобы во время поиска нуля работала команда STOP.
void serial_poll(void);

// Разбор и выполнение одной или нескольких строк команд (разделитель CR/LF).
void process_cmd(char *cmd);

#endif // CMD_H
