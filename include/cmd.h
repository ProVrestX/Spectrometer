#ifndef CMD_H
#define CMD_H

#include <Arduino.h>
#include "motors.h"

typedef void (*cmd_handler_t)(char *args, void *context);

typedef struct {
    const char *text_cmd;
    cmd_handler_t handler;
    void *context;
    const char *text_help;
} Cmd_t;

#define CMD_COUNT 21 // Общее количество зарегистрированных текстовых команд

// extern Cmd_t commands[CMD_COUNT];

void serial_poll(void);
void process_cmd(char *cmd);

#endif // CMD_H
