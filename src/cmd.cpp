/**
 * @file cmd.cpp
 * @brief Парсер и таблица обработчиков текстовых команд Serial.
 *
 * Формат запроса: <КОМАНДА>[ <ЦЕЛЫЙ_АРГУМЕНТ>]\n (или \r\n).
 * Все зарегистрированные команды (24 шт.) сведены в таблицу commands[].
 */

#include <ctype.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cmd.h"
#include "motors.h"

#define CMD_MESG_SIZE   192 // Размер локального буфера для форматирования ответа (байт)
#define PARSE_BASE_DEC  10  // Основание системы счисления при разборе аргументов (strtol)
#define HELP_INDENT     15  // Ширина колонки имени команды в выводе HELP (символов)
#define HELP_MIN_SPACES 2   // Минимальный пробел между именем команды и описанием

static const char IDENTITY[] = "Lab_ust_Spectrometer interface v. 1.0 (C) 2026";

typedef void (*cmd_handler_t)(char *args, void *context);

typedef struct {
    const char *text_cmd;
    cmd_handler_t handler;
    void *context; // Необязательный параметр обработчика (например, индекс оси STP_*)
    const char *text_help;
} Cmd_t;

// --------------------------------------------------------------------------
// Объявления обработчиков и таблица команд
// --------------------------------------------------------------------------
static void cmd_identity(char *args, void *context);
static void cmd_read(char *args, void *context);
static void cmd_init(char *args, void *context);
static void cmd_pos(char *args, void *context);
static void cmd_set(char *args, void *context);
static void cmd_move(char *args, void *context);
static void cmd_set_enc(char *args, void *context);
static void cmd_move_enc(char *args, void *context);
static void cmd_zero(char *args, void *context);
static void cmd_speed(char *args, void *context);
static void cmd_accel(char *args, void *context);
static void cmd_run(char *args, void *context);
static void cmd_stop(char *args, void *context);
static void cmd_ms(char *args, void *context);
static void cmd_switches(char *args, void *context);
static void cmd_home(char *args, void *context);
static void cmd_ping(char *args, void *context);
static void cmd_help(char *args, void *context);

static const Cmd_t commands[] = {
    {"*IDN?",  cmd_identity, NULL,               "Get board identity"},
    {"READ?",  cmd_read,     NULL,               "Read full state (motors, encoder, switches)"},
    {"INIT",   cmd_init,     NULL,               "Init motors and encoder"},
    {"POS?",   cmd_pos,      NULL,               "Read prism encoder and stepper position"},
    {"SETP",   cmd_set,      (void *)STP_PRISM,  "Set absolute prism position (steps)"},
    {"SETPE",  cmd_set_enc,  NULL,               "Set absolute prism position by encoder (ticks)"},
    {"SETM",   cmd_set,      (void *)STP_MATRIX, "Set absolute matrix X and Y position (steps)"},
    {"MOVP",   cmd_move,     (void *)STP_PRISM,  "Move prism relative (steps)"},
    {"MOVPE",  cmd_move_enc, NULL,               "Move prism relative by encoder (ticks)"},
    {"MOVM",   cmd_move,     (void *)STP_MATRIX, "Move matrix X and Y relative (steps)"},
    {"ZEROP",  cmd_zero,     (void *)STP_PRISM,  "Zero prism motor and encoder position"},
    {"ZEROM",  cmd_zero,     (void *)STP_MATRIX, "Zero matrix X and Y motor positions"},
    {"SPEEDP", cmd_speed,    (void *)STP_PRISM,  "Set prism max speed (step/sec)"},
    {"SPEEDM", cmd_speed,    (void *)STP_MATRIX, "Set matrix X and Y max speed (step/sec)"},
    {"ACCELP", cmd_accel,    (void *)STP_PRISM,  "Set prism acceleration (step/sec^2)"},
    {"ACCELM", cmd_accel,    (void *)STP_MATRIX, "Set matrix X and Y acceleration (step/sec^2)"},
    {"RUN",    cmd_run,      NULL,               "Enable (1) or disable (0) motor drivers"},
    {"STOP",   cmd_stop,     NULL,               "Emergency stop all motors and disable drivers"},
    {"MS",     cmd_ms,       NULL,               "Set prism microstep pin (0/1)"},
    {"SW?",    cmd_switches, NULL,               "Read prism and matrix limit switches"},
    {"HOME",   cmd_home,     (void *)STP_PRISM,  "Home prism using MIN limit switch"},
    {"HOMEM",  cmd_home,     (void *)STP_MATRIX, "Home matrix using MATRIX_MIN limit switch"},
    {"PING",   cmd_ping,     NULL,               "Reply with ping"},
    {"HELP",   cmd_help,     NULL,               "Print help"}
};

static const size_t CMD_COUNT = sizeof(commands) / sizeof(commands[0]);

// --------------------------------------------------------------------------
// Вспомогательные функции
// --------------------------------------------------------------------------

// Форматированная отправка строки ответа в Serial через локальный буфер.
__attribute__((format(printf, 1, 2)))
static void replyf(const char *fmt, ...) {
    char buf[CMD_MESG_SIZE];
    va_list ap;
    va_start(ap, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (len > 0) {
        size_t n = ((size_t)len < sizeof(buf)) ? (size_t)len : (sizeof(buf) - 1);
        Serial.write((const uint8_t *)buf, n);
    }
}

static bool cmd_matches(const char *token, size_t token_len, const char *cmd_name) {
    return token_len == strlen(cmd_name) && strncmp(token, cmd_name, token_len) == 0;
}

// Разбор обязательного целого десятичного аргумента; лишние символы запрещены.
static bool parse_long_arg(const char *args, long *out_val) {
    if (args != NULL && args[0] != '\0') {
        char *endptr = NULL;
        long value = strtol(args, &endptr, PARSE_BASE_DEC);
        if (endptr != args) {
            while (*endptr != '\0' && isspace((unsigned char)*endptr)) {
                endptr++;
            }
            if (*endptr == '\0') {
                *out_val = value;
                return true;
            }
        }
    }

    Serial.println("**Error**: Invalid argument!");
    return false;
}

static const char *axis_name(int stp_index) {
    switch (stp_index) {
        case STP_PRISM:  return "Prism";
        case STP_MATRIX: return "Matrix(X+Y)";
        case STP_X:      return "MatrixX";
        case STP_Y:      return "MatrixY";
        default:         return "Unknown";
    }
}

// --------------------------------------------------------------------------
// Диспетчер команд
// --------------------------------------------------------------------------
void process_cmd(char *cmd) {
    char *saveptr = NULL;
    for (char *token = strtok_r(cmd, "\r\n", &saveptr); token != NULL; token = strtok_r(NULL, "\r\n", &saveptr)) {
        while (*token == ' ' || *token == '\t') {
            token++;
        }
        if (*token == '\0') {
            continue;
        }

        size_t cmd_len = strcspn(token, " \t");
        bool found = false;
        for (size_t i = 0; i < CMD_COUNT; ++i) {
            if (cmd_matches(token, cmd_len, commands[i].text_cmd)) {
                commands[i].handler(token + cmd_len, commands[i].context);
                found = true;
                break;
            }
        }

        if (!found) {
            replyf("Unknown command: %s\r\n", token);
        }
    }
}

// --------------------------------------------------------------------------
// Служебные команды и чтение состояния
// --------------------------------------------------------------------------
static void cmd_identity(char *args, void *context) {
    (void)args;
    (void)context;
    Serial.println(IDENTITY);
}

static void cmd_ping(char *args, void *context) {
    (void)args;
    (void)context;
    Serial.println("ping");
}

static void cmd_init(char *args, void *context) {
    (void)args;
    (void)context;
    motor_init();
    Serial.println("Motors initialized.");
}

// Снимок состояния всех осей, флага RUN и всех трёх концевиков.
static void cmd_read(char *args, void *context) {
    (void)args;
    (void)context;

    replyf(
        "P=%ld (ENC=%ld, spd=%.1f), X=%ld (spd=%.1f), Y=%ld (spd=%.1f), RUN=%d, SW_MIN=%d, SW_MAX=%d, SW_MAT=%d\r\n",
        motor_get_step(STP_PRISM), motor_get_encoder(), motor_get_speed(STP_PRISM),
        motor_get_step(STP_X), motor_get_speed(STP_X),
        motor_get_step(STP_Y), motor_get_speed(STP_Y),
        run_flag,
        motor_check_switch_min(),
        motor_check_switch_max(),
        motor_check_switch_matrix_min()
    );
}

static void cmd_pos(char *args, void *context) {
    (void)args;
    (void)context;

    replyf(
        "PRISM ENC: %ld, STEP: %ld, TARGET: %ld\r\n",
        motor_get_encoder(),
        motor_get_step(STP_PRISM),
        motor_get_target(STP_PRISM)
    );
}

static void cmd_switches(char *args, void *context) {
    (void)args;
    (void)context;

    replyf(
        "SW_MIN=%d, SW_MAX=%d, SW_MAT=%d\r\n",
        motor_check_switch_min(),
        motor_check_switch_max(),
        motor_check_switch_matrix_min()
    );
}

// --------------------------------------------------------------------------
// Движение и обнуление осей
// --------------------------------------------------------------------------
static void cmd_set(char *args, void *context) {
    int stp_index = (int)(intptr_t)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    motor_set_step(stp_index, value);
    replyf("Set %s target = %ld\r\n", axis_name(stp_index), value);
}

static void cmd_move(char *args, void *context) {
    int stp_index = (int)(intptr_t)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    motor_move_step(stp_index, value);
    replyf("Move %s delta = %ld\r\n", axis_name(stp_index), value);
}

static void cmd_set_enc(char *args, void *context) {
    (void)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    motor_set_encoder(value);
    replyf("Set Prism encoder target = %ld\r\n", value);
}

static void cmd_move_enc(char *args, void *context) {
    (void)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    motor_move_encoder(value);
    replyf("Move Prism encoder delta = %ld\r\n", value);
}

static void cmd_zero(char *args, void *context) {
    (void)args;
    int stp_index = (int)(intptr_t)context;
    motor_zero(stp_index);
    replyf("Zero %s position\r\n", axis_name(stp_index));
}

// --------------------------------------------------------------------------
// Параметры движения, питание драйверов и поиск нуля
// --------------------------------------------------------------------------
static void cmd_speed(char *args, void *context) {
    int stp_index = (int)(intptr_t)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    if (value <= 0) {
        Serial.println("**Error**: Speed must be > 0!");
        return;
    }
    motor_set_speed(stp_index, (float)value);
    replyf("Set %s max speed = %ld\r\n", axis_name(stp_index), value);
}

static void cmd_accel(char *args, void *context) {
    int stp_index = (int)(intptr_t)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    if (value <= 0) {
        Serial.println("**Error**: Acceleration must be > 0!");
        return;
    }
    motor_set_accel(stp_index, (float)value);
    replyf("Set %s accel = %ld\r\n", axis_name(stp_index), value);
}

static void cmd_run(char *args, void *context) {
    (void)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    if (value != 0) {
        motor_start();
    } else {
        motor_stop();
    }
    replyf("Run: %d\r\n", run_flag);
}

static void cmd_stop(char *args, void *context) {
    (void)args;
    (void)context;
    motor_emergency_stop();
    Serial.println("All motors stopped.");
}

static void cmd_ms(char *args, void *context) {
    (void)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }
    int state = (value != 0) ? 1 : 0;
    motor_set_ms(state);
    replyf("Prism MS = %d\r\n", state);
}

static void cmd_home(char *args, void *context) {
    (void)args;
    bool is_matrix = ((int)(intptr_t)context == STP_MATRIX);
    const char *label = is_matrix ? "Matrix" : "Prism";

    Serial.println(is_matrix ? "Homing matrix..." : "Homing prism...");
    bool ok = is_matrix ? motor_home_matrix() : motor_home_prism();
    if (ok) {
        replyf("%s homing complete.\r\n", label);
    } else if (!run_flag) {
        replyf("%s homing stopped.\r\n", label);
    } else {
        replyf("ERROR: %s homing timeout.\r\n", label);
    }
}

// --------------------------------------------------------------------------
// Справка HELP
// --------------------------------------------------------------------------
static void print_help_entry(const Cmd_t *entry) {
    Serial.print(entry->text_cmd);
    int spaces = HELP_INDENT - (int)strlen(entry->text_cmd);
    if (spaces < HELP_MIN_SPACES) {
        spaces = HELP_MIN_SPACES;
    }
    for (int j = 0; j < spaces; j++) {
        Serial.print(" ");
    }
    Serial.println(entry->text_help);
}

static void cmd_help(char *args, void *context) {
    (void)context;
    Serial.println("");
    Serial.println(IDENTITY);

    if (args != NULL) {
        while (*args == ' ' || *args == '\t') {
            args++;
        }
    }

    if (args != NULL && *args != '\0') {
        size_t arg_len = strcspn(args, " \t");
        for (size_t i = 0; i < CMD_COUNT; i++) {
            if (cmd_matches(args, arg_len, commands[i].text_cmd)) {
                print_help_entry(&commands[i]);
                return;
            }
        }
        Serial.println("Unknown command for HELP.");
        return;
    }

    for (size_t i = 0; i < CMD_COUNT; i++) {
        print_help_entry(&commands[i]);
    }
}
