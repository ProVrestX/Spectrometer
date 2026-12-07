#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cmd.h"
#include "motors.h"

#define CMD_MESG_SIZE   192 // Размер буфера для формирования текстового ответа (байт)
#define PARSE_BASE_DEC  10  // Основание десятичной системы счисления для strtol

static const char IDENTITY[] = "Lab_ust_Spectrometer interface v. 1.0 (C) 2026";

static char mesg[CMD_MESG_SIZE] = {0};
static int mesg_len = 0;

// --------------------------------------------------------------------------
static bool parse_long_arg(const char *args, long *out_val);
static const char *axis_name(int stp_index);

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

static Cmd_t commands[CMD_COUNT] = {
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

static bool cmd_matches(const char *token, size_t token_len, const char *cmd_name) {
    return token_len == strlen(cmd_name) && strncmp(token, cmd_name, token_len) == 0;
}

void process_cmd(char *cmd) {
    char *cmd_ptr = NULL;
    char *cmd_token = strtok_r(cmd, "\r\n", &cmd_ptr);

    while (cmd_token) {
        while (*cmd_token == ' ' || *cmd_token == '\t') {
            cmd_token++;
        }

        if (*cmd_token != '\0') {
            uint8_t cmd_found = 0;
            size_t cmd_len = strcspn(cmd_token, " \t");

            for (uint8_t i = 0; i < CMD_COUNT; ++i) {
                if (cmd_matches(cmd_token, cmd_len, commands[i].text_cmd)) {
                    if (commands[i].handler) {
                        commands[i].handler(cmd_token + cmd_len, commands[i].context);
                    }
                    cmd_found = 1;
                    break;
                }
            }

            if (!cmd_found) {
                mesg_len = snprintf(mesg, sizeof(mesg), "Unknown command: %s\r\n", cmd_token);
                if (mesg_len > 0) {
                    Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
                }
            }
        }

        cmd_token = strtok_r(NULL, "\r\n", &cmd_ptr);
    }
}

// --------------------------------------------------------------------------
static bool parse_long_arg(const char *args, long *out_val) {
    if (args == NULL || args[0] == '\0') {
        Serial.println("**Error**: Invalid argument!");
        return false;
    }

    char *endptr = NULL;
    long value = strtol(args, &endptr, PARSE_BASE_DEC);
    if (endptr == args) {
        Serial.println("**Error**: Invalid argument!");
        return false;
    }

    while (*endptr != '\0') {
        if (!isspace((unsigned char)*endptr)) {
            Serial.println("**Error**: Invalid argument!");
            return false;
        }
        endptr++;
    }

    *out_val = value;
    return true;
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
static void cmd_identity(char *args, void *context) {
    (void)args;
    (void)context;
    Serial.println(IDENTITY);
}

// --------------------------------------------------------------------------
static void cmd_ping(char *args, void *context) {
    (void)args;
    (void)context;
    Serial.println("ping");
}

// --------------------------------------------------------------------------
static void cmd_read(char *args, void *context) {
    (void)args;
    (void)context;

    long enc = motor_get_encoder();
    long p_pos = motor_get_step(STP_PRISM);
    long x_pos = motor_get_step(STP_X);
    long y_pos = motor_get_step(STP_Y);
    int min_sw = motor_check_switch_min();
    int max_sw = motor_check_switch_max();
    int mat_sw = motor_check_switch_matrix_min();

    mesg_len = snprintf(
        mesg,
        sizeof(mesg),
        "P=%ld (ENC=%ld, spd=%.1f), X=%ld (spd=%.1f), Y=%ld (spd=%.1f), RUN=%d, SW_MIN=%d, SW_MAX=%d, SW_MAT=%d\r\n",
        p_pos, enc, motor_get_speed(STP_PRISM),
        x_pos, motor_get_speed(STP_X),
        y_pos, motor_get_speed(STP_Y),
        run_flag, min_sw, max_sw, mat_sw
    );
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_init(char *args, void *context) {
    (void)args;
    (void)context;
    motor_init();
    Serial.println("Motors initialized.");
}

// --------------------------------------------------------------------------
static void cmd_pos(char *args, void *context) {
    (void)args;
    (void)context;

    long enc = motor_get_encoder();
    long cur = motor_get_step(STP_PRISM);
    long tgt = motor_get_target(STP_PRISM);

    mesg_len = snprintf(
        mesg,
        sizeof(mesg),
        "PRISM ENC: %ld, STEP: %ld, TARGET: %ld\r\n",
        enc, cur, tgt
    );
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_set(char *args, void *context) {
    int stp_index = (int)(intptr_t)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }

    motor_set_step(stp_index, value);

    mesg_len = snprintf(mesg, sizeof(mesg), "Set %s target = %ld\r\n", axis_name(stp_index), value);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_move(char *args, void *context) {
    int stp_index = (int)(intptr_t)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }

    motor_move_step(stp_index, value);

    mesg_len = snprintf(mesg, sizeof(mesg), "Move %s delta = %ld\r\n", axis_name(stp_index), value);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_set_enc(char *args, void *context) {
    (void)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }

    motor_set_encoder(value);

    mesg_len = snprintf(mesg, sizeof(mesg), "Set Prism encoder target = %ld\r\n", value);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_move_enc(char *args, void *context) {
    (void)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }

    motor_move_encoder(value);

    mesg_len = snprintf(mesg, sizeof(mesg), "Move Prism encoder delta = %ld\r\n", value);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_zero(char *args, void *context) {
    (void)args;
    int stp_index = (int)(intptr_t)context;

    motor_zero(stp_index);

    mesg_len = snprintf(mesg, sizeof(mesg), "Zero %s position\r\n", axis_name(stp_index));
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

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

    mesg_len = snprintf(mesg, sizeof(mesg), "Set %s max speed = %ld\r\n", axis_name(stp_index), value);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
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

    mesg_len = snprintf(mesg, sizeof(mesg), "Set %s accel = %ld\r\n", axis_name(stp_index), value);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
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

    mesg_len = snprintf(mesg, sizeof(mesg), "Run: %d\r\n", run_flag);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_stop(char *args, void *context) {
    (void)args;
    (void)context;

    motor_emergency_stop();
    Serial.println("All motors stopped.");
}

// --------------------------------------------------------------------------
static void cmd_ms(char *args, void *context) {
    (void)context;
    long value = 0;
    if (!parse_long_arg(args, &value)) {
        return;
    }

    int state = (value != 0) ? 1 : 0;
    motor_set_ms(state);

    mesg_len = snprintf(mesg, sizeof(mesg), "Prism MS = %d\r\n", state);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_switches(char *args, void *context) {
    (void)args;
    (void)context;

    int min_sw = motor_check_switch_min();
    int max_sw = motor_check_switch_max();
    int mat_sw = motor_check_switch_matrix_min();

    mesg_len = snprintf(mesg, sizeof(mesg), "SW_MIN=%d, SW_MAX=%d, SW_MAT=%d\r\n", min_sw, max_sw, mat_sw);
    if (mesg_len > 0) {
        Serial.write((const uint8_t *)mesg, (size_t)mesg_len);
    }
}

// --------------------------------------------------------------------------
static void cmd_home(char *args, void *context) {
    (void)args;
    int stp_index = (int)(intptr_t)context;

    if (stp_index == STP_MATRIX) {
        Serial.println("Homing matrix...");
        if (motor_home_matrix()) {
            Serial.println("Matrix homing complete.");
        } else if (!run_flag) {
            Serial.println("Matrix homing stopped.");
        } else {
            Serial.println("ERROR: Matrix homing timeout.");
        }
    } else {
        Serial.println("Homing prism...");
        if (motor_home_prism()) {
            Serial.println("Prism homing complete.");
        } else if (!run_flag) {
            Serial.println("Prism homing stopped.");
        } else {
            Serial.println("ERROR: Prism homing timeout.");
        }
    }
}

// --------------------------------------------------------------------------
#define HELP_INDENT     15 // Ширина колонки с именем команды в выводе HELP (символов)
#define HELP_MIN_SPACES 2  // Минимальный отступ между именем команды и описанием в HELP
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
        for (int i = 0; i < CMD_COUNT; i++) {
            if (cmd_matches(args, arg_len, commands[i].text_cmd)) {
                print_help_entry(&commands[i]);
                return;
            }
        }
        Serial.println("Unknown command for HELP.");
    } else {
        for (int i = 0; i < CMD_COUNT; i++) {
            print_help_entry(&commands[i]);
        }
    }
}
