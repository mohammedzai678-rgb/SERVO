/**
 * @file    uart_cmd.c
 * @brief   Interrupt-driven UART RX ring buffer and ASCII command parser.
 *          See uart_cmd.h for the command list.
 */

#include "uart_cmd.h"
#include "servo.h"
#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* -------------------------------------------------------------------------- */
/* Module state                                                               */
/* -------------------------------------------------------------------------- */
static UART_HandleTypeDef *s_huart   = NULL;
static uint8_t             s_rx_byte = 0U;

/* Single-producer (ISR) / single-consumer (main loop) ring buffer */
static volatile uint8_t  s_ring[UART_CMD_RX_BUF_SIZE];
static volatile uint16_t s_ring_head = 0U;
static volatile uint16_t s_ring_tail = 0U;

static char     s_line[UART_CMD_LINE_MAX_LEN];
static uint16_t s_line_len      = 0U;
static bool     s_line_overflow = false;

/* Speed used for all UART-commanded moves (changed with "V<dps>") */
static float s_speed_dps = UART_CMD_DEFAULT_SPEED_DPS;

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */
static void send_reply(const char *msg)
{
    if (s_huart == NULL) {
        return;
    }
    HAL_UART_Transmit(s_huart, (const uint8_t *)msg, (uint16_t)strlen(msg), 50U);
}

static void reply_ok(void)  { send_reply("OK\r\n"); }
static void reply_err(void) { send_reply("ERR\r\n"); }

/**
 * @brief  Parse an unsigned decimal integer from *pp, advancing *pp past it.
 * @return true if at least one digit was read and the value is <= max_val.
 */
static bool parse_uint(const char **pp, long max_val, long *out)
{
    const char *p = *pp;
    if (!isdigit((unsigned char)*p)) {
        return false;
    }
    long val = 0L;
    while (isdigit((unsigned char)*p)) {
        val = (val * 10L) + (long)(*p - '0');
        if (val > max_val) {
            return false;
        }
        p++;
    }
    *out = val;
    *pp  = p;
    return true;
}

/** @brief  Parse a whole-string angle "0".."180" with nothing after it. */
static bool parse_angle_arg(const char *str, long *out_angle)
{
    const char *p = str;
    if (!parse_uint(&p, 180L, out_angle)) {
        return false;
    }
    return (*p == '\0');
}

static bool str_ieq(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) {
            return false;
        }
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

/** @brief  Single-servo angle command helper for B/S/E/G. */
static void cmd_single(servo_id_t id, const char *arg)
{
    long angle = 0L;
    if (!parse_angle_arg(arg, &angle)) {
        reply_err();
        return;
    }
    servo_demo_stop();
    servo_move_smooth(id, (float)angle, s_speed_dps);
    reply_ok();
}

/** @brief  "A<b>,<s>,<e>,<c>": move all four servos at once. */
static void cmd_all(const char *arg)
{
    long vals[SERVO_COUNT];
    const char *p = arg;

    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        if (!parse_uint(&p, 180L, &vals[i])) {
            reply_err();
            return;
        }
        if (i < ((uint32_t)SERVO_COUNT - 1U)) {
            if (*p != ',') {
                reply_err();
                return;
            }
            p++;
        }
    }
    if (*p != '\0') {
        reply_err();
        return;
    }

    servo_demo_stop();
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        servo_move_smooth((servo_id_t)i, (float)vals[i], s_speed_dps);
    }
    reply_ok();
}

/** @brief  "?": report current angles as "P<b>,<s>,<e>,<c>". */
static void cmd_query(void)
{
    char buf[40];
    snprintf(buf, sizeof(buf), "P%d,%d,%d,%d\r\n",
             (int)(servo_get_angle(SERVO_BASE) + 0.5f),
             (int)(servo_get_angle(SERVO_SHOULDER) + 0.5f),
             (int)(servo_get_angle(SERVO_ELBOW) + 0.5f),
             (int)(servo_get_angle(SERVO_CLAW) + 0.5f));
    send_reply(buf);
    reply_ok();
}

static void execute_line(const char *line)
{
    if (str_ieq(line, "STOP") || str_ieq(line, "X")) {
        servo_demo_stop();
        servo_stop_all();
        reply_ok();
        return;
    }

    char cmd = (char)toupper((unsigned char)line[0]);
    const char *arg = &line[1];

    switch (cmd) {
    case 'B': cmd_single(SERVO_BASE, arg);     break;
    case 'S': cmd_single(SERVO_SHOULDER, arg); break;
    case 'E': cmd_single(SERVO_ELBOW, arg);    break;
    case 'G': cmd_single(SERVO_CLAW, arg);     break;
    case 'A': cmd_all(arg);                    break;

    case 'C':
        if (strcmp(arg, "0") == 0) {
            servo_demo_stop();
            servo_move_smooth(SERVO_CLAW, SERVO_CLAW_CLOSED_DEG, s_speed_dps);
            reply_ok();
        } else if (strcmp(arg, "1") == 0) {
            servo_demo_stop();
            servo_move_smooth(SERVO_CLAW, SERVO_CLAW_OPEN_DEG, s_speed_dps);
            reply_ok();
        } else {
            reply_err();
        }
        break;

    case 'V': {
        long speed = 0L;
        const char *p = arg;
        if (parse_uint(&p, (long)UART_CMD_MAX_SPEED_DPS, &speed) && *p == '\0' && speed > 0L) {
            s_speed_dps = (float)speed;
            reply_ok();
        } else {
            reply_err();
        }
        break;
    }

    case 'H':
        if (*arg != '\0') {
            reply_err();
            return;
        }
        servo_demo_stop();
        servo_home(SERVO_HOME_SPEED_DPS);
        reply_ok();
        break;

    case 'D':
        if (strcmp(arg, "1") == 0) {
            servo_demo_start();
            reply_ok();
        } else if (strcmp(arg, "0") == 0) {
            servo_demo_stop();
            reply_ok();
        } else {
            reply_err();
        }
        break;

    case '?':
        if (*arg != '\0') {
            reply_err();
            return;
        }
        cmd_query();
        break;

    default:
        reply_err();
        break;
    }
}

/* -------------------------------------------------------------------------- */
/* Public API & HAL callbacks                                                 */
/* -------------------------------------------------------------------------- */
void uart_cmd_init(UART_HandleTypeDef *huart)
{
    s_huart         = huart;
    s_ring_head     = 0U;
    s_ring_tail     = 0U;
    s_line_len      = 0U;
    s_line_overflow = false;
    s_speed_dps     = UART_CMD_DEFAULT_SPEED_DPS;

    if (s_huart != NULL) {
        HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
    }
}

void uart_cmd_process(void)
{
    while (s_ring_tail != s_ring_head) {
        uint8_t ch = s_ring[s_ring_tail];
        s_ring_tail = (uint16_t)((s_ring_tail + 1U) & (UART_CMD_RX_BUF_SIZE - 1U));

        /* Ignore CR so both "\n" and "\r\n" line endings work. */
        if (ch == '\r') {
            continue;
        }

        if (ch == '\n') {
            if (s_line_overflow) {
                reply_err();
            } else if (s_line_len > 0U) {
                s_line[s_line_len] = '\0';
                execute_line(s_line);
            }
            s_line_len      = 0U;
            s_line_overflow = false;
            continue;
        }

        if (!s_line_overflow) {
            if (s_line_len < (UART_CMD_LINE_MAX_LEN - 1U)) {
                s_line[s_line_len++] = (char)ch;
            } else {
                s_line_overflow = true;
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }

    uint16_t next_head = (uint16_t)((s_ring_head + 1U) & (UART_CMD_RX_BUF_SIZE - 1U));
    if (next_head != s_ring_tail) {
        s_ring[s_ring_head] = s_rx_byte;
        s_ring_head = next_head;
    }

    /* Re-arm single-byte interrupt reception. */
    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }

    /* Recover reception after framing/overrun/noise errors. */
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}
