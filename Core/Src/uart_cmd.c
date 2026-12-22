/**
 * @file    uart_cmd.c
 * @brief   Multi-UART command parser supporting BOTH the proven single-letter
 *          continuous-servo commands (L, R, U, D, F, B, O, C, S) AND dashboard
 *          smooth pulse/hold/calibration commands (J, K, KR, N, D1, STOP, !, ?).
 */

#include "uart_cmd.h"
#include "servo.h"
#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    UART_HandleTypeDef *huart;
    uint8_t             rx_byte;
    volatile uint8_t    ring[UART_CMD_RX_BUF_SIZE];
    volatile uint16_t   head;
    volatile uint16_t   tail;
    char                line[UART_CMD_LINE_MAX_LEN];
    uint16_t            line_len;
    bool                overflow;
} uart_port_t;

static uart_port_t s_ports[UART_CMD_MAX_PORTS];
static uint32_t    s_num_ports = 0U;

static uart_port_t *find_port(UART_HandleTypeDef *huart)
{
    for (uint32_t i = 0U; i < s_num_ports; i++) {
        if (s_ports[i].huart == huart) {
            return &s_ports[i];
        }
    }
    return NULL;
}

static void flush_port_rx(uart_port_t *port)
{
    if (port == NULL) {
        return;
    }
    port->tail     = port->head;
    port->line_len = 0U;
    port->overflow = false;
}

static void send_reply(UART_HandleTypeDef *huart, const char *msg)
{
    if (huart == NULL) {
        return;
    }
    HAL_UART_Transmit(huart, (const uint8_t *)msg, (uint16_t)strlen(msg), 50U);
}

static void reply_ok(UART_HandleTypeDef *huart)  { send_reply(huart, "OK\r\n"); }
static void reply_err(UART_HandleTypeDef *huart) { send_reply(huart, "ERR\r\n"); }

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

/** @brief "J<id>,<val>,<hold_ms>" -> smooth 30-step ramp 94 -> val -> hold -> 94 */
static void cmd_jog_pulse(UART_HandleTypeDef *huart, const char *arg, bool queued)
{
    long id = 0L, val = 0L, hold = 120L;
    const char *p = arg;
    if (!parse_uint(&p, 3L, &id) || *p != ',') { reply_err(huart); return; }
    p++;
    if (!parse_uint(&p, 180L, &val)) { reply_err(huart); return; }
    if (*p == ',') {
        p++;
        if (!parse_uint(&p, 2000L, &hold)) { reply_err(huart); return; }
    }
    if (*p != '\0') { reply_err(huart); return; }

    servo_demo_stop();
    if (queued) {
        servo_queue_pulse((servo_id_t)id, (uint8_t)val, (uint16_t)hold);
    } else {
        servo_move_pulse((servo_id_t)id, (uint8_t)val, (uint16_t)hold);
    }
    reply_ok(huart);
}

/** @brief "K<id>,<val>" -> smooth ramp 94 -> val and hold until "KR" or "STOP" */
static void cmd_hold(UART_HandleTypeDef *huart, const char *arg)
{
    if (str_ieq(arg, "R")) {
        servo_release_hold();
        reply_ok(huart);
        return;
    }
    long id = 0L, val = 0L;
    const char *p = arg;
    if (!parse_uint(&p, 3L, &id) || *p != ',') { reply_err(huart); return; }
    p++;
    if (!parse_uint(&p, 180L, &val) || *p != '\0') { reply_err(huart); return; }

    servo_demo_stop();
    servo_start_hold((servo_id_t)id, (uint8_t)val);
    reply_ok(huart);
}

/** @brief "N<id>,<stop_val>" -> calibrate neutral SERVO_STOP (default 94) */
static void cmd_neutral(UART_HandleTypeDef *huart, const char *arg)
{
    long id = 0L, val = 0L;
    const char *p = arg;
    if (!parse_uint(&p, 3L, &id) || *p != ',') { reply_err(huart); return; }
    p++;
    if (!parse_uint(&p, 130L, &val) || *p != '\0') { reply_err(huart); return; }

    servo_set_neutral((servo_id_t)id, (uint8_t)val);
    reply_ok(huart);
}

/**
 * @brief Compatibility for positional-style "B<deg>" / "S<deg>" / "E<deg>" / "G<deg>":
 *        compares requested virtual angle against tracked virtual_deg and runs
 *        a proportional smooth MoveSingle pulse (94 -> 70/110 -> hold -> 94)!
 */
static void cmd_virtual_angle(UART_HandleTypeDef *huart, servo_id_t id, const char *arg)
{
    long target_deg = 0L;
    const char *p = arg;
    if (!parse_uint(&p, 180L, &target_deg) || *p != '\0') {
        reply_err(huart);
        return;
    }
    int16_t cur_deg = servo_get_virtual_deg(id);
    int16_t delta   = (int16_t)target_deg - cur_deg;
    servo_demo_stop();
    if (delta > -2 && delta < 2) {
        servo_stop_one(id);
        reply_ok(huart);
        return;
    }
    uint8_t stop_v = servo_get_neutral(id);
    uint8_t dir_v  = (delta < 0) ? (uint8_t)(stop_v - 22U) : (uint8_t)(stop_v + 16U);
    uint16_t abs_d = (uint16_t)((delta < 0) ? -delta : delta);
    uint16_t hold  = (uint16_t)(40U + abs_d * 8U);
    if (hold > 450U) { hold = 450U; }
    servo_move_pulse(id, dir_v, hold);
    reply_ok(huart);
}

static void cmd_query(UART_HandleTypeDef *huart)
{
    char buf[48];
    snprintf(buf, sizeof(buf), "P%d,%d,%d,%d\r\n",
             (int)servo_get_virtual_deg(SERVO_BASE),
             (int)servo_get_virtual_deg(SERVO_SHOULDER),
             (int)servo_get_virtual_deg(SERVO_ELBOW),
             (int)servo_get_virtual_deg(SERVO_CLAW));
    send_reply(huart, buf);
    reply_ok(huart);
}

static void execute_line(UART_HandleTypeDef *huart, const char *line)
{
    /* Stop / Emergency Stop commands -> immediately set SERVO_STOP (94) */
    if (str_ieq(line, "S") || str_ieq(line, "STOP") || str_ieq(line, "X") ||
        str_ieq(line, "!") || str_ieq(line, "ESTOP")) {
        servo_demo_stop();
        servo_stop_all();
        flush_port_rx(find_port(huart));
        reply_ok(huart);
        return;
    }
    if (str_ieq(line, "FREE")) {
        servo_demo_stop();
        servo_relax_all();
        flush_port_rx(find_port(huart));
        reply_ok(huart);
        return;
    }
    if ((line[0] == 'X' || line[0] == 'x') && line[1] >= '0' && line[1] <= '3' && line[2] == '\0') {
        servo_demo_stop();
        servo_stop_one((servo_id_t)(line[1] - '0'));
        reply_ok(huart);
        return;
    }

    /* Single-letter directional commands from proven reference code (1 motor at a time) */
    if (line[1] == '\0') {
        char ch = (char)toupper((unsigned char)line[0]);
        switch (ch) {
        case 'L':
            servo_demo_stop();
            servo_move_pulse(SERVO_BASE, BASE_LEFT_VAL, BASE_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'R':
            servo_demo_stop();
            servo_move_pulse(SERVO_BASE, BASE_RIGHT_VAL, BASE_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'U':
            servo_demo_stop();
            servo_move_pulse(SERVO_SHOULDER, SHOULDER_UP_VAL, ARM_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'D':
            servo_demo_stop();
            servo_move_pulse(SERVO_SHOULDER, SHOULDER_DOWN_VAL, ARM_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'F':
            servo_demo_stop();
            servo_move_pulse(SERVO_ELBOW, ELBOW_FORWARD_VAL, ELBOW_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'B':
            servo_demo_stop();
            servo_move_pulse(SERVO_ELBOW, ELBOW_BACKWARD_VAL, ELBOW_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'O':
            servo_demo_stop();
            servo_move_pulse(SERVO_CLAW, CLAW_OPEN_VAL, CLAW_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'C':
            servo_demo_stop();
            servo_move_pulse(SERVO_CLAW, CLAW_CLOSE_VAL, CLAW_HOLD_TIME_MS);
            reply_ok(huart);
            return;
        case 'H':
            servo_demo_stop();
            servo_stop_all();
            servo_reset_virtual_home();
            reply_ok(huart);
            return;
        case '?':
            cmd_query(huart);
            return;
        default:
            break;
        }
    }

    char cmd = (char)toupper((unsigned char)line[0]);
    const char *arg = &line[1];

    switch (cmd) {
    case 'J': cmd_jog_pulse(huart, arg, false); break;
    case 'Q': cmd_jog_pulse(huart, arg, true);  break;
    case 'K': cmd_hold(huart, arg);             break;
    case 'N': cmd_neutral(huart, arg);          break;

    case 'B': cmd_virtual_angle(huart, SERVO_BASE, arg);     break;
    case 'S': cmd_virtual_angle(huart, SERVO_SHOULDER, arg); break;
    case 'E': cmd_virtual_angle(huart, SERVO_ELBOW, arg);    break;
    case 'G': cmd_virtual_angle(huart, SERVO_CLAW, arg);     break;

    case 'C':
        if (strcmp(arg, "0") == 0) {
            servo_demo_stop();
            servo_move_pulse(SERVO_CLAW, CLAW_CLOSE_VAL, CLAW_HOLD_TIME_MS);
            reply_ok(huart);
        } else if (strcmp(arg, "1") == 0) {
            servo_demo_stop();
            servo_move_pulse(SERVO_CLAW, CLAW_OPEN_VAL, CLAW_HOLD_TIME_MS);
            reply_ok(huart);
        } else {
            reply_err(huart);
        }
        break;

    case 'V':
        /* Speed config ack (speed is governed by smooth 30-step ramp profile) */
        reply_ok(huart);
        break;

    case 'D':
        if (strcmp(arg, "1") == 0) {
            servo_demo_start();
            reply_ok(huart);
        } else if (strcmp(arg, "0") == 0) {
            servo_demo_stop();
            servo_stop_all();
            reply_ok(huart);
        } else {
            reply_err(huart);
        }
        break;

    default:
        reply_err(huart);
        break;
    }
}

void uart_cmd_init(UART_HandleTypeDef *huart)
{
    s_num_ports = 0U;
    uart_cmd_add_port(huart);
}

void uart_cmd_add_port(UART_HandleTypeDef *huart)
{
    if (huart == NULL || s_num_ports >= UART_CMD_MAX_PORTS || find_port(huart) != NULL) {
        return;
    }
    uart_port_t *port = &s_ports[s_num_ports++];
    memset((void *)port, 0, sizeof(*port));
    port->huart = huart;
    HAL_UART_Receive_IT(huart, &port->rx_byte, 1U);
}

void uart_cmd_process(void)
{
    for (uint32_t i = 0U; i < s_num_ports; i++) {
        uart_port_t *port = &s_ports[i];
        while (port->tail != port->head) {
            uint8_t ch = port->ring[port->tail];
            port->tail = (uint16_t)((port->tail + 1U) & (UART_CMD_RX_BUF_SIZE - 1U));

            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                if (port->overflow) {
                    reply_err(port->huart);
                } else if (port->line_len > 0U) {
                    port->line[port->line_len] = '\0';
                    execute_line(port->huart, port->line);
                }
                port->line_len = 0U;
                port->overflow = false;
                continue;
            }
            if (!port->overflow) {
                if (port->line_len < (UART_CMD_LINE_MAX_LEN - 1U)) {
                    port->line[port->line_len++] = (char)ch;
                } else {
                    port->overflow = true;
                }
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uart_port_t *port = find_port(huart);
    if (port == NULL) {
        return;
    }

    /* Instant ISR stop on '!' or '@' -> immediately sets SERVO_STOP = 94 */
    if (port->rx_byte == (uint8_t)'!' || port->rx_byte == (uint8_t)'@') {
        bool cut_pwm   = (port->rx_byte == (uint8_t)'!');
        port->head     = 0U;
        port->tail     = 0U;
        port->line_len = 0U;
        port->overflow = false;
        servo_estop_from_isr(cut_pwm);
        HAL_UART_Receive_IT(huart, &port->rx_byte, 1U);
        return;
    }

    uint16_t next_head = (uint16_t)((port->head + 1U) & (UART_CMD_RX_BUF_SIZE - 1U));
    if (next_head != port->tail) {
        port->ring[port->head] = port->rx_byte;
        port->head = next_head;
    }

    HAL_UART_Receive_IT(huart, &port->rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    uart_port_t *port = find_port(huart);
    if (port == NULL) {
        return;
    }
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(huart, &port->rx_byte, 1U);
}
