/**
 * @file    servo.h
 * @brief   SG90 servo driver with strict 1-motor-at-a-time PWM isolation and
 *          auto-detach on settle/stop (prevents continuous spin & 5V sag).
 *
 * Pin / Timer mapping:
 *   - Base     : D12 (PA6)  -> TIM3_CH1
 *   - Shoulder : D11 (PA7)  -> TIM3_CH2
 *   - Elbow    : D10 (PB6)  -> TIM4_CH1
 *   - Claw     : D6  (PB10) -> TIM2_CH3
 *   - UART TX  : PA2        -> USART2_TX (ST-LINK VCP)
 *   - UART RX  : PA3        -> USART2_RX (ST-LINK VCP)
 */

#ifndef SERVO_H
#define SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SERVO_BASE = 0,
    SERVO_SHOULDER,
    SERVO_ELBOW,
    SERVO_CLAW,
    SERVO_COUNT
} servo_id_t;

/* Per-servo PWM pulse width limits in microseconds (50 Hz, 1 us/tick) */
#define SERVO_BASE_MIN_US       500U
#define SERVO_BASE_MAX_US       2500U

#define SERVO_SHOULDER_MIN_US   500U
#define SERVO_SHOULDER_MAX_US   2500U

#define SERVO_ELBOW_MIN_US      500U
#define SERVO_ELBOW_MAX_US      2500U

#define SERVO_CLAW_MIN_US       500U
#define SERVO_CLAW_MAX_US       2500U

/* Conservative, non-extreme mechanical angle limits (safe for STM32 5V pin) */
#define SERVO_BASE_MIN_DEG      30.0f
#define SERVO_BASE_MAX_DEG      150.0f

#define SERVO_SHOULDER_MIN_DEG  35.0f
#define SERVO_SHOULDER_MAX_DEG  145.0f

#define SERVO_ELBOW_MIN_DEG     35.0f
#define SERVO_ELBOW_MAX_DEG     145.0f

#define SERVO_CLAW_CLOSED_DEG   45.0f
#define SERVO_CLAW_OPEN_DEG     125.0f
#define SERVO_CLAW_MIN_DEG      SERVO_CLAW_CLOSED_DEG
#define SERVO_CLAW_MAX_DEG      SERVO_CLAW_OPEN_DEG

/* Home pose and scheduler configuration */
#define SERVO_HOME_BASE_DEG     90.0f
#define SERVO_HOME_SHOULDER_DEG 90.0f
#define SERVO_HOME_ELBOW_DEG    90.0f
#define SERVO_HOME_CLAW_DEG     SERVO_CLAW_OPEN_DEG

#define SERVO_HOME_SPEED_DPS    45.0f
#define SERVO_UPDATE_PERIOD_MS  20U

/* Hold PWM for 250 ms after reaching target angle so positional servos finish
 * settling, then automatically cut PWM (0 mA idle draw, and stops any 360 deg
 * continuous-rotation servo from spinning endlessly). */
#define SERVO_SETTLE_HOLD_MS    250U

/* 1 = Strictly energize & move ONLY ONE motor at a time */
#define SERVO_SINGLE_MOTOR_AT_A_TIME 1

/* 0 = All 4 motors available; 1 = Claw-only debug mode */
#define SERVO_CLAW_ONLY_MODE    0

void servo_init(TIM_HandleTypeDef *htim2,
                TIM_HandleTypeDef *htim3,
                TIM_HandleTypeDef *htim4);

void servo_set_angle(servo_id_t servo_id, float angle);

void servo_move_smooth(servo_id_t servo_id,
                       float target_angle,
                       float speed_deg_per_sec);

void servo_move_exclusive(servo_id_t servo_id,
                          float target_angle,
                          float speed_deg_per_sec);

void servo_home(float speed_deg_per_sec);

/** @brief Immediately cut PWM on one specific motor and cancel its motion. */
void servo_stop_one(servo_id_t servo_id);

/** @brief Immediately cut PWM on ALL 4 motors and cancel all motion. */
void servo_stop_all(void);

float servo_get_angle(servo_id_t servo_id);
void servo_update(void);

bool servo_is_moving(servo_id_t servo_id);
bool servo_any_moving(void);

void servo_demo_start(void);
void servo_demo_stop(void);
bool servo_demo_is_running(void);
void servo_demo_update(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
