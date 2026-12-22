/**
 * @file    servo.h
 * @brief   SG90 servo driver and single-motor-at-a-time non-blocking scheduler
 *          for STM32F4xxRE (NUCLEO-F401RE / NUCLEO-F446RE) powered directly
 *          from the Nucleo 5V rail.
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

/* -------------------------------------------------------------------------- */
/* Servo identifiers                                                          */
/* -------------------------------------------------------------------------- */
typedef enum {
    SERVO_BASE = 0,
    SERVO_SHOULDER,
    SERVO_ELBOW,
    SERVO_CLAW,
    SERVO_COUNT
} servo_id_t;

/* -------------------------------------------------------------------------- */
/* Per-servo PWM pulse width limits in microseconds (50 Hz, 1 us/tick)        */
/* -------------------------------------------------------------------------- */
#define SERVO_BASE_MIN_US       500U
#define SERVO_BASE_MAX_US       2500U

#define SERVO_SHOULDER_MIN_US   500U
#define SERVO_SHOULDER_MAX_US   2500U

#define SERVO_ELBOW_MIN_US      500U
#define SERVO_ELBOW_MAX_US      2500U

#define SERVO_CLAW_MIN_US       500U
#define SERVO_CLAW_MAX_US       2500U

/* -------------------------------------------------------------------------- */
/* Conservative, non-extreme mechanical angle limits (safe for STM32 5V pin)  */
/* Keeps every joint well away from 0/180 hard stops so no motor stalls.      */
/* Keep dashboard/config.py SERVOS in sync with these values.                 */
/* -------------------------------------------------------------------------- */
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

/* -------------------------------------------------------------------------- */
/* Home pose and scheduler configuration                                      */
/* -------------------------------------------------------------------------- */
#define SERVO_HOME_BASE_DEG     90.0f
#define SERVO_HOME_SHOULDER_DEG 90.0f
#define SERVO_HOME_ELBOW_DEG    90.0f
#define SERVO_HOME_CLAW_DEG     SERVO_CLAW_OPEN_DEG

#define SERVO_HOME_SPEED_DPS    35.0f   /* Gentle startup & "H" speed (deg/s) */
#define SERVO_UPDATE_PERIOD_MS  20U     /* 50 Hz update interval matching PWM */

/* Stagger PWM enable across boot (one motor every 450 ms) so all motors never
 * draw startup inrush current simultaneously on the STM32 5V rail. */
#define SERVO_STARTUP_STAGGER_MS 450U

/* 1 = Strictly move ONLY ONE motor at a time (queues multi-joint commands and
 *     executes them sequentially round-robin; safe for STM32 5V USB power).
 * 0 = Allow simultaneous multi-motor movement (requires external 5V 2A PSU). */
#define SERVO_SINGLE_MOTOR_AT_A_TIME 1

/* 0 = All motors enabled; 1 = Claw-only debug mode */
#define SERVO_CLAW_ONLY_MODE    0

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

void servo_init(TIM_HandleTypeDef *htim2,
                TIM_HandleTypeDef *htim3,
                TIM_HandleTypeDef *htim4);

void servo_set_angle(servo_id_t servo_id, float angle);

void servo_move_smooth(servo_id_t servo_id,
                       float target_angle,
                       float speed_deg_per_sec);

/**
 * @brief  Preemptively move a single servo: in single-motor mode, freezes any
 *         other currently moving servo at its present angle so the newly
 *         commanded motor responds immediately with zero overlap.
 */
void servo_move_exclusive(servo_id_t servo_id,
                          float target_angle,
                          float speed_deg_per_sec);

void servo_home(float speed_deg_per_sec);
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
