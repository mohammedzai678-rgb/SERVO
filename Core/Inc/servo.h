/**
 * @file    servo.h
 * @brief   Ultra-smooth 100 Hz SG90 servo driver with soft ease-out and strict
 *          one-motor-at-a-time execution for STM32F4xxRE on Nucleo 5V power.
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
#define SERVO_BASE_MIN_US          500U
#define SERVO_BASE_MAX_US          2500U

#define SERVO_SHOULDER_MIN_US      500U
#define SERVO_SHOULDER_MAX_US      2500U

#define SERVO_ELBOW_MIN_US         500U
#define SERVO_ELBOW_MAX_US         2500U

#define SERVO_CLAW_MIN_US          500U
#define SERVO_CLAW_MAX_US          2500U

/* Tightened ("lessed") non-extreme safe mechanical angle limits:
 *   - Base     (D12 / PA6)  : 55..125 deg (gentle +/-35 deg circular left/right)
 *   - Shoulder (D11 / PA7)  : 60..120 deg (gentle +/-30 deg up/down)
 *   - Elbow    (D10 / PB6)  : 60..120 deg (gentle +/-30 deg up/down)
 *   - Claw     (D6  / PB10) : 60..110 deg (gentle grip, zero hard-stop stall) */
#define SERVO_BASE_MIN_DEG         55.0f
#define SERVO_BASE_MAX_DEG         125.0f

#define SERVO_SHOULDER_MIN_DEG     60.0f
#define SERVO_SHOULDER_MAX_DEG     120.0f

#define SERVO_ELBOW_MIN_DEG        60.0f
#define SERVO_ELBOW_MAX_DEG        120.0f

#define SERVO_CLAW_CLOSED_DEG      60.0f
#define SERVO_CLAW_OPEN_DEG        110.0f
#define SERVO_CLAW_MIN_DEG         SERVO_CLAW_CLOSED_DEG
#define SERVO_CLAW_MAX_DEG         SERVO_CLAW_OPEN_DEG

/* Home pose */
#define SERVO_HOME_BASE_DEG        90.0f
#define SERVO_HOME_SHOULDER_DEG    90.0f
#define SERVO_HOME_ELBOW_DEG       90.0f
#define SERVO_HOME_CLAW_DEG        105.0f

/* Ultra-slow, silky-smooth motion parameters */
#define SERVO_HOME_SPEED_DPS       6.0f   /* Ultra-slow 6 deg/s robotic glide */
#define SERVO_UPDATE_PERIOD_MS     10U    /* 100 Hz micro-stepping (0.06 deg) */
#define SERVO_EASE_WINDOW_DEG      8.0f   /* Soft deceleration zone near goal */
#define SERVO_STARTUP_STAGGER_MS   500U   /* Enable 1 PWM channel per 500 ms  */
#define SERVO_INTER_MOTOR_PAUSE_MS 450U   /* Calm pause between queued motors */

/* 1 = Strictly move ONLY ONE motor at a time */
#define SERVO_SINGLE_MOTOR_AT_A_TIME 1

/* 0 = All 4 motors enabled */
#define SERVO_CLAW_ONLY_MODE       0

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

/** @brief Freeze one specific motor immediately at its current angle. */
void servo_stop_one(servo_id_t servo_id);

/** @brief Freeze all 4 motors immediately at their current angles. */
void servo_stop_all(void);

/** @brief De-energize (cut PWM pulses) on all 4 motors ("FREE" / "!" E-STOP). */
void servo_relax_all(void);

/** @brief Triggered from UART RX ISR on '!' (cut PWM) or '@' (freeze in place). */
void servo_estop_from_isr(bool cut_pwm);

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
