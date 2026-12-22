/**
 * @file    servo.h
 * @brief   Non-blocking smooth ramp-hold-return driver for continuous-rotation
 *          SG90 servos on STM32F4xxRE (NUCLEO-F401RE / NUCLEO-F446RE).
 *
 * Matches the proven hardware calibration:
 *   - Pulse formula : 500 + (value * 1900) / 180  (us)
 *   - SERVO_STOP    : 94  (1492 us neutral deadband stop)
 *   - Directions    : 70 (Left / Up / Forward / Close), 110 (Right / Down / Backward / Open)
 *   - Ramp profile  : 30 steps x 10 ms up -> 120 ms hold -> 30 steps x 10 ms down -> 94
 *   - Strictly ONE motor moves at a time.
 *
 * Pin / Timer mapping:
 *   - Base     : D12 (PA6)  -> TIM3_CH1
 *   - Shoulder : D11 (PA7)  -> TIM3_CH2
 *   - Elbow    : D10 (PB6)  -> TIM4_CH1
 *   - Claw     : D6  (PB10) -> TIM2_CH3
 *   - UART     : PA2 / PA3  -> USART2 (115200 8N1)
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

/* Proven calibration constants */
#define SERVO_STOP_DEFAULT         94U

#define BASE_LEFT_VAL              70U
#define BASE_RIGHT_VAL             110U

#define SHOULDER_UP_VAL            70U
#define SHOULDER_DOWN_VAL          110U

#define ELBOW_FORWARD_VAL          70U
#define ELBOW_BACKWARD_VAL         110U

#define CLAW_CLOSE_VAL             70U
#define CLAW_OPEN_VAL              110U

/* Safe clamp around neutral 94 so speed is NEVER extreme */
#define SERVO_VAL_MIN_SAFE         60U
#define SERVO_VAL_MAX_SAFE         125U

/* Smoothness settings: 30 ramp steps x 10 ms = 300 ms accel + 300 ms decel */
#define RAMP_STEPS_DEFAULT         30U
#define RAMP_DELAY_MS              10U

#define BASE_HOLD_TIME_MS          120U
#define ARM_HOLD_TIME_MS           120U
#define ELBOW_HOLD_TIME_MS         120U
#define CLAW_HOLD_TIME_MS          120U
#define INTER_MOTOR_GAP_MS         180U

void servo_init(TIM_HandleTypeDef *htim2,
                TIM_HandleTypeDef *htim3,
                TIM_HandleTypeDef *htim4);

/** @brief Convert 0..180 servo value to microseconds: 500 + (val * 1900) / 180. */
uint16_t servo_value_to_pulse(uint8_t value);

/**
 * @brief Non-blocking MoveSingle: smoothly ramps neutral(94) -> target over
 *        30x10ms, holds for hold_ms, and smoothly ramps target -> neutral(94).
 *        Strictly stops any other active motor first (1 motor at a time).
 */
void servo_move_pulse(servo_id_t id, uint8_t target_val, uint16_t hold_ms);

/**
 * @brief Queue a smooth MoveSingle pulse so multi-joint sequences run strictly
 *        one motor after another without overlapping.
 */
void servo_queue_pulse(servo_id_t id, uint8_t target_val, uint16_t hold_ms);

/**
 * @brief Press-and-hold directional glide: smoothly ramps 94 -> target_val and
 *        holds gentle speed until servo_release_hold() smoothly ramps -> 94.
 */
void servo_start_hold(servo_id_t id, uint8_t target_val);
void servo_release_hold(void);

/** @brief Adjust per-servo neutral STOP calibration value (default 94). */
void servo_set_neutral(servo_id_t id, uint8_t stop_val);
uint8_t servo_get_neutral(servo_id_t id);

/** @brief Immediately set one servo to its neutral SERVO_STOP (94). */
void servo_stop_one(servo_id_t id);

/** @brief Immediately set ALL 4 servos to their neutral SERVO_STOP (94). */
void servo_stop_all(void);

/** @brief Optional total PWM cut (0 V on signal pins). */
void servo_relax_all(void);

/** @brief Flagged from UART RX ISR on '!' or '@' for instant <1 ms stop. */
void servo_estop_from_isr(bool cut_pwm);

uint8_t servo_get_current_val(servo_id_t id);
int16_t servo_get_virtual_deg(servo_id_t id);
void servo_reset_virtual_home(void);

void servo_update(void);
bool servo_any_moving(void);

void servo_demo_start(void);
void servo_demo_stop(void);
bool servo_demo_is_running(void);
void servo_demo_update(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
