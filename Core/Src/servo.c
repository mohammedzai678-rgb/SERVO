/**
 * @file    servo.c
 * @brief   SG90 servo driver with strict single-motor-at-a-time scheduler,
 *          staggered PWM startup, and non-extreme safe angle clamping for
 *          direct Nucleo 5V operation.
 *
 * Pin / Timer mapping:
 *   - Base     : D12 = PA6  (TIM3_CH1)
 *   - Shoulder : D11 = PA7  (TIM3_CH2)
 *   - Elbow    : D10 = PB6  (TIM4_CH1)
 *   - Claw     : D6  = PB10 (TIM2_CH3)
 */

#include "servo.h"

/* -------------------------------------------------------------------------- */
/* Internal types and configuration tables                                    */
/* -------------------------------------------------------------------------- */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    uint16_t           min_us;
    uint16_t           max_us;
    float              min_deg;
    float              max_deg;
    float              current_angle;
    float              target_angle;
    float              speed_dps;
    uint32_t           last_tick_ms;
    bool               moving;
    bool               pwm_started;
} servo_state_t;

/* Strict 1-joint-per-step sequential demo state machine */
typedef enum {
    DEMO_IDLE = 0,
    DEMO_OPEN_BEFORE_PICK,
    DEMO_LIFT_SHOULDER_1,
    DEMO_LIFT_ELBOW_1,
    DEMO_ROTATE_TO_PICK,
    DEMO_LOWER_SHOULDER_PICK,
    DEMO_LOWER_ELBOW_PICK,
    DEMO_CLOSE_CLAW,
    DEMO_SETTLE_GRASP,
    DEMO_LIFT_SHOULDER_2,
    DEMO_LIFT_ELBOW_2,
    DEMO_ROTATE_TO_PLACE,
    DEMO_LOWER_SHOULDER_PLACE,
    DEMO_LOWER_ELBOW_PLACE,
    DEMO_OPEN_CLAW,
    DEMO_SETTLE_RELEASE,
    DEMO_RETURN_HOME
} demo_step_t;

/* Gentle, non-extreme demo poses (well inside safe angle limits) */
#define DEMO_MOVE_SPEED_DPS     45.0f
#define DEMO_CLAW_SPEED_DPS     60.0f
#define DEMO_SETTLE_MS          300U

#define DEMO_PICK_BASE_DEG      55.0f
#define DEMO_PLACE_BASE_DEG     125.0f
#define DEMO_LOWER_SHOULDER_DEG 120.0f
#define DEMO_LOWER_ELBOW_DEG    115.0f
#define DEMO_LIFT_SHOULDER_DEG  85.0f
#define DEMO_LIFT_ELBOW_DEG     85.0f

#define ACTIVE_SERVO_NONE       0xFFU

static servo_state_t s_servos[SERVO_COUNT] = {
    [SERVO_BASE] = {
        .channel = TIM_CHANNEL_1, /* D12 = PA6 (TIM3_CH1) */
        .min_us  = SERVO_BASE_MIN_US,      .max_us  = SERVO_BASE_MAX_US,
        .min_deg = SERVO_BASE_MIN_DEG,     .max_deg = SERVO_BASE_MAX_DEG,
        .current_angle = 90.0f, .target_angle = 90.0f
    },
    [SERVO_SHOULDER] = {
        .channel = TIM_CHANNEL_2, /* D11 = PA7 (TIM3_CH2) */
        .min_us  = SERVO_SHOULDER_MIN_US,  .max_us  = SERVO_SHOULDER_MAX_US,
        .min_deg = SERVO_SHOULDER_MIN_DEG, .max_deg = SERVO_SHOULDER_MAX_DEG,
        .current_angle = 90.0f, .target_angle = 90.0f
    },
    [SERVO_ELBOW] = {
        .channel = TIM_CHANNEL_1, /* D10 = PB6 (TIM4_CH1) */
        .min_us  = SERVO_ELBOW_MIN_US,     .max_us  = SERVO_ELBOW_MAX_US,
        .min_deg = SERVO_ELBOW_MIN_DEG,    .max_deg = SERVO_ELBOW_MAX_DEG,
        .current_angle = 90.0f, .target_angle = 90.0f
    },
    [SERVO_CLAW] = {
        .channel = TIM_CHANNEL_3, /* D6  = PB10 (TIM2_CH3) */
        .min_us  = SERVO_CLAW_MIN_US,      .max_us  = SERVO_CLAW_MAX_US,
        .min_deg = SERVO_CLAW_MIN_DEG,     .max_deg = SERVO_CLAW_MAX_DEG,
        .current_angle = 90.0f, .target_angle = 90.0f
    }
};

static demo_step_t s_demo_step     = DEMO_IDLE;
static uint32_t    s_demo_timer_ms = 0U;
static uint32_t    s_init_tick_ms  = 0U;
static uint8_t     s_active_servo  = ACTIVE_SERVO_NONE;
static uint8_t     s_rr_cursor     = 0U;

/* -------------------------------------------------------------------------- */
/* Local helpers                                                              */
/* -------------------------------------------------------------------------- */
static float clamp_f(float val, float min_val, float max_val)
{
    if (val < min_val) { return min_val; }
    if (val > max_val) { return max_val; }
    return val;
}

static float abs_f(float val)
{
    return (val < 0.0f) ? -val : val;
}

static bool servo_is_enabled(servo_id_t id)
{
#if SERVO_CLAW_ONLY_MODE
    return (id == SERVO_CLAW);
#else
    return ((uint32_t)id < (uint32_t)SERVO_COUNT);
#endif
}

static uint32_t compute_apb1_timer_clk(void)
{
    RCC_ClkInitTypeDef clk_config;
    uint32_t flash_latency = 0U;

    HAL_RCC_GetClockConfig(&clk_config, &flash_latency);

    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    if (clk_config.APB1CLKDivider != RCC_HCLK_DIV1) {
        return pclk1 * 2U;
    }
    return pclk1;
}

static void configure_timer_1mhz(TIM_HandleTypeDef *htim, uint32_t prescaler)
{
    if (htim == NULL) {
        return;
    }
    __HAL_TIM_SET_PRESCALER(htim, prescaler);
    HAL_TIM_GenerateEvent(htim, TIM_EVENTSOURCE_UPDATE);
    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);
}

static void write_angle_to_timer(servo_id_t id, float clamped_angle)
{
    servo_state_t *s = &s_servos[id];
    if (s->htim == NULL) {
        return;
    }

    float norm = clamp_f(clamped_angle, 0.0f, 180.0f) / 180.0f;
    uint32_t pulse_us = (uint32_t)((float)s->min_us +
                        norm * (float)(s->max_us - s->min_us) + 0.5f);

    if (pulse_us < s->min_us) {
        pulse_us = s->min_us;
    } else if (pulse_us > s->max_us) {
        pulse_us = s->max_us;
    }

    __HAL_TIM_SET_COMPARE(s->htim, s->channel, pulse_us);
}

/* -------------------------------------------------------------------------- */
/* Public functions                                                           */
/* -------------------------------------------------------------------------- */
void servo_init(TIM_HandleTypeDef *htim2,
                TIM_HandleTypeDef *htim3,
                TIM_HandleTypeDef *htim4)
{
    uint32_t timer_clk = compute_apb1_timer_clk();
    uint32_t prescaler = (timer_clk >= 1000000U) ? ((timer_clk / 1000000U) - 1U) : 0U;

    /* Updated mapping:
     *   Base     -> TIM3_CH1 (D12 = PA6)
     *   Shoulder -> TIM3_CH2 (D11 = PA7)
     *   Elbow    -> TIM4_CH1 (D10 = PB6)
     *   Claw     -> TIM2_CH3 (D6  = PB10) */
    s_servos[SERVO_BASE].htim     = htim3;
    s_servos[SERVO_SHOULDER].htim = htim3;
    s_servos[SERVO_ELBOW].htim    = htim4;
    s_servos[SERVO_CLAW].htim     = htim2;

    configure_timer_1mhz(htim2, prescaler);
    configure_timer_1mhz(htim3, prescaler);
    configure_timer_1mhz(htim4, prescaler);

    s_init_tick_ms = HAL_GetTick();
    s_active_servo = ACTIVE_SERVO_NONE;
    s_rr_cursor    = 0U;

    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        servo_state_t *s = &s_servos[i];
        s->current_angle = clamp_f(90.0f, s->min_deg, s->max_deg);
        s->target_angle  = s->current_angle;
        s->moving        = false;
        s->pwm_started   = false;
        s->last_tick_ms  = s_init_tick_ms;
        write_angle_to_timer((servo_id_t)i, s->current_angle);
    }
}

void servo_set_angle(servo_id_t servo_id, float angle)
{
    if (!servo_is_enabled(servo_id)) {
        return;
    }

    servo_state_t *s = &s_servos[servo_id];
    float clamped = clamp_f(angle, s->min_deg, s->max_deg);

    s->moving        = false;
    s->current_angle = clamped;
    s->target_angle  = clamped;
    if (s_active_servo == (uint8_t)servo_id) {
        s_active_servo = ACTIVE_SERVO_NONE;
    }

    write_angle_to_timer(servo_id, clamped);
}

void servo_move_smooth(servo_id_t servo_id,
                       float target_angle,
                       float speed_deg_per_sec)
{
    if (!servo_is_enabled(servo_id)) {
        return;
    }

    if (speed_deg_per_sec <= 0.0f) {
        servo_set_angle(servo_id, target_angle);
        return;
    }

    servo_state_t *s = &s_servos[servo_id];
    float clamped = clamp_f(target_angle, s->min_deg, s->max_deg);

    if (abs_f(clamped - s->current_angle) < 0.05f) {
        servo_set_angle(servo_id, clamped);
        return;
    }

    if (!s->moving) {
        s->last_tick_ms = HAL_GetTick();
    }

    s->target_angle = clamped;
    s->speed_dps    = speed_deg_per_sec;
    s->moving       = true;
}

void servo_move_exclusive(servo_id_t servo_id,
                          float target_angle,
                          float speed_deg_per_sec)
{
    if (!servo_is_enabled(servo_id)) {
        return;
    }

#if SERVO_SINGLE_MOTOR_AT_A_TIME
    /* Freeze all other servos at their present angle so only servo_id moves. */
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        if (i != (uint32_t)servo_id) {
            s_servos[i].target_angle = s_servos[i].current_angle;
            s_servos[i].moving       = false;
        }
    }
    s_active_servo = (uint8_t)servo_id;
#endif

    servo_move_smooth(servo_id, target_angle, speed_deg_per_sec);
}

void servo_home(float speed_deg_per_sec)
{
    /* Queues all 4 joints; when SERVO_SINGLE_MOTOR_AT_A_TIME == 1,
     * servo_update() moves them sequentially one motor after another. */
    servo_move_smooth(SERVO_BASE,     SERVO_HOME_BASE_DEG,     speed_deg_per_sec);
    servo_move_smooth(SERVO_SHOULDER, SERVO_HOME_SHOULDER_DEG, speed_deg_per_sec);
    servo_move_smooth(SERVO_ELBOW,    SERVO_HOME_ELBOW_DEG,    speed_deg_per_sec);
    servo_move_smooth(SERVO_CLAW,     SERVO_HOME_CLAW_DEG,     speed_deg_per_sec);
}

void servo_stop_all(void)
{
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        s_servos[i].target_angle = s_servos[i].current_angle;
        s_servos[i].moving       = false;
    }
    s_active_servo = ACTIVE_SERVO_NONE;
}

float servo_get_angle(servo_id_t servo_id)
{
    if ((uint32_t)servo_id >= (uint32_t)SERVO_COUNT) {
        return 0.0f;
    }
    return s_servos[servo_id].current_angle;
}

static void step_single_servo(uint32_t idx, uint32_t now)
{
    servo_state_t *s = &s_servos[idx];
    if (!s->pwm_started) {
        /* Wait until this motor's staggered PWM enable window has arrived. */
        s->last_tick_ms = now;
        return;
    }

    uint32_t elapsed_ms = now - s->last_tick_ms;
    if (elapsed_ms < SERVO_UPDATE_PERIOD_MS) {
        return;
    }
    s->last_tick_ms = now;

    float max_step = s->speed_dps * ((float)elapsed_ms / 1000.0f);
    float diff     = s->target_angle - s->current_angle;

    if (abs_f(diff) <= max_step) {
        s->current_angle = s->target_angle;
        s->moving        = false;
    } else {
        s->current_angle += (diff > 0.0f) ? max_step : -max_step;
    }

    write_angle_to_timer((servo_id_t)idx, s->current_angle);
}

void servo_update(void)
{
    uint32_t now = HAL_GetTick();

    /* 1. Staggered PWM turn-on: one servo every SERVO_STARTUP_STAGGER_MS. */
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        servo_state_t *s = &s_servos[i];
        if (!s->pwm_started && servo_is_enabled((servo_id_t)i) && s->htim != NULL &&
            (now - s_init_tick_ms) >= (i * SERVO_STARTUP_STAGGER_MS)) {
            write_angle_to_timer((servo_id_t)i, s->current_angle);
            HAL_TIM_PWM_Start(s->htim, s->channel);
            s->pwm_started  = true;
            s->last_tick_ms = now;
        }
    }

#if SERVO_SINGLE_MOTOR_AT_A_TIME
    /* 2. Strict single-motor-at-a-time motion:
     *    Keep stepping s_active_servo until it finishes, then pick the next
     *    queued servo in round-robin order (resetting its tick baseline so
     *    waiting time in the queue never causes a sudden jump!). */
    if (s_active_servo < (uint8_t)SERVO_COUNT) {
        if (!s_servos[s_active_servo].moving || !s_servos[s_active_servo].pwm_started) {
            s_rr_cursor    = (uint8_t)((s_active_servo + 1U) % (uint8_t)SERVO_COUNT);
            s_active_servo = ACTIVE_SERVO_NONE;
        }
    }

    if (s_active_servo == ACTIVE_SERVO_NONE) {
        for (uint32_t k = 0U; k < (uint32_t)SERVO_COUNT; k++) {
            uint8_t cand = (uint8_t)((s_rr_cursor + k) % (uint32_t)SERVO_COUNT);
            if (s_servos[cand].moving && s_servos[cand].pwm_started) {
                s_active_servo              = cand;
                s_servos[cand].last_tick_ms = now;
                break;
            }
        }
    }

    if (s_active_servo < (uint8_t)SERVO_COUNT) {
        step_single_servo((uint32_t)s_active_servo, now);
    }
#else
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        if (s_servos[i].moving) {
            step_single_servo(i, now);
        }
    }
#endif
}

bool servo_is_moving(servo_id_t servo_id)
{
    if ((uint32_t)servo_id >= (uint32_t)SERVO_COUNT) {
        return false;
    }
    return s_servos[servo_id].moving;
}

bool servo_any_moving(void)
{
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        if (s_servos[i].moving) {
            return true;
        }
    }
    return false;
}

/* -------------------------------------------------------------------------- */
/* Non-blocking sequential pick-and-place demo (strictly 1 motor per step)    */
/* -------------------------------------------------------------------------- */
void servo_demo_start(void)
{
    if (s_demo_step != DEMO_IDLE) {
        return;
    }

#if SERVO_CLAW_ONLY_MODE
    s_demo_step = DEMO_CLOSE_CLAW;
    servo_move_exclusive(SERVO_CLAW, SERVO_CLAW_CLOSED_DEG, DEMO_CLAW_SPEED_DPS);
#else
    s_demo_step = DEMO_OPEN_BEFORE_PICK;
    servo_move_exclusive(SERVO_CLAW, SERVO_CLAW_OPEN_DEG, DEMO_CLAW_SPEED_DPS);
#endif
}

void servo_demo_stop(void)
{
    s_demo_step = DEMO_IDLE;
}

bool servo_demo_is_running(void)
{
    return (s_demo_step != DEMO_IDLE);
}

void servo_demo_update(void)
{
    if (s_demo_step == DEMO_IDLE) {
        return;
    }

    switch (s_demo_step) {
    case DEMO_OPEN_BEFORE_PICK:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_LIFT_SHOULDER_1;
            servo_move_exclusive(SERVO_SHOULDER, DEMO_LIFT_SHOULDER_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LIFT_SHOULDER_1:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_LIFT_ELBOW_1;
            servo_move_exclusive(SERVO_ELBOW, DEMO_LIFT_ELBOW_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LIFT_ELBOW_1:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_ROTATE_TO_PICK;
            servo_move_exclusive(SERVO_BASE, DEMO_PICK_BASE_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_ROTATE_TO_PICK:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_LOWER_SHOULDER_PICK;
            servo_move_exclusive(SERVO_SHOULDER, DEMO_LOWER_SHOULDER_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LOWER_SHOULDER_PICK:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_LOWER_ELBOW_PICK;
            servo_move_exclusive(SERVO_ELBOW, DEMO_LOWER_ELBOW_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LOWER_ELBOW_PICK:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_CLOSE_CLAW;
            servo_move_exclusive(SERVO_CLAW, SERVO_CLAW_CLOSED_DEG, DEMO_CLAW_SPEED_DPS);
        }
        break;

    case DEMO_CLOSE_CLAW:
        if (!servo_any_moving()) {
            s_demo_step     = DEMO_SETTLE_GRASP;
            s_demo_timer_ms = HAL_GetTick();
        }
        break;

    case DEMO_SETTLE_GRASP:
        if ((HAL_GetTick() - s_demo_timer_ms) >= DEMO_SETTLE_MS) {
            s_demo_step = DEMO_LIFT_SHOULDER_2;
            servo_move_exclusive(SERVO_SHOULDER, DEMO_LIFT_SHOULDER_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LIFT_SHOULDER_2:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_LIFT_ELBOW_2;
            servo_move_exclusive(SERVO_ELBOW, DEMO_LIFT_ELBOW_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LIFT_ELBOW_2:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_ROTATE_TO_PLACE;
            servo_move_exclusive(SERVO_BASE, DEMO_PLACE_BASE_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_ROTATE_TO_PLACE:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_LOWER_SHOULDER_PLACE;
            servo_move_exclusive(SERVO_SHOULDER, DEMO_LOWER_SHOULDER_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LOWER_SHOULDER_PLACE:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_LOWER_ELBOW_PLACE;
            servo_move_exclusive(SERVO_ELBOW, DEMO_LOWER_ELBOW_DEG, DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_LOWER_ELBOW_PLACE:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_OPEN_CLAW;
            servo_move_exclusive(SERVO_CLAW, SERVO_CLAW_OPEN_DEG, DEMO_CLAW_SPEED_DPS);
        }
        break;

    case DEMO_OPEN_CLAW:
        if (!servo_any_moving()) {
            s_demo_step     = DEMO_SETTLE_RELEASE;
            s_demo_timer_ms = HAL_GetTick();
        }
        break;

    case DEMO_SETTLE_RELEASE:
        if ((HAL_GetTick() - s_demo_timer_ms) >= DEMO_SETTLE_MS) {
            s_demo_step = DEMO_RETURN_HOME;
            servo_home(DEMO_MOVE_SPEED_DPS);
        }
        break;

    case DEMO_RETURN_HOME:
        if (!servo_any_moving()) {
            s_demo_step = DEMO_IDLE;
        }
        break;

    default:
        s_demo_step = DEMO_IDLE;
        break;
    }
}
