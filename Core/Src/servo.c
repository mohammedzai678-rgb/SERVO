/**
 * @file    servo.c
 * @brief   Non-blocking smooth ramp-hold-return driver for continuous-rotation
 *          servos (SERVO_STOP = 94, 500 + value * 1900 / 180 us), enforcing
 *          strictly ONE motor moving at a time.
 *
 *   - Base     : D12 = PA6  (TIM3_CH1)
 *   - Shoulder : D11 = PA7  (TIM3_CH2)
 *   - Elbow    : D10 = PB6  (TIM4_CH1)
 *   - Claw     : D6  = PB10 (TIM2_CH3)
 */

#include "servo.h"

typedef enum {
    PHASE_IDLE = 0,
    PHASE_RAMP_UP,
    PHASE_HOLD,
    PHASE_HOLD_CONTINUOUS,
    PHASE_RAMP_DOWN
} move_phase_t;

typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    uint8_t            stop_val;       /* Neutral stop calibration (default 94) */
    uint8_t            current_val;    /* Live value currently written to CCR   */
    uint8_t            peak_val;       /* Ramp peak target (e.g. 70 or 110)     */
    uint8_t            ramp_start_val; /* Starting value for current ramp       */
    uint8_t            step_idx;       /* 0 .. RAMP_STEPS_DEFAULT               */
    uint16_t           hold_ms;        /* Hold duration at peak_val             */
    move_phase_t       phase;
    uint32_t           phase_tick_ms;
    bool               queued;
    uint8_t            queued_target;
    uint16_t           queued_hold_ms;
    bool               pwm_on;
    float              virtual_deg;    /* Tracked visual pose (45..135 deg)     */
} servo_slot_t;

typedef enum {
    DEMO_IDLE = 0,
    DEMO_STEP_BASE_LEFT,
    DEMO_STEP_SHOULDER_DOWN,
    DEMO_STEP_ELBOW_FWD,
    DEMO_STEP_CLAW_CLOSE,
    DEMO_STEP_SHOULDER_UP,
    DEMO_STEP_ELBOW_BACK,
    DEMO_STEP_BASE_RIGHT,
    DEMO_STEP_CLAW_OPEN,
    DEMO_DONE
} demo_step_t;

#define ACTIVE_NONE 0xFFU
/* Max hold safety timeout for continuous hold button (auto-ramps down if connection lost) */
#define MAX_CONTINUOUS_HOLD_MS 2500U

static servo_slot_t s_slots[SERVO_COUNT] = {
    [SERVO_BASE]     = { .channel = TIM_CHANNEL_1, .stop_val = SERVO_STOP_DEFAULT, .virtual_deg = 90.0f },
    [SERVO_SHOULDER] = { .channel = TIM_CHANNEL_2, .stop_val = SERVO_STOP_DEFAULT, .virtual_deg = 90.0f },
    [SERVO_ELBOW]    = { .channel = TIM_CHANNEL_1, .stop_val = SERVO_STOP_DEFAULT, .virtual_deg = 90.0f },
    [SERVO_CLAW]     = { .channel = TIM_CHANNEL_3, .stop_val = SERVO_STOP_DEFAULT, .virtual_deg = 90.0f },
};

static uint8_t          s_active      = ACTIVE_NONE;
static uint8_t          s_rr_cursor   = 0U;
static uint32_t         s_gap_until   = 0U;
static demo_step_t      s_demo_step   = DEMO_IDLE;
static uint32_t         s_demo_wait   = 0U;
static volatile uint8_t s_isr_estop   = 0U; /* 1 = stop(94), 2 = cut PWM */

/* -------------------------------------------------------------------------- */
/* Hardware helpers                                                           */
/* -------------------------------------------------------------------------- */
static uint8_t clamp_u8(int32_t v, uint8_t lo, uint8_t hi)
{
    if (v < (int32_t)lo) { return lo; }
    if (v > (int32_t)hi) { return hi; }
    return (uint8_t)v;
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

uint16_t servo_value_to_pulse(uint8_t value)
{
    if (value > 180U) {
        value = 180U;
    }
    /* Exact proven formula: 500 + ((value * 1900UL) / 180) */
    return (uint16_t)(500UL + (((uint32_t)value * 1900UL) / 180UL));
}

static void write_servo_val(servo_id_t id, uint8_t value)
{
    servo_slot_t *s = &s_slots[id];
    s->current_val  = value;
    if (s->htim == NULL) {
        return;
    }
    if (!s->pwm_on) {
        __HAL_TIM_SET_COMPARE(s->htim, s->channel, servo_value_to_pulse(value));
        HAL_TIM_PWM_Start(s->htim, s->channel);
        s->pwm_on = true;
    } else {
        __HAL_TIM_SET_COMPARE(s->htim, s->channel, servo_value_to_pulse(value));
    }
}

static void force_slot_stop(servo_id_t id)
{
    servo_slot_t *s = &s_slots[id];
    s->phase        = PHASE_IDLE;
    s->queued       = false;
    s->step_idx     = 0U;
    write_servo_val(id, s->stop_val);
}

static void begin_slot_pulse(servo_id_t id, uint8_t target_val, uint16_t hold_ms, bool continuous)
{
    servo_slot_t *s = &s_slots[id];
    uint8_t safe_target = clamp_u8((int32_t)target_val, SERVO_VAL_MIN_SAFE, SERVO_VAL_MAX_SAFE);
    if (hold_ms > 2000U) {
        hold_ms = 2000U;
    }

    if (safe_target == s->stop_val) {
        force_slot_stop(id);
        return;
    }

    s->ramp_start_val = s->current_val;
    s->peak_val       = safe_target;
    s->hold_ms        = continuous ? MAX_CONTINUOUS_HOLD_MS : hold_ms;
    s->step_idx       = 0U;
    s->phase          = PHASE_RAMP_UP;
    s->phase_tick_ms  = HAL_GetTick();
    s->queued         = false;
    s_active          = (uint8_t)id;
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */
void servo_init(TIM_HandleTypeDef *htim2,
                TIM_HandleTypeDef *htim3,
                TIM_HandleTypeDef *htim4)
{
    uint32_t timer_clk = compute_apb1_timer_clk();
    uint32_t prescaler = (timer_clk >= 1000000U) ? ((timer_clk / 1000000U) - 1U) : 0U;

    s_slots[SERVO_BASE].htim     = htim3; /* PA6  = D12 (TIM3_CH1) */
    s_slots[SERVO_SHOULDER].htim = htim3; /* PA7  = D11 (TIM3_CH2) */
    s_slots[SERVO_ELBOW].htim    = htim4; /* PB6  = D10 (TIM4_CH1) */
    s_slots[SERVO_CLAW].htim     = htim2; /* PB10 = D6  (TIM2_CH3) */

    configure_timer_1mhz(htim2, prescaler);
    configure_timer_1mhz(htim3, prescaler);
    configure_timer_1mhz(htim4, prescaler);

    s_active    = ACTIVE_NONE;
    s_rr_cursor = 0U;
    s_gap_until = HAL_GetTick();
    s_demo_step = DEMO_IDLE;

    /* Start PWM on all channels at exact SERVO_STOP = 94 (1492 us), matching
     * the proven StopAll() initialization! */
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        s_slots[i].stop_val    = SERVO_STOP_DEFAULT;
        s_slots[i].virtual_deg = 90.0f;
        s_slots[i].pwm_on      = false;
        force_slot_stop((servo_id_t)i);
    }
}

void servo_move_pulse(servo_id_t id, uint8_t target_val, uint16_t hold_ms)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return;
    }

    /* Strictly ONE motor at a time: stop all other motors at SERVO_STOP (94) */
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        if (i != (uint32_t)id) {
            force_slot_stop((servo_id_t)i);
        }
    }

    begin_slot_pulse(id, target_val, hold_ms, false);
}

void servo_queue_pulse(servo_id_t id, uint8_t target_val, uint16_t hold_ms)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return;
    }
    uint8_t safe_target = clamp_u8((int32_t)target_val, SERVO_VAL_MIN_SAFE, SERVO_VAL_MAX_SAFE);
    if (safe_target == s_slots[id].stop_val) {
        return;
    }
    s_slots[id].queued         = true;
    s_slots[id].queued_target  = safe_target;
    s_slots[id].queued_hold_ms = (hold_ms > 2000U) ? 2000U : hold_ms;
}

void servo_start_hold(servo_id_t id, uint8_t target_val)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return;
    }
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        if (i != (uint32_t)id) {
            force_slot_stop((servo_id_t)i);
        }
    }
    begin_slot_pulse(id, target_val, MAX_CONTINUOUS_HOLD_MS, true);
    /* Mark hold as continuous so ramp-up transitions into PHASE_HOLD_CONTINUOUS */
    s_slots[id].hold_ms = 0xFFFFU;
}

void servo_release_hold(void)
{
    if (s_active >= (uint8_t)SERVO_COUNT) {
        return;
    }
    servo_slot_t *s = &s_slots[s_active];
    if (s->phase == PHASE_IDLE || s->phase == PHASE_RAMP_DOWN) {
        return;
    }
    /* Smoothly decelerate from current_val back to stop_val (94)! */
    s->peak_val      = s->current_val;
    s->step_idx      = RAMP_STEPS_DEFAULT;
    s->phase         = PHASE_RAMP_DOWN;
    s->phase_tick_ms = HAL_GetTick();
}

void servo_set_neutral(servo_id_t id, uint8_t stop_val)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return;
    }
    uint8_t clamped = clamp_u8((int32_t)stop_val, 75U, 115U);
    s_slots[id].stop_val = clamped;
    if (s_slots[id].phase == PHASE_IDLE) {
        write_servo_val(id, clamped);
    }
}

uint8_t servo_get_neutral(servo_id_t id)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return SERVO_STOP_DEFAULT;
    }
    return s_slots[id].stop_val;
}

void servo_stop_one(servo_id_t id)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return;
    }
    force_slot_stop(id);
    if (s_active == (uint8_t)id) {
        s_active = ACTIVE_NONE;
    }
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
}

void servo_stop_all(void)
{
    s_demo_step = DEMO_IDLE;
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        force_slot_stop((servo_id_t)i);
    }
    s_active = ACTIVE_NONE;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
}

void servo_relax_all(void)
{
    s_demo_step = DEMO_IDLE;
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        servo_slot_t *s = &s_slots[i];
        s->phase        = PHASE_IDLE;
        s->queued       = false;
        s->current_val  = s->stop_val;
        if (s->htim != NULL) {
            __HAL_TIM_SET_COMPARE(s->htim, s->channel, 0U);
            if (s->pwm_on) {
                HAL_TIM_PWM_Stop(s->htim, s->channel);
                s->pwm_on = false;
            }
        }
    }
    s_active = ACTIVE_NONE;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
}

void servo_estop_from_isr(bool cut_pwm)
{
    s_isr_estop = cut_pwm ? 2U : 1U;
}

uint8_t servo_get_current_val(servo_id_t id)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return SERVO_STOP_DEFAULT;
    }
    return s_slots[id].current_val;
}

int16_t servo_get_virtual_deg(servo_id_t id)
{
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return 90;
    }
    return (int16_t)(s_slots[id].virtual_deg + 0.5f);
}

void servo_reset_virtual_home(void)
{
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        s_slots[i].virtual_deg = 90.0f;
    }
}

/* -------------------------------------------------------------------------- */
/* Non-blocking 10 ms SmoothSingle State Machine (exact 30-step ramp math)    */
/* -------------------------------------------------------------------------- */
static void step_active_slot(servo_id_t id, uint32_t now)
{
    servo_slot_t *s = &s_slots[id];

    if (s->phase == PHASE_RAMP_UP) {
        if ((now - s->phase_tick_ms) < RAMP_DELAY_MS) {
            return;
        }
        s->phase_tick_ms = now;
        s->step_idx++;

        int16_t diff = (int16_t)s->peak_val - (int16_t)s->ramp_start_val;
        uint8_t val  = (uint8_t)((int16_t)s->ramp_start_val +
                       ((diff * (int16_t)s->step_idx) / (int16_t)RAMP_STEPS_DEFAULT));
        write_servo_val(id, val);
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);

        /* Integrate approximate visual pose change for UI feedback */
        s->virtual_deg += ((float)((int16_t)val - (int16_t)s->stop_val)) * 0.015f;
        if (s->virtual_deg < 45.0f)  { s->virtual_deg = 45.0f; }
        if (s->virtual_deg > 135.0f) { s->virtual_deg = 135.0f; }

        if (s->step_idx >= RAMP_STEPS_DEFAULT) {
            s->phase_tick_ms = now;
            s->phase = (s->hold_ms == 0xFFFFU) ? PHASE_HOLD_CONTINUOUS : PHASE_HOLD;
        }
        return;
    }

    if (s->phase == PHASE_HOLD) {
        if ((now - s->phase_tick_ms) >= s->hold_ms) {
            s->step_idx      = RAMP_STEPS_DEFAULT;
            s->phase         = PHASE_RAMP_DOWN;
            s->phase_tick_ms = now;
        } else {
            s->virtual_deg += ((float)((int16_t)s->current_val - (int16_t)s->stop_val)) * 0.002f;
            if (s->virtual_deg < 45.0f)  { s->virtual_deg = 45.0f; }
            if (s->virtual_deg > 135.0f) { s->virtual_deg = 135.0f; }
        }
        return;
    }

    if (s->phase == PHASE_HOLD_CONTINUOUS) {
        /* Safety timeout so a lost release packet never spins forever */
        if ((now - s->phase_tick_ms) >= MAX_CONTINUOUS_HOLD_MS) {
            servo_release_hold();
        } else {
            s->virtual_deg += ((float)((int16_t)s->current_val - (int16_t)s->stop_val)) * 0.002f;
            if (s->virtual_deg < 45.0f)  { s->virtual_deg = 45.0f; }
            if (s->virtual_deg > 135.0f) { s->virtual_deg = 135.0f; }
        }
        return;
    }

    if (s->phase == PHASE_RAMP_DOWN) {
        if ((now - s->phase_tick_ms) < RAMP_DELAY_MS) {
            return;
        }
        s->phase_tick_ms = now;
        if (s->step_idx > 0U) {
            s->step_idx--;
        }

        int16_t diff = (int16_t)s->peak_val - (int16_t)s->stop_val;
        uint8_t val  = (uint8_t)((int16_t)s->stop_val +
                       ((diff * (int16_t)s->step_idx) / (int16_t)RAMP_STEPS_DEFAULT));
        write_servo_val(id, val);
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);

        s->virtual_deg += ((float)((int16_t)val - (int16_t)s->stop_val)) * 0.015f;
        if (s->virtual_deg < 45.0f)  { s->virtual_deg = 45.0f; }
        if (s->virtual_deg > 135.0f) { s->virtual_deg = 135.0f; }

        if (s->step_idx == 0U) {
            write_servo_val(id, s->stop_val);
            s->phase = PHASE_IDLE;
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        }
    }
}

void servo_update(void)
{
    if (s_isr_estop != 0U) {
        uint8_t mode = s_isr_estop;
        s_isr_estop  = 0U;
        /* Both '@' and '!' immediately stop all servos at SERVO_STOP = 94;
         * '!' additionally sets SERVO_STOP first so continuous servos brake,
         * preventing uncontrolled coasting. */
        (void)mode;
        servo_stop_all();
        return;
    }

    uint32_t now = HAL_GetTick();

    if (s_active < (uint8_t)SERVO_COUNT) {
        step_active_slot((servo_id_t)s_active, now);
        if (s_slots[s_active].phase == PHASE_IDLE) {
            s_rr_cursor = (uint8_t)((s_active + 1U) % (uint8_t)SERVO_COUNT);
            s_active    = ACTIVE_NONE;
            s_gap_until = now + INTER_MOTOR_GAP_MS;
        }
        return;
    }

    /* Pick next queued pulse (strictly 1 motor at a time after calm gap) */
    if ((int32_t)(now - s_gap_until) < 0) {
        return;
    }
    for (uint32_t k = 0U; k < (uint32_t)SERVO_COUNT; k++) {
        uint8_t cand = (uint8_t)((s_rr_cursor + k) % (uint32_t)SERVO_COUNT);
        if (s_slots[cand].queued) {
            begin_slot_pulse(
                (servo_id_t)cand,
                s_slots[cand].queued_target,
                s_slots[cand].queued_hold_ms,
                false
            );
            break;
        }
    }
}

bool servo_any_moving(void)
{
    if (s_active < (uint8_t)SERVO_COUNT) {
        return true;
    }
    for (uint32_t i = 0U; i < (uint32_t)SERVO_COUNT; i++) {
        if (s_slots[i].phase != PHASE_IDLE || s_slots[i].queued) {
            return true;
        }
    }
    return false;
}

/* -------------------------------------------------------------------------- */
/* Non-blocking 1-motor-at-a-time Demo using exact smooth MoveSingle pulses   */
/* -------------------------------------------------------------------------- */
void servo_demo_start(void)
{
    if (s_demo_step != DEMO_IDLE) {
        return;
    }
    s_demo_step = DEMO_STEP_BASE_LEFT;
    servo_move_pulse(SERVO_BASE, BASE_LEFT_VAL, BASE_HOLD_TIME_MS);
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
    if (s_demo_step == DEMO_IDLE || servo_any_moving()) {
        return;
    }
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - s_demo_wait) < 0) {
        return;
    }

    switch (s_demo_step) {
    case DEMO_STEP_BASE_LEFT:
        s_demo_step = DEMO_STEP_SHOULDER_DOWN;
        s_demo_wait = now + 250U;
        servo_move_pulse(SERVO_SHOULDER, SHOULDER_DOWN_VAL, ARM_HOLD_TIME_MS);
        break;
    case DEMO_STEP_SHOULDER_DOWN:
        s_demo_step = DEMO_STEP_ELBOW_FWD;
        s_demo_wait = now + 250U;
        servo_move_pulse(SERVO_ELBOW, ELBOW_FORWARD_VAL, ELBOW_HOLD_TIME_MS);
        break;
    case DEMO_STEP_ELBOW_FWD:
        s_demo_step = DEMO_STEP_CLAW_CLOSE;
        s_demo_wait = now + 250U;
        servo_move_pulse(SERVO_CLAW, CLAW_CLOSE_VAL, CLAW_HOLD_TIME_MS);
        break;
    case DEMO_STEP_CLAW_CLOSE:
        s_demo_step = DEMO_STEP_SHOULDER_UP;
        s_demo_wait = now + 250U;
        servo_move_pulse(SERVO_SHOULDER, SHOULDER_UP_VAL, ARM_HOLD_TIME_MS);
        break;
    case DEMO_STEP_SHOULDER_UP:
        s_demo_step = DEMO_STEP_ELBOW_BACK;
        s_demo_wait = now + 250U;
        servo_move_pulse(SERVO_ELBOW, ELBOW_BACKWARD_VAL, ELBOW_HOLD_TIME_MS);
        break;
    case DEMO_STEP_ELBOW_BACK:
        s_demo_step = DEMO_STEP_BASE_RIGHT;
        s_demo_wait = now + 250U;
        servo_move_pulse(SERVO_BASE, BASE_RIGHT_VAL, BASE_HOLD_TIME_MS);
        break;
    case DEMO_STEP_BASE_RIGHT:
        s_demo_step = DEMO_STEP_CLAW_OPEN;
        s_demo_wait = now + 250U;
        servo_move_pulse(SERVO_CLAW, CLAW_OPEN_VAL, CLAW_HOLD_TIME_MS);
        break;
    case DEMO_STEP_CLAW_OPEN:
    default:
        s_demo_step = DEMO_IDLE;
        servo_stop_all();
        break;
    }
}
