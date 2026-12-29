/**
 * @file    main.c
 * @brief   4-servo robotic arm for NUCLEO-F401RE / NUCLEO-F446RE.
 *          Same logic as the ESP32 sketch, written with STM32 HAL, plus full
 *          claw control & structured telemetry/waypoint commands for the
 *          Python Brain-Signal / File-to-Motion Dashboard and ESP32 bridge.
 *
 *          Commands are accepted simultaneously on:
 *            - USART2 (USB ST-LINK Virtual COM Port: PA2 TX, PA3 RX), 115200 8N1
 *            - USART1 (ESP32 Wireless Bridge: D8 = PA9 TX, D2 = PA10 RX), 115200 8N1
 *
 *          Self-contained: configures all timers, GPIOs, IR sensors, buzzer,
 *          UARTs, and Flash power-cut recovery directly in this file.
 */

#include "main.h"
#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================
 * PIN CONFIGURATION
 * ============================================ */

#define BASE_PORT       GPIOB
#define BASE_PIN        GPIO_PIN_10     /* D6  - TIM2 CH3 */
#define SHOULDER_PORT   GPIOB
#define SHOULDER_PIN    GPIO_PIN_4      /* D5  - TIM3 CH1 */
#define ELBOW_PORT      GPIOC
#define ELBOW_PIN       GPIO_PIN_7      /* D9  - TIM3 CH2 */
#define JAW_PORT        GPIOB
#define JAW_PIN         GPIO_PIN_6      /* D10 - TIM4 CH1 */

#define IR_PORT         GPIOA
#define IR_LEFT_PIN     GPIO_PIN_0      /* A0 */
#define IR_RIGHT_PIN    GPIO_PIN_1      /* A1 */

#define BUZZER_PORT     GPIOA
#define BUZZER_PIN      GPIO_PIN_8      /* D7 */

/* ============================================
 * IR SENSOR, BUZZER AND AVOIDANCE SETTINGS
 * ============================================ */

#define IR_DETECTED     GPIO_PIN_RESET  /* most IR modules give LOW on object */

static const float AVOID_ANGLE = 30.0f;      /* base moves this far away */
static const int MAX_AVOID_TRIES = 2;        /* then stop and wait */
static const uint32_t IR_CONFIRM_TIME = 40;  /* noise filter (ms) */
static const uint32_t BEEP_TIME = 150;       /* beep on/off time (ms) */

typedef enum { NORMAL, BACKING_AWAY, PASSING, WAITING } AvoidState;

static AvoidState avoidState = NORMAL;
static float avoidBase = 0.0f;
static int avoidTries = 0;

/* Disabled by default at boot so active-low buzzers on D7 (PA8) never ring
 * continuously and desk/wire reflections on A0/A1 do not block arm motion.
 * Enable anytime via I1 (IR) and BZ1 (Buzzer). */
static bool irEnabled = false;
static bool buzzerEnabled = false;
static bool buzzerActiveLow = true;
static uint32_t buzzerTestUntil = 0U;
static bool leftObject = false;
static bool rightObject = false;

/* ============================================
 * SERVOS
 * ============================================ */

/* Kept non-static so CubeMX/IT startup files stay link-compatible */
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    int minPulse;   /* microseconds at 0 degrees   */
    int maxPulse;   /* microseconds at 180 degrees */
} Servo;

/* Full 500..2500 us pulse span on all 4 channels (including Jaw on D10/PB6)
 * so the 360-deg Jaw servo gets full opening/closing torque instead of weak
 * 1333..1666 us drive. */
static const Servo baseServo     = { &htim2, TIM_CHANNEL_3, 500, 2500 };
static const Servo shoulderServo = { &htim3, TIM_CHANNEL_1, 500, 2500 };
static const Servo elbowServo    = { &htim3, TIM_CHANNEL_2, 500, 2500 };
static const Servo jawServo      = { &htim4, TIM_CHANNEL_1, 500, 2500 };

/* ============================================
 * INITIAL POSITIONS
 * ============================================ */

static float basePos = 70.0f;
static float shoulderPos = 150.0f;
static float elbowPos = 170.0f;

static float baseTarget = 70.0f;
static float shoulderTarget = 150.0f;
static float elbowTarget = 170.0f;

/* ============================================
 * BASE, SHOULDER AND ELBOW ANGLES
 * ============================================ */

static const float BASE_LEFT = 170.0f;
static const float BASE_RIGHT = 0.0f;
static const float BASE_CENTER = 70.0f;

static const float SHOULDER_UP = 90.0f;
static const float SHOULDER_DOWN = 150.0f;
static const float SHOULDER_MIN_SAFE = 75.0f;
static const float SHOULDER_MAX_SAFE = 165.0f;

static const float ELBOW_UP = 120.0f;
/* Elbow angle that makes the forearm straight with the upper arm.
 * Find it with the + and - keys, then type it here. */
static const float ELBOW_STRAIGHT = 170.0f;
static const float ELBOW_MIN_SAFE = 90.0f;
static const float ELBOW_MAX_SAFE = 175.0f;

/* ============================================
 * SMOOTH MOVEMENT SETTINGS
 * ============================================ */

static const uint32_t MOVE_INTERVAL = 20;

static const float MAX_STEP = 1.0f;
static const float RESPONSE = 0.12f;

/* Faster version used only for the base rotation */
static const float BASE_MAX_STEP = 2.0f;     /* higher = faster rotation */
static const float BASE_RESPONSE = 0.15f;

static float speedScale = 1.0f;              /* adjustable via V<10..200> (%) */
static uint32_t previousMoveTime = 0;
static uint32_t lastActiveMoveTick = 0;

/* ============================================
 * JAW / CLAW SETTINGS (360-DEG DEFAULT + 180-DEG MODE OPTION)
 * ============================================ */

static const int JAW_OPEN = 135;             /* ~2000 us strong open drive  */
static const int JAW_CLOSE = 45;             /* ~1000 us strong close drive */
static int jawStop = 87;                     /* hardware-calibrated neutral stop (tunable via N<75..110>) */

static uint32_t jawOpenTime = 480;           /* ms to spin open completely  */
static uint32_t jawCloseTime = 480;          /* ms to spin closed completely */
static const uint32_t JAW_STAGGER_MS = 220;  /* avoids 3-motor 5V inrush sag */

static bool jawPositionalMode = false;       /* false = 360 timed (default), true = 180 hold (JM1) */
static int jawPositionalAngle = 60;

static uint32_t jawStartTime = 0;
static uint32_t jawDuration = 0;
static bool jawRunning = false;
static bool jawIsOpen = false;
static bool jawStateKnown = false;

static bool jawPending = false;
static bool jawPendingOpen = false;
static uint32_t jawPendingDuration = 0;
static uint32_t jawPendingReadyAt = 0;

/* ============================================
 * NON-BLOCKING DEMO SEQUENCE (D1 / B1 BUTTON)
 * ============================================ */

static uint8_t demoStep = 0;
static uint32_t demoStepTick = 0;

/* ============================================
 * POWER CUT RECOVERY SETTINGS
 * ============================================ */

static const uint32_t SAVE_INTERVAL = 500;

/* The last flash sector (128 KB) of the F401RE / F446RE stores the position.
 * Each save uses the next free 4 bytes, so the flash does not wear out. */
#ifndef SAVE_ADDRESS
#define SAVE_ADDRESS    0x08060000U
#endif
#define SAVE_SECTOR     FLASH_SECTOR_7
#define SAVE_SLOTS      (0x20000U / 4U)
#define EMPTY_SLOT      0xFFFFFFFFU

static uint32_t nextSlot = 0;
static uint32_t lastRecord = EMPTY_SLOT;

/* ============================================
 * RETURN ANGLES AFTER POWER COMES BACK
 * ============================================ */

static const float RETURN_BASE = 70.0f;       /* 0 to 170 */
static const float RETURN_SHOULDER = 100.0f;  /* 90 (up) to 150 (down) */
static const float RETURN_ELBOW = 130.0f;     /* W uses 120, S uses 170 */

/* ============================================
 * DUAL SERIAL (USART2 USB + USART1 ESP32)
 * ============================================ */

#define RX_SIZE          256U
#define CMD_LINE_MAX     48U
#define SINGLE_KEY_WAIT  20U   /* ms wait to distinguish bare keypress vs line cmd */

typedef struct {
    USART_TypeDef *port;
    char           ring[RX_SIZE];
    uint32_t       head;
    uint32_t       tail;
    char           line[CMD_LINE_MAX];
    uint16_t       lineLen;
    uint32_t       lastByteTick;
} SerialChannel;

static SerialChannel usbChan = { .port = USART2 };
static SerialChannel espChan = { .port = USART1 };

static void freezeAllImmediate(void);

static void serial_poll_channel(SerialChannel *ch)
{
    uint32_t status = ch->port->SR;

    if (status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE)) {
        char c = (char)ch->port->DR;    /* reading DR also clears error flags */

        if ((status & USART_SR_RXNE) && !(status & (USART_SR_NE | USART_SR_FE))) {
            /* Instant emergency freeze on '!' without waiting for newline */
            if (c == '!') {
                ch->head = 0U;
                ch->tail = 0U;
                ch->lineLen = 0U;
                freezeAllImmediate();
                return;
            }
            uint32_t next = (ch->head + 1U) % RX_SIZE;
            if (next != ch->tail) {
                ch->ring[ch->head] = c;
                ch->head = next;
            }
        }
    }
}

static void serial_poll(void)
{
    serial_poll_channel(&usbChan);
    serial_poll_channel(&espChan);
}

static bool channel_read_byte(SerialChannel *ch, char *c)
{
    if (ch->tail == ch->head) {
        return false;
    }
    *c = ch->ring[ch->tail];
    ch->tail = (ch->tail + 1U) % RX_SIZE;
    return true;
}

static void serial_send(USART_TypeDef *port, const char *text)
{
    while (*text) {
        while (!(port->SR & USART_SR_TXE)) {
            serial_poll();          /* don't miss commands while printing */
        }
        port->DR = (uint8_t)*text++;
    }
}

static void serial_reply_port(USART_TypeDef *port, const char *text)
{
    if (port != NULL) {
        serial_send(port, text);
        serial_send(port, "\r\n");
    }
}

static void serial_println(const char *text)
{
    serial_send(USART2, text);
    serial_send(USART2, "\r\n");
    serial_send(USART1, text);
    serial_send(USART1, "\r\n");
}

static void print_angle(const char *name, float angle)
{
    char line[32];
    snprintf(line, sizeof(line), "%s: %d DEG", name, (int)(angle + 0.5f));
    serial_println(line);
}

/* ============================================
 * SERVO OUTPUT
 * ============================================ */

static uint32_t servo_pulse(const Servo *servo, int angle)
{
    if (angle < 0)
        angle = 0;
    if (angle > 180)
        angle = 180;

    return (uint32_t)(servo->minPulse +
                      (angle * (servo->maxPulse - servo->minPulse)) / 180);
}

static void servo_write(const Servo *servo, int angle)
{
    __HAL_TIM_SET_COMPARE(servo->timer, servo->channel,
                          servo_pulse(servo, angle));
}

/* Starts the signal directly at 'angle' (no jump to the middle first) */
static void servo_attach(const Servo *servo, GPIO_TypeDef *port,
                         uint16_t pin, uint8_t alternate, int angle)
{
    TIM_OC_InitTypeDef output = {0};
    GPIO_InitTypeDef gpio = {0};

    output.OCMode     = TIM_OCMODE_PWM1;
    output.Pulse      = servo_pulse(servo, angle);
    output.OCPolarity = TIM_OCPOLARITY_HIGH;
    output.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(servo->timer, &output, servo->channel) != HAL_OK) {
        Error_Handler();
    }

    gpio.Pin       = pin;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = alternate;
    HAL_GPIO_Init(port, &gpio);

    HAL_TIM_PWM_Start(servo->timer, servo->channel);
}

/* 50 Hz timer, 1 count = 1 microsecond */
static void servo_timer_init(TIM_HandleTypeDef *timer, TIM_TypeDef *instance)
{
    RCC_ClkInitTypeDef clk = {0};
    uint32_t flashLatency = 0U;
    HAL_RCC_GetClockConfig(&clk, &flashLatency);
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    uint32_t timClk = (clk.APB1CLKDivider != RCC_HCLK_DIV1) ? (pclk1 * 2U) : pclk1;

    timer->Instance               = instance;
    timer->Init.Prescaler         = (timClk / 1000000U) - 1U;
    timer->Init.CounterMode       = TIM_COUNTERMODE_UP;
    timer->Init.Period            = 20000U - 1U;
    timer->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(timer) != HAL_OK) {
        Error_Handler();
    }
}

/* ============================================
 * SMOOTH POSITION CALCULATION
 * ============================================ */

static float limit_value(float value, float low, float high)
{
    if (value < low)
        return low;
    if (value > high)
        return high;
    return value;
}

static float smoothStep(float current, float target,
                        float response, float maxStep)
{
    float difference = target - current;

    if (fabsf(difference) < 0.4f) {
        return target;
    }

    float effResp = (speedScale < 1.0f) ? (response * (0.4f + 0.6f * speedScale)) : response;
    float scaledMax = maxStep * speedScale;
    if (scaledMax < 0.10f) {
        scaledMax = 0.10f;
    }
    return current + limit_value(difference * effResp, -scaledMax, scaledMax);
}

static float smoothMovement(float current, float target)
{
    return smoothStep(current, target, RESPONSE, MAX_STEP);
}

static float smoothBase(float current, float target)
{
    return smoothStep(current, target, BASE_RESPONSE, BASE_MAX_STEP);
}

static bool reached(float current, float target)
{
    return fabsf(target - current) < 0.5f;
}

static bool armIsMoving(void)
{
    return !reached(basePos, baseTarget) ||
           !reached(shoulderPos, shoulderTarget) ||
           !reached(elbowPos, elbowTarget);
}

/* ============================================
 * IR SENSORS
 * ============================================ */

/* Returns true only if the object is seen for IR_CONFIRM_TIME */
static bool readIR(uint16_t pin, uint32_t *seenSince)
{
    if (!irEnabled || HAL_GPIO_ReadPin(IR_PORT, pin) != IR_DETECTED) {
        *seenSince = 0;
        return false;
    }

    if (*seenSince == 0)
        *seenSince = HAL_GetTick();

    return (HAL_GetTick() - *seenSince) >= IR_CONFIRM_TIME;
}

static void updateSensors(void)
{
    static uint32_t leftSince = 0;
    static uint32_t rightSince = 0;

    bool left = readIR(IR_LEFT_PIN, &leftSince);
    bool right = readIR(IR_RIGHT_PIN, &rightSince);

    if (left && !leftObject)
        serial_println("OBJECT DETECTED ON LEFT");

    if (right && !rightObject)
        serial_println("OBJECT DETECTED ON RIGHT");

    leftObject = left;
    rightObject = right;
}

/* ============================================
 * BUZZER ON D7 (PA8) - HIGH-Z SILENT OFF STATE
 * ============================================
 * PA8 is a 5V-tolerant (FT) GPIO on STM32F401RE / STM32F446RE.
 * Putting PA8 in High-Z Input (GPIO_NOPULL) when OFF guarantees 0 uA pin
 * current and 100% silence on ALL buzzer modules (5V Active-LOW PNP, 3.3V
 * Active-LOW PNP, and Active-HIGH NPN/direct buzzers). */

static void setBuzzerPin(bool active, bool force)
{
    static int8_t lastState = -1;
    int8_t targetState = active ? (buzzerActiveLow ? 1 : 2) : 0;

    if (!force && lastState == targetState) {
        return;
    }
    lastState = targetState;

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = BUZZER_PIN;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    if (!active) {
        gpio.Mode = GPIO_MODE_INPUT;
        HAL_GPIO_Init(BUZZER_PORT, &gpio);
    } else if (buzzerActiveLow) {
        HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
        gpio.Mode = GPIO_MODE_OUTPUT_OD;
        HAL_GPIO_Init(BUZZER_PORT, &gpio);
    } else {
        HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);
        gpio.Mode = GPIO_MODE_OUTPUT_PP;
        HAL_GPIO_Init(BUZZER_PORT, &gpio);
    }
}

static void updateBuzzer(void)
{
    uint32_t now = HAL_GetTick();
    bool testBeep = (buzzerTestUntil != 0U) && ((int32_t)(buzzerTestUntil - now) > 0);
    if (!testBeep && buzzerTestUntil != 0U) {
        buzzerTestUntil = 0U;
    }

    bool irBeep = buzzerEnabled && irEnabled && (leftObject || rightObject)
                  && ((now / BEEP_TIME) % 2U == 0U);

    setBuzzerPin(testBeep || irBeep, false);
}

/* ============================================
 * OBSTACLE AVOIDANCE
 * ============================================ */

static void resetAvoidance(void)
{
    avoidState = NORMAL;
    avoidTries = 0;
}

static void waitForClear(void)
{
    avoidState = WAITING;
    serial_println("PATH BLOCKED - WAITING");
}

static void startAvoid(void)
{
    /* Objects on both sides, or too many tries: stop */
    if ((leftObject && rightObject) || avoidTries >= MAX_AVOID_TRIES) {
        waitForClear();
        return;
    }

    avoidTries++;

    /* Left = bigger angle, so move away by reducing it */
    float offset = leftObject ? -AVOID_ANGLE : AVOID_ANGLE;

    avoidBase = limit_value(basePos + offset, BASE_RIGHT, BASE_LEFT);

    avoidState = BACKING_AWAY;

    serial_println("MOVING AWAY AND LIFTING ARM");
}

/* Is there an object on the side the base is heading to?
 * If the base is not turning, either side counts. */
static bool pathBlocked(void)
{
    float difference = baseTarget - basePos;

    return (leftObject && difference > -0.5f) ||
           (rightObject && difference < 0.5f);
}

/* ============================================
 * UPDATE ALL ARM MOTORS
 * ============================================ */

static void updateArm(void)
{
    uint32_t now = HAL_GetTick();
    if (now - previousMoveTime < MOVE_INTERVAL)
        return;

    previousMoveTime = now;

    bool moving = armIsMoving();
    if (moving || jawRunning) {
        lastActiveMoveTick = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    } else {
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    }

    /* Decide what to do */
    switch (avoidState) {

    case NORMAL:
        if (!moving)
            avoidTries = 0;
        else if (pathBlocked())
            startAvoid();
        break;

    case BACKING_AWAY:
        /* Something on the side we are backing into */
        if ((avoidBase < basePos - 0.5f && rightObject) ||
            (avoidBase > basePos + 0.5f && leftObject)) {
            waitForClear();
        }
        else if (reached(basePos, avoidBase) &&
                 reached(shoulderPos, SHOULDER_UP) &&
                 reached(elbowPos, ELBOW_UP)) {
            avoidState = PASSING;
            serial_println("GOING TO DESTINATION");
        }
        break;

    case PASSING:
        if (reached(basePos, baseTarget))
            avoidState = NORMAL;
        else if (pathBlocked())
            startAvoid();
        break;

    case WAITING:
        if (!leftObject && !rightObject) {
            resetAvoidance();
            serial_println("PATH CLEAR - CONTINUING");
        }
        break;
    }

    /* Choose where the motors should go now.
     * baseTarget etc. always remain the final destination. */
    float goalBase = baseTarget;
    float goalShoulder = shoulderTarget;
    float goalElbow = elbowTarget;

    if (avoidState == BACKING_AWAY) {
        goalBase = avoidBase;
        goalShoulder = SHOULDER_UP;
        goalElbow = ELBOW_UP;
    }
    else if (avoidState == PASSING) {
        goalShoulder = SHOULDER_UP;
        goalElbow = ELBOW_UP;
    }
    else if (avoidState == WAITING) {
        goalBase = basePos;
        goalShoulder = shoulderPos;
        goalElbow = elbowPos;
    }

    basePos = smoothBase(basePos, goalBase);
    shoulderPos = smoothMovement(shoulderPos, goalShoulder);
    elbowPos = smoothMovement(elbowPos, goalElbow);

    servo_write(&baseServo, (int)(basePos + 0.5f));
    servo_write(&shoulderServo, (int)(shoulderPos + 0.5f));
    servo_write(&elbowServo, (int)(elbowPos + 0.5f));
}

/* ============================================
 * JAW / CLAW CONTROL (RELIABLE OPEN & CLOSE)
 * ============================================ */

static void startJawNow(bool open, uint32_t durationMs)
{
    jawPending = false;
    jawIsOpen = open;
    jawStateKnown = true;

    if (jawPositionalMode) {
        jawRunning = false;
        jawPositionalAngle = open ? JAW_OPEN : JAW_CLOSE;
        servo_write(&jawServo, jawPositionalAngle);
        serial_println(open ? "JAW OPEN (180 MODE)" : "JAW CLOSED (180 MODE)");
        return;
    }

    jawRunning = true;
    jawStartTime = HAL_GetTick();
    jawDuration = (durationMs > 0U) ? durationMs : (open ? jawOpenTime : jawCloseTime);
    lastActiveMoveTick = jawStartTime;

    servo_write(&jawServo, open ? JAW_OPEN : JAW_CLOSE);
    serial_println(open ? "JAW OPENING" : "JAW CLOSING");
}

static void stopJawImmediate(void)
{
    jawPending = false;
    if (jawRunning || !jawPositionalMode) {
        servo_write(&jawServo, jawStop);
    }
    jawRunning = false;
}

/**
 * @brief Force-actuate Jaw Open or Close immediately (used by explicit claw
 *        buttons / commands O, K, C1, C0, JO, JC so it ALWAYS responds even if
 *        clicked repeatedly or reversing mid-travel).
 */
static void moveJawForce(bool open, uint32_t durationMs)
{
    startJawNow(open, durationMs);
}

/**
 * @brief State-tracked Jaw transition (used by W, S, X, and P<b>,<s>,<e>,<j>).
 *        Staggers start by JAW_STAGGER_MS if arm joints are simultaneously
 *        accelerating so Nucleo 5V current never sags during claw travel.
 */
static void moveJaw(bool open)
{
    if (jawStateKnown && !jawRunning && !jawPending && jawIsOpen == open) {
        return;
    }
    if (jawPending && jawPendingOpen == open) {
        return;
    }
    if (jawRunning && jawIsOpen == open) {
        return;
    }

    uint32_t dur = open ? jawOpenTime : jawCloseTime;
    if (armIsMoving() && !jawPositionalMode) {
        jawPending = true;
        jawPendingOpen = open;
        jawPendingDuration = dur;
        jawPendingReadyAt = HAL_GetTick() + JAW_STAGGER_MS;
        return;
    }
    startJawNow(open, dur);
}

static void updateJaw(void)
{
    uint32_t now = HAL_GetTick();

    if (jawPending && (int32_t)(now - jawPendingReadyAt) >= 0) {
        startJawNow(jawPendingOpen, jawPendingDuration);
    }

    if (!jawRunning)
        return;

    if ((now - jawStartTime) >= jawDuration) {
        servo_write(&jawServo, jawStop);
        jawRunning = false;
        serial_println("JAW STOPPED");
    }
}

static void freezeAllImmediate(void)
{
    demoStep = 0;
    resetAvoidance();
    baseTarget = basePos;
    shoulderTarget = shoulderPos;
    elbowTarget = elbowPos;
    stopJawImmediate();
}

/* ============================================
 * BASE MOVEMENT
 * ============================================ */

static void moveLeft(void)
{
    baseTarget = BASE_LEFT;
    serial_println("BASE LEFT - 170 DEG");
}

static void moveRight(void)
{
    baseTarget = BASE_RIGHT;
    serial_println("BASE RIGHT - 0 DEG");
}

static void moveCenter(void)
{
    baseTarget = BASE_CENTER;
    serial_println("BASE CENTER - 70 DEG");
}

/* ============================================
 * ARM UP / ARM DOWN / HOME / ELBOW ADJUST
 * ============================================ */

static void moveUp(void)
{
    shoulderTarget = SHOULDER_UP;
    elbowTarget = ELBOW_UP;

    moveJaw(false);

    serial_println("ARM MOVING UP");
    print_angle("SHOULDER", SHOULDER_UP);
    print_angle("ELBOW", ELBOW_UP);
    serial_println("JAW: CLOSING");
}

static void moveDown(void)
{
    shoulderTarget = SHOULDER_DOWN;
    elbowTarget = ELBOW_STRAIGHT;

    moveJaw(true);

    serial_println("ARM MOVING DOWN");
    print_angle("SHOULDER", SHOULDER_DOWN);
    print_angle("ELBOW", ELBOW_STRAIGHT);
    serial_println("JAW: OPENING");
}

static void homePosition(void)
{
    baseTarget = BASE_CENTER;
    shoulderTarget = SHOULDER_DOWN;
    elbowTarget = ELBOW_STRAIGHT;

    moveJaw(false);

    serial_println("RETURNING TO HOME");
}

static void nudgeElbow(float step)
{
    elbowTarget = limit_value(elbowTarget + step, ELBOW_MIN_SAFE, ELBOW_MAX_SAFE);
    print_angle("ELBOW", elbowTarget);
}

static void moveToReturnPosition(void)
{
    baseTarget = RETURN_BASE;
    shoulderTarget = RETURN_SHOULDER;
    elbowTarget = RETURN_ELBOW;

    moveJaw(false);   /* close the jaw */

    serial_println("POWER BACK - GOING TO RETURN POSITION");
}

/* ============================================
 * NON-BLOCKING PICK & PLACE DEMO (D1 / B1)
 * ============================================ */

static void updateDemo(void)
{
    if (demoStep == 0 || armIsMoving() || jawRunning || jawPending) {
        return;
    }
    uint32_t now = HAL_GetTick();
    if ((now - demoStepTick) < 350U) {
        return;
    }

    switch (demoStep) {
    case 1:
        baseTarget = 145.0f;
        shoulderTarget = SHOULDER_UP;
        elbowTarget = ELBOW_UP;
        moveJawForce(true, jawOpenTime);
        demoStep = 2;
        break;
    case 2:
        shoulderTarget = SHOULDER_DOWN;
        elbowTarget = ELBOW_STRAIGHT;
        demoStep = 3;
        break;
    case 3:
        moveJawForce(false, jawCloseTime);
        demoStep = 4;
        break;
    case 4:
        shoulderTarget = SHOULDER_UP;
        elbowTarget = ELBOW_UP;
        demoStep = 5;
        break;
    case 5:
        baseTarget = 15.0f;
        demoStep = 6;
        break;
    case 6:
        shoulderTarget = SHOULDER_DOWN;
        elbowTarget = ELBOW_STRAIGHT;
        demoStep = 7;
        break;
    case 7:
        moveJawForce(true, jawOpenTime);
        demoStep = 8;
        break;
    case 8:
    default:
        moveToReturnPosition();
        demoStep = 0;
        break;
    }
    demoStepTick = now;
}

static void pollUserButton(void)
{
    static GPIO_PinState lastRaw = GPIO_PIN_SET;
    static GPIO_PinState stable = GPIO_PIN_SET;
    static uint32_t lastChange = 0U;

    GPIO_PinState raw = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
    uint32_t now = HAL_GetTick();
    if (raw != lastRaw) {
        lastRaw = raw;
        lastChange = now;
    }
    if ((now - lastChange) >= 50U && raw != stable) {
        stable = raw;
        if (stable == GPIO_PIN_RESET) {
            if (demoStep != 0) {
                freezeAllImmediate();
            } else {
                resetAvoidance();
                demoStep = 1;
                demoStepTick = 0U;
            }
        }
    }
}

/* ============================================
 * SAVE AND LOAD LAST POSITION
 * ============================================ */

/* 4 bytes: base, shoulder, elbow, (jaw bit + check number) */
static uint32_t pack_record(uint32_t base, uint32_t shoulder,
                            uint32_t elbow, bool jawOpen)
{
    uint32_t check = (base + shoulder + elbow + 0x2AU) & 0x7FU;

    return base | (shoulder << 8) | (elbow << 16) |
           (((jawOpen ? 0x80U : 0U) | check) << 24);
}

static bool record_is_good(uint32_t record)
{
    uint32_t base = record & 0xFFU;
    uint32_t shoulder = (record >> 8) & 0xFFU;
    uint32_t elbow = (record >> 16) & 0xFFU;

    return base <= 180U && shoulder <= 180U && elbow <= 180U &&
           record == pack_record(base, shoulder, elbow,
                                 (record & 0x80000000U) != 0U);
}

static void write_record(uint32_t record, bool eraseFirst)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t badSector = 0;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR |
                           FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                           FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    if (eraseFirst || nextSlot >= SAVE_SLOTS) {
        erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
        erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        erase.Sector       = SAVE_SECTOR;
        erase.NbSectors    = 1;
        if (HAL_FLASHEx_Erase(&erase, &badSector) == HAL_OK) {
            nextSlot = 0;
        }
    }

    if (nextSlot < SAVE_SLOTS && record != EMPTY_SLOT) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                              SAVE_ADDRESS + nextSlot * 4U, record) == HAL_OK) {
            lastRecord = record;
        }
        nextSlot++;
    }

    HAL_FLASH_Lock();
}

/* Writes to flash ONLY when settled at rest so Flash writes never stall UART */
static void savePosition(void)
{
    static uint32_t lastSave = 0;
    uint32_t now = HAL_GetTick();

    if (armIsMoving() || jawRunning || jawPending)
        return;

    if ((now - lastActiveMoveTick) < SAVE_INTERVAL)
        return;

    if ((now - lastSave) < SAVE_INTERVAL)
        return;

    lastSave = now;

    uint32_t record = pack_record((uint32_t)(basePos + 0.5f),
                                  (uint32_t)(shoulderPos + 0.5f),
                                  (uint32_t)(elbowPos + 0.5f),
                                  jawIsOpen);

    if (record != lastRecord)
        write_record(record, false);
}

/* Restores where the arm was when power went off */
static void loadPosition(void)
{
    const volatile uint32_t *slots = (const volatile uint32_t *)SAVE_ADDRESS;

    basePos = BASE_CENTER;
    shoulderPos = SHOULDER_DOWN;
    elbowPos = ELBOW_STRAIGHT;
    jawIsOpen = false;
    jawStateKnown = false;

    nextSlot = 0;
    while (nextSlot < SAVE_SLOTS && slots[nextSlot] != EMPTY_SLOT)
        nextSlot++;

    for (uint32_t i = nextSlot; i > 0; i--) {
        uint32_t record = slots[i - 1U];

        if (record_is_good(record)) {
            lastRecord = record;
            basePos = limit_value((float)(record & 0xFFU), BASE_RIGHT, BASE_LEFT);
            shoulderPos = limit_value((float)((record >> 8) & 0xFFU), SHOULDER_MIN_SAFE, SHOULDER_MAX_SAFE);
            elbowPos = limit_value((float)((record >> 16) & 0xFFU), ELBOW_MIN_SAFE, ELBOW_MAX_SAFE);
            jawIsOpen = (record & 0x80000000U) != 0U;
            break;
        }
    }

    /* Erasing takes 1-2 seconds, so do it now, before the arm moves */
    if (nextSlot > SAVE_SLOTS / 2U)
        write_record(lastRecord, true);

    /* Stay at this position after a restart */
    baseTarget = basePos;
    shoulderTarget = shoulderPos;
    elbowTarget = elbowPos;
}

/* ============================================
 * COMMAND PARSER (TERMINAL SINGLE-KEY + DASHBOARD LINE PROTOCOL)
 * ============================================ */

static bool str_ieq(const char *a, const char *b)
{
    while (*a && *b) {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) {
            return false;
        }
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static bool parse_int_arg(const char **pp, int minVal, int maxVal, int *out)
{
    const char *p = *pp;
    while (*p == ' ') p++;
    bool neg = false;
    if (*p == '-') { neg = true; p++; }
    else if (*p == '+') { p++; }
    if (!isdigit((unsigned char)*p)) {
        return false;
    }
    long v = 0;
    while (isdigit((unsigned char)*p)) {
        v = v * 10L + (*p - '0');
        if (v > 100000L) return false;
        p++;
    }
    if (neg) v = -v;
    if (v < minVal) v = minVal;
    if (v > maxVal) v = maxVal;
    *out = (int)v;
    *pp = p;
    return true;
}

static void sendTelemetry(USART_TypeDef *port)
{
    char buf[48];
    int jawDeg = jawPositionalMode ? jawPositionalAngle : (jawIsOpen ? JAW_OPEN : JAW_CLOSE);
    snprintf(buf, sizeof(buf), "P%d,%d,%d,%d",
             (int)(basePos + 0.5f),
             (int)(shoulderPos + 0.5f),
             (int)(elbowPos + 0.5f),
             jawDeg);
    serial_reply_port(port, buf);
    serial_reply_port(port, "OK");
}

static void executeSingleKey(USART_TypeDef *port, char command, bool sendOk)
{
    if (command != '\0' && strchr("AaDdCcWwSsXxOoKkRr+-", command) != NULL) {
        demoStep = 0;
        resetAvoidance();
    }

    switch (command) {
    case 'A':
    case 'a':
        moveLeft();
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'D':
    case 'd':
        moveRight();
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'C':
    case 'c':
        moveCenter();
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'W':
    case 'w':
        moveUp();
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'S':
    case 's':
        moveDown();
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'X':
    case 'x':
        homePosition();
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'R':
    case 'r':
    case 'H':
    case 'h':
        moveToReturnPosition();
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'O':
    case 'o':
        moveJawForce(true, jawOpenTime);
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case 'K':
    case 'k':
        moveJawForce(false, jawCloseTime);
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case '+':
        nudgeElbow(5.0f);
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case '-':
        nudgeElbow(-5.0f);
        if (sendOk) serial_reply_port(port, "OK");
        break;
    case '?':
        sendTelemetry(port);
        break;
    default:
        if (sendOk) serial_reply_port(port, "ERR");
        break;
    }
}

static void executeLine(USART_TypeDef *port, const char *rawLine)
{
    while (*rawLine == ' ' || *rawLine == '\t') rawLine++;
    if (*rawLine == '\0') return;

    /* Single-character command */
    if (rawLine[1] == '\0') {
        executeSingleKey(port, rawLine[0], true);
        return;
    }

    /* Named multi-char commands */
    if (str_ieq(rawLine, "STOP") || str_ieq(rawLine, "ESTOP") || str_ieq(rawLine, "FREEZE")) {
        freezeAllImmediate();
        serial_reply_port(port, "OK");
        return;
    }
    if (str_ieq(rawLine, "HOME")) {
        demoStep = 0;
        resetAvoidance();
        homePosition();
        serial_reply_port(port, "OK");
        return;
    }
    if (str_ieq(rawLine, "RETURN")) {
        demoStep = 0;
        resetAvoidance();
        moveToReturnPosition();
        serial_reply_port(port, "OK");
        return;
    }

    char head = (char)toupper((unsigned char)rawLine[0]);
    const char *p = &rawLine[1];
    int v1 = 0, v2 = 0, v3 = 0, v4 = 0;

    switch (head) {
    case 'B': /* B<0..170> -> Base target angle | BZ0/BZ1/BZT/BZP0/BZP1 -> D7 Buzzer control */
        if (toupper((unsigned char)*p) == 'Z') {
            p++;
            if (strcmp(p, "0") == 0) {
                buzzerEnabled = false;
                buzzerTestUntil = 0U;
                setBuzzerPin(false, true);
                serial_reply_port(port, "OK");
                return;
            }
            if (strcmp(p, "1") == 0) {
                buzzerEnabled = true;
                serial_reply_port(port, "OK");
                return;
            }
            if (str_ieq(p, "T")) {
                buzzerTestUntil = HAL_GetTick() + 120U;
                serial_reply_port(port, "OK");
                return;
            }
            if (str_ieq(p, "P0")) {
                buzzerActiveLow = true;
                setBuzzerPin(false, true);
                serial_reply_port(port, "OK");
                return;
            }
            if (str_ieq(p, "P1")) {
                buzzerActiveLow = false;
                setBuzzerPin(false, true);
                serial_reply_port(port, "OK");
                return;
            }
            break;
        }
        if (parse_int_arg(&p, 0, 170, &v1) && *p == '\0') {
            demoStep = 0;
            resetAvoidance();
            baseTarget = limit_value((float)v1, BASE_RIGHT, BASE_LEFT);
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'U': /* U<75..165> -> Shoulder target angle (90=Up, 150=Down) */
    case 'S': /* S<75..165> -> Shoulder target angle alias */
        if (parse_int_arg(&p, (int)SHOULDER_MIN_SAFE, (int)SHOULDER_MAX_SAFE, &v1) && *p == '\0') {
            demoStep = 0;
            resetAvoidance();
            shoulderTarget = limit_value((float)v1, SHOULDER_MIN_SAFE, SHOULDER_MAX_SAFE);
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'E': /* E<90..175> -> Elbow target angle (120=Up, 170=Straight/Down) */
        if (parse_int_arg(&p, (int)ELBOW_MIN_SAFE, (int)ELBOW_MAX_SAFE, &v1) && *p == '\0') {
            demoStep = 0;
            resetAvoidance();
            elbowTarget = limit_value((float)v1, ELBOW_MIN_SAFE, ELBOW_MAX_SAFE);
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'G': /* G<0..180> -> Jaw state (>=95 Open, <95 Close; exact angle in JM1 mode) */
        if (parse_int_arg(&p, 0, 180, &v1) && *p == '\0') {
            demoStep = 0;
            if (jawPositionalMode) {
                jawPositionalAngle = (int)limit_value((float)v1, 35.0f, 150.0f);
                jawIsOpen = (jawPositionalAngle >= 95);
                jawStateKnown = true;
                servo_write(&jawServo, jawPositionalAngle);
            } else if (v1 >= 100) {
                moveJaw(true);
            } else if (v1 <= 80) {
                moveJaw(false);
            }
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'C': /* C1 = Force Jaw Open, C0 = Force Jaw Close */
        if (strcmp(p, "1") == 0) {
            demoStep = 0;
            moveJawForce(true, jawOpenTime);
            serial_reply_port(port, "OK");
            return;
        }
        if (strcmp(p, "0") == 0) {
            demoStep = 0;
            moveJawForce(false, jawCloseTime);
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'J': /* JO[,ms] | JC[,ms] | JS | JM0 | JM1 | JT<ms> */
        if (toupper((unsigned char)*p) == 'O') {
            p++;
            uint32_t dur = jawOpenTime;
            if (*p == ',') { p++; if (parse_int_arg(&p, 100, 2500, &v1)) dur = (uint32_t)v1; }
            demoStep = 0;
            moveJawForce(true, dur);
            serial_reply_port(port, "OK");
            return;
        }
        if (toupper((unsigned char)*p) == 'C') {
            p++;
            uint32_t dur = jawCloseTime;
            if (*p == ',') { p++; if (parse_int_arg(&p, 100, 2500, &v1)) dur = (uint32_t)v1; }
            demoStep = 0;
            moveJawForce(false, dur);
            serial_reply_port(port, "OK");
            return;
        }
        if (str_ieq(p, "S")) {
            stopJawImmediate();
            serial_reply_port(port, "OK");
            return;
        }
        if (str_ieq(p, "M0")) {
            jawPositionalMode = false;
            servo_write(&jawServo, jawStop);
            serial_reply_port(port, "OK");
            return;
        }
        if (str_ieq(p, "M1")) {
            jawPositionalMode = true;
            jawRunning = false;
            jawPending = false;
            jawPositionalAngle = jawIsOpen ? JAW_OPEN : JAW_CLOSE;
            servo_write(&jawServo, jawPositionalAngle);
            serial_reply_port(port, "OK");
            return;
        }
        if (toupper((unsigned char)*p) == 'T') {
            p++;
            if (parse_int_arg(&p, 120, 2000, &v1) && *p == '\0') {
                jawOpenTime = (uint32_t)v1;
                jawCloseTime = (uint32_t)v1;
                serial_reply_port(port, "OK");
                return;
            }
        }
        break;

    case 'N': /* N<75..110> -> Set 360-deg Jaw neutral stop angle (default 90) */
        if (*p == ',') p++;
        if (parse_int_arg(&p, 75, 110, &v1) && *p == '\0') {
            jawStop = v1;
            if (!jawRunning && !jawPositionalMode) {
                servo_write(&jawServo, jawStop);
            }
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'P': /* P<base>,<shoulder>,<elbow>,<jaw> (or A<b>,<s>,<e>,<j>) -> Atomic 4-axis pose */
    case 'A':
        if (parse_int_arg(&p, 0, 170, &v1) && *p == ',') {
            p++;
            if (parse_int_arg(&p, (int)SHOULDER_MIN_SAFE, (int)SHOULDER_MAX_SAFE, &v2) && *p == ',') {
                p++;
                if (parse_int_arg(&p, (int)ELBOW_MIN_SAFE, (int)ELBOW_MAX_SAFE, &v3) && *p == ',') {
                    p++;
                    if (parse_int_arg(&p, 0, 180, &v4) && *p == '\0') {
                        demoStep = 0;
                        resetAvoidance();
                        baseTarget = limit_value((float)v1, BASE_RIGHT, BASE_LEFT);
                        shoulderTarget = limit_value((float)v2, SHOULDER_MIN_SAFE, SHOULDER_MAX_SAFE);
                        elbowTarget = limit_value((float)v3, ELBOW_MIN_SAFE, ELBOW_MAX_SAFE);
                        if (jawPositionalMode) {
                            jawPositionalAngle = (int)limit_value((float)v4, 35.0f, 150.0f);
                            jawIsOpen = (jawPositionalAngle >= 95);
                            jawStateKnown = true;
                            servo_write(&jawServo, jawPositionalAngle);
                        } else if (v4 >= 100) {
                            moveJaw(true);
                        } else if (v4 <= 80) {
                            moveJaw(false);
                        }
                        serial_reply_port(port, "OK");
                        return;
                    }
                }
            }
        }
        break;

    case 'V': /* V<10..250> -> Smooth speed scale percentage (30 = slow brain mode, 100 = normal) */
        if (parse_int_arg(&p, 10, 250, &v1) && *p == '\0') {
            speedScale = (float)v1 / 100.0f;
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'D': /* D1 = start Pick & Place demo, D0 = stop demo */
        if (strcmp(p, "1") == 0) {
            resetAvoidance();
            demoStep = 1;
            demoStepTick = 0U;
            serial_reply_port(port, "OK");
            return;
        }
        if (strcmp(p, "0") == 0) {
            freezeAllImmediate();
            serial_reply_port(port, "OK");
            return;
        }
        break;

    case 'I': /* I1 = enable IR avoidance, I0 = disable IR avoidance */
        if (strcmp(p, "1") == 0) {
            irEnabled = true;
            serial_reply_port(port, "OK");
            return;
        }
        if (strcmp(p, "0") == 0) {
            irEnabled = false;
            leftObject = false;
            rightObject = false;
            setBuzzerPin(false, true);
            resetAvoidance();
            serial_reply_port(port, "OK");
            return;
        }
        break;

    default:
        break;
    }

    serial_reply_port(port, "ERR");
}

static void processSerialChannel(SerialChannel *ch)
{
    char c;
    while (channel_read_byte(ch, &c)) {
        ch->lastByteTick = HAL_GetTick();
        if (c == '\r' || c == '\n') {
            if (ch->lineLen > 0U) {
                ch->line[ch->lineLen] = '\0';
                executeLine(ch->port, ch->line);
                ch->lineLen = 0U;
            }
            continue;
        }
        if (ch->lineLen < (CMD_LINE_MAX - 1U)) {
            ch->line[ch->lineLen++] = c;
        }
    }

    /* Support raw single-key presses in PuTTY / Serial terminals without Enter */
    if (ch->lineLen == 1U && (HAL_GetTick() - ch->lastByteTick) >= SINGLE_KEY_WAIT) {
        char single = ch->line[0];
        ch->lineLen = 0U;
        executeSingleKey(ch->port, single, false);
    }
}

/* ============================================
 * HARDWARE SETUP
 * ============================================ */

static void uart_init(UART_HandleTypeDef *uart, USART_TypeDef *instance)
{
    uart->Instance          = instance;
    uart->Init.BaudRate     = 115200;
    uart->Init.WordLength   = UART_WORDLENGTH_8B;
    uart->Init.StopBits     = UART_STOPBITS_1;
    uart->Init.Parity       = UART_PARITY_NONE;
    uart->Init.Mode         = UART_MODE_TX_RX;
    uart->Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    uart->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(uart) != HAL_OK) {
        Error_Handler();
    }
}

static void hardware_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* Silence Buzzer D7 (PA8) immediately on reset via High-Z floating input */
    setBuzzerPin(false, true);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    uart_init(&huart2, USART2);
    uart_init(&huart1, USART1);

    /* USART2: PA2 TX, PA3 RX    USART1: PA9 TX, PA10 RX
     * Pull-up keeps an unconnected RX pin quiet. */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;   /* AF7 is used for USART1 too */
    HAL_GPIO_Init(GPIOA, &gpio);

    /* IR sensor inputs (A0 = PA0, A1 = PA1):
     * Internal PULLUP keeps unconnected/open-collector IR pins from floating LOW
     * and falsely locking obstacle avoidance, while active-low IR sensors pull LOW cleanly. */
    gpio.Pin       = IR_LEFT_PIN | IR_RIGHT_PIN;
    gpio.Mode      = GPIO_MODE_INPUT;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = 0;
    HAL_GPIO_Init(IR_PORT, &gpio);

    /* Buzzer D7 (PA8) kept in High-Z silent state (already set at top of hardware_init) */
    setBuzzerPin(false, true);

    /* Onboard LED LD2 (PA5) & USER button B1 (PC13) */
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    gpio.Pin   = LD2_Pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LD2_GPIO_Port, &gpio);

    gpio.Pin  = B1_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_GPIO_Port, &gpio);
}

/* ============================================
 * SETUP
 * ============================================ */

static void setup(void)
{
    hardware_init();

    loadPosition();

    servo_timer_init(&htim2, TIM2);
    servo_timer_init(&htim3, TIM3);
    servo_timer_init(&htim4, TIM4);

    /* Start from the last saved position (no sudden jump) */
    servo_attach(&baseServo, BASE_PORT, BASE_PIN,
                 GPIO_AF1_TIM2, (int)(basePos + 0.5f));
    servo_attach(&shoulderServo, SHOULDER_PORT, SHOULDER_PIN,
                 GPIO_AF2_TIM3, (int)(shoulderPos + 0.5f));
    servo_attach(&elbowServo, ELBOW_PORT, ELBOW_PIN,
                 GPIO_AF2_TIM3, (int)(elbowPos + 0.5f));
    servo_attach(&jawServo, JAW_PORT, JAW_PIN,
                 GPIO_AF2_TIM4, jawStop);

    /* Also mirror TIM3_CH1 onto D12 (PA6) and TIM3_CH2 onto D11 (PA7) so
     * joints wired to EITHER {D6, D5, D9, D10} OR {D12, D11, D10, D6} receive PWM! */
    {
        GPIO_InitTypeDef mirrorGpio = {0};
        mirrorGpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
        mirrorGpio.Mode      = GPIO_MODE_AF_PP;
        mirrorGpio.Pull      = GPIO_NOPULL;
        mirrorGpio.Speed     = GPIO_SPEED_FREQ_LOW;
        mirrorGpio.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOA, &mirrorGpio);
    }

    HAL_Delay(1000);

    serial_println("");
    serial_println("================================");
    serial_println(" STM32 ROBOTIC ARM READY");
    serial_println("================================");
    serial_println("A = BASE LEFT (170)  | D = BASE RIGHT (0) | C = BASE CENTER (70)");
    serial_println("W = ARM UP + CLOSE   | S = ARM DOWN + OPEN");
    serial_println("O = CLAW OPEN        | K = CLAW CLOSE");
    serial_println("X = HOME             | + / - = ELBOW 5 DEG | ! = E-STOP");

    /* Power is back: go to the return position */
    moveToReturnPosition();
}

/* ============================================
 * MAIN LOOP
 * ============================================ */

static void loop(void)
{
    serial_poll();
    processSerialChannel(&usbChan);
    processSerialChannel(&espChan);
    pollUserButton();

    updateSensors();
    updateBuzzer();
    updateDemo();
    updateArm();
    updateJaw();
    savePosition();
}

/* ============================================
 * PROGRAM START
 * ============================================ */

void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    setup();

    while (1) {
        loop();
    }
}

/* Same clock setup as your project (84 MHz) */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = 16;
    RCC_OscInitStruct.PLL.PLLN            = 336;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ            = 4;
#ifdef STM32F446xx
    RCC_OscInitStruct.PLL.PLLR            = 2;
#endif
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
