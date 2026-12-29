/**
 * @file    stm32f4xx_hal_msp.c
 * @brief   Minimal HAL MSP initialization.
 *          All timer PWM pins, UART pins, IR sensor pins, and buzzer pins are
 *          configured directly inside Core/Src/main.c (hardware_init / servo_attach).
 *
 * Pin summary (NUCLEO-F401RE / NUCLEO-F446RE):
 *   - Base     : D6  = PB10 (TIM2_CH3, AF1)
 *   - Shoulder : D5  = PB4  (TIM3_CH1, AF2)
 *   - Elbow    : D9  = PC7  (TIM3_CH2, AF2)
 *   - Jaw/Claw : D10 = PB6  (TIM4_CH1, AF2)
 *   - IR Left  : A0  = PA0  (GPIO Input, Pull-Up)
 *   - IR Right : A1  = PA1  (GPIO Input, Pull-Up)
 *   - Buzzer   : D7  = PA8  (GPIO Output)
 *   - USB UART : PA2 TX / PA3 RX   (USART2, 115200 8N1)
 *   - ESP UART : D8 PA9 TX / D2 PA10 RX (USART1, 115200 8N1)
 */

#include "main.h"

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
}
