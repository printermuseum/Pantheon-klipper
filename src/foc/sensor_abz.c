// ABZ quadrature encoder sensor — timer encoder mode 3.
//
// Timer counts all four edges of the A and B signals (×4 resolution).
// The 16-bit counter wraps at 0xFFFF; angle is computed by sign-extending
// the count and dividing by (4 × PPR).
//
// Z (index) channel: optional EXTI on rising edge.  Resets ABZ_TIM->CNT to 0
// at the index position to correct accumulated quadrature error.  This does
// NOT affect multi-turn axis position — foc_target_steps in foc_stepper.c
// carries that independently.  The ±π position-error wrap in foc_control.c
// absorbs the 0/2π discontinuity on every FOC cycle (same assumption as the
// rest of the position controller).
//
// Timer and pins selected via Kconfig (FOC_ABZ_TIMx_* and FOC_ABZ_Z_* choices).
//
// Config MCU command: config_foc_abz_sensor oid=%c ppr=%u
//
// Copyright (C) 2026  Pantheon Design
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stdint.h>
#include "autoconf.h"
#include "basecmd.h"
#include "board/gpio.h"
#include "command.h"
#include "sched.h"
#include "stm32/internal.h"
#include "foc.h"

#define FOC_2PI  6.28318530717959f

// ---------------------------------------------------------------------------
// A/B timer and pin selection
// ---------------------------------------------------------------------------
#if CONFIG_FOC_ABZ_TIM3_PA6_PA7
#  define ABZ_TIM    TIM3
#  define ABZ_PIN_A  GPIO('A', 6)
#  define ABZ_PIN_B  GPIO('A', 7)
#  define ABZ_AF     2u
#elif CONFIG_FOC_ABZ_TIM3_PC6_PC7
#  define ABZ_TIM    TIM3
#  define ABZ_PIN_A  GPIO('C', 6)
#  define ABZ_PIN_B  GPIO('C', 7)
#  define ABZ_AF     2u
#elif CONFIG_FOC_ABZ_TIM4_PB6_PB7
#  define ABZ_TIM    TIM4
#  define ABZ_PIN_A  GPIO('B', 6)
#  define ABZ_PIN_B  GPIO('B', 7)
#  define ABZ_AF     2u
#elif CONFIG_FOC_ABZ_TIM4_PD12_PD13
#  define ABZ_TIM    TIM4
#  define ABZ_PIN_A  GPIO('D', 12)
#  define ABZ_PIN_B  GPIO('D', 13)
#  define ABZ_AF     2u
#endif

// ---------------------------------------------------------------------------
// Z (index) pin selection — EXTI line = pin number within GPIO port.
// ABZ_Z_IRQ / ABZ_Z_HANDLER are the shared EXTI IRQ for that line group.
// ---------------------------------------------------------------------------
#if CONFIG_FOC_ABZ_Z_PA8
#  define ABZ_PIN_Z      GPIO('A', 8)
#  define ABZ_Z_EXTI     8
#  define ABZ_Z_IRQ      EXTI9_5_IRQn
#  define ABZ_Z_HANDLER  EXTI9_5_IRQHandler
#elif CONFIG_FOC_ABZ_Z_PB8
#  define ABZ_PIN_Z      GPIO('B', 8)
#  define ABZ_Z_EXTI     8
#  define ABZ_Z_IRQ      EXTI9_5_IRQn
#  define ABZ_Z_HANDLER  EXTI9_5_IRQHandler
#elif CONFIG_FOC_ABZ_Z_PC8
#  define ABZ_PIN_Z      GPIO('C', 8)
#  define ABZ_Z_EXTI     8
#  define ABZ_Z_IRQ      EXTI9_5_IRQn
#  define ABZ_Z_HANDLER  EXTI9_5_IRQHandler
#elif CONFIG_FOC_ABZ_Z_PD14
#  define ABZ_PIN_Z      GPIO('D', 14)
#  define ABZ_Z_EXTI     14
#  define ABZ_Z_IRQ      EXTI15_10_IRQn
#  define ABZ_Z_HANDLER  EXTI15_10_IRQHandler
#endif

// ---------------------------------------------------------------------------
// Pulses per revolution — set via config_foc_abz_sensor.
// ---------------------------------------------------------------------------
static uint32_t abz_ppr = 1000;

void sensor_abz_init(void)
{
    enable_pclock((uint32_t)ABZ_TIM);

    gpio_peripheral(ABZ_PIN_A, GPIO_FUNCTION(ABZ_AF), 0);
    gpio_peripheral(ABZ_PIN_B, GPIO_FUNCTION(ABZ_AF), 0);

    // CCMR1: CC1S=01 (TI1 → IC1), CC2S=01 (TI2 → IC2).
    ABZ_TIM->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0;
    ABZ_TIM->CCER  = 0;
    // SMCR: encoder mode 3 — count on both TI1 and TI2 edges.
    ABZ_TIM->SMCR  = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    ABZ_TIM->ARR   = 0xFFFF;
    ABZ_TIM->CNT   = 0;
    ABZ_TIM->CR1   = TIM_CR1_CEN;

#if !CONFIG_FOC_ABZ_Z_DISABLED
    // Configure Z as a digital input with pull-up.
    gpio_in_setup(ABZ_PIN_Z, 1);

    // Route the GPIO port to the EXTI line via SYSCFG.
    // port_code: PA=0, PB=1, PC=2, PD=3 ... derived from the GPIO() value.
    enable_pclock((uint32_t)SYSCFG);
    uint32_t exticr_idx   = ABZ_Z_EXTI / 4;
    uint32_t exticr_shift = (ABZ_Z_EXTI % 4) * 4;
    uint32_t port_code    = (uint32_t)(ABZ_PIN_Z) >> 4;
    SYSCFG->EXTICR[exticr_idx] = (SYSCFG->EXTICR[exticr_idx]
        & ~(0xFu << exticr_shift))
        | (port_code << exticr_shift);

    EXTI->RTSR1 |=  (1u << ABZ_Z_EXTI);  // rising edge
    EXTI->FTSR1 &= ~(1u << ABZ_Z_EXTI);  // no falling edge
    EXTI->PR1    =  (1u << ABZ_Z_EXTI);  // clear any stale pending
    EXTI->IMR1  |=  (1u << ABZ_Z_EXTI);  // unmask

    // Lower priority than FOC ISR (priority 1) and scheduler (priority 2).
    NVIC_SetPriority(ABZ_Z_IRQ, 3);
    NVIC_EnableIRQ(ABZ_Z_IRQ);
#endif // !CONFIG_FOC_ABZ_Z_DISABLED
}
DECL_INIT(sensor_abz_init);

#if !CONFIG_FOC_ABZ_Z_DISABLED
// Z index ISR: reset the quadrature counter to 0 at the index position.
// ABZ_TIM->CNT = 0 is a single 16-bit write — safe vs. the FOC ISR's 16-bit
// read of CNT, which at worst sees a one-cycle stale value.
void ABZ_Z_HANDLER(void)
{
    if (EXTI->PR1 & (1u << ABZ_Z_EXTI)) {
        EXTI->PR1    = (1u << ABZ_Z_EXTI);  // clear pending (write-1-to-clear)
        ABZ_TIM->CNT = 0;
    }
}
#endif // !CONFIG_FOC_ABZ_Z_DISABLED

// ---------------------------------------------------------------------------
// config_foc_abz_sensor oid=%c ppr=%u
// ---------------------------------------------------------------------------
void
command_config_foc_abz_sensor(uint32_t *args)
{
    (void)args[0]; // oid — reserved for future multi-axis support
    abz_ppr = args[1];
    if (!abz_ppr)
        abz_ppr = 1;
}
DECL_COMMAND(command_config_foc_abz_sensor,
             "config_foc_abz_sensor oid=%c ppr=%u");

// ---------------------------------------------------------------------------
// Return mechanical angle in radians [0, 2π).
// Encoder mode 3 counts ×4 edges per PPR pulse pair.
// ---------------------------------------------------------------------------
float
foc_sensor_read_angle(void)
{
    int32_t count = (int16_t)ABZ_TIM->CNT;  // sign-extend 16-bit count
    float angle = (float)count * (FOC_2PI / (float)(4u * abz_ppr));
    while (angle >= FOC_2PI) angle -= FOC_2PI;
    while (angle <  0.0f)    angle += FOC_2PI;
    return angle;
}
