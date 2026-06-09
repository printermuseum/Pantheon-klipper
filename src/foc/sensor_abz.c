// ABZ quadrature encoder sensor — TIM3 in encoder mode 3.
//
// TIM3 counts all four edges of the A and B signals (×4 resolution).
// The 16-bit counter wraps at 0xFFFF; angle is computed by sign-extending
// the count and dividing by (4 × PPR).
//
// Optional Z (index) pulse can reset the counter via an external interrupt
// on the Z pin for absolute position recovery.  Disabled by default.
//
// Config MCU command: config_foc_abz_sensor oid=%c ppr=%u
//   ppr = pulses per revolution (one pulse = one A-channel period).
//
// Copyright (C) 2026  Pantheon Design
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stdint.h>
#include "autoconf.h"
#include "basecmd.h"            // oid_alloc
#include "board/gpio.h"
#include "command.h"            // DECL_COMMAND
#include "sched.h"              // DECL_INIT
#include "stm32/internal.h"     // gpio_peripheral, GPIO, GPIO_FUNCTION, enable_pclock
#include "foc.h"

#define FOC_2PI  6.28318530717959f

// Pulses per revolution — set via config_foc_abz_sensor.
static uint32_t abz_ppr = 1000;

// Pin assignments for A, B, (Z optional) on TIM3 channels.
// TIM3_CH1 = PA6 (AF2), TIM3_CH2 = PA7 (AF2).
// Adjust if the board wires A/B to different TIM3 channels.
#define ABZ_PIN_A   GPIO('A', 6)
#define ABZ_PIN_B   GPIO('A', 7)
#define ABZ_TIM3_AF 2u

void sensor_abz_init(void)
{
    // Enable TIM3 APB1 clock and reset.
    enable_pclock((uint32_t)TIM3);

    // Configure A and B as TIM3 alternate function inputs.
    gpio_peripheral(ABZ_PIN_A, GPIO_FUNCTION(ABZ_TIM3_AF), 0);
    gpio_peripheral(ABZ_PIN_B, GPIO_FUNCTION(ABZ_TIM3_AF), 0);

    // CCMR1: CC1S=01 (TI1 → IC1), CC2S=01 (TI2 → IC2).
    TIM3->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0;

    // CCER: both channels active, non-inverted polarity.
    TIM3->CCER = 0;

    // SMCR: encoder mode 3 (SMS=011) — count on both TI1 and TI2 edges.
    TIM3->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;

    // ARR: wrap at 16-bit full range.
    TIM3->ARR = 0xFFFF;

    // Reset counter and start.
    TIM3->CNT = 0;
    TIM3->CR1 = TIM_CR1_CEN;
}
DECL_INIT(sensor_abz_init);

// config_foc_abz_sensor oid=%c ppr=%u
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

// Return mechanical angle in radians [0, 2π).
// Encoder mode 3 counts ×4 edges per PPR pulse pair.
float
foc_sensor_read_angle(void)
{
    int32_t count = (int16_t)TIM3->CNT;   // sign-extend 16-bit count
    float angle = (float)count
                * (FOC_2PI / (float)(4u * abz_ppr));
    // Normalize to [0, 2π)
    while (angle >= FOC_2PI) angle -= FOC_2PI;
    while (angle <  0.0f)    angle += FOC_2PI;
    return angle;
}
