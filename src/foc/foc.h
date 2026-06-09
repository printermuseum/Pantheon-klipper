// Klipper FOC servo stepper — shared declarations
//
// Copyright (C) 2026  Pantheon Design
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#ifndef __FOC_H
#define __FOC_H

#include <stdint.h>
#include "autoconf.h"

// Forward declaration so foc_home_state can hold a trsync pointer without
// pulling in all of trsync.h.
struct trsync;

// ---------------------------------------------------------------------------
// Shared state written by Klipper scheduler ISR (TIM2, priority 2),
// read by FOC ISR (TIM1, priority 1 — higher).
// int32_t is naturally aligned on Cortex-M4 → atomic read/write.
// Writes must be followed by __dmb() to drain the store buffer before TIM1
// can observe the value.
// ---------------------------------------------------------------------------
extern volatile int32_t foc_target_steps;
extern uint32_t foc_steps_per_rev;
extern uint32_t foc_pole_pairs;

// Motor parameters updated via set_foc_motor_params command at connect time
extern float foc_kp_d, foc_ki_d;
extern float foc_kp_q, foc_ki_q;
extern float foc_kp_pos;
extern float foc_vbus;
extern float foc_max_current;

// ---------------------------------------------------------------------------
// Sensorless homing state — written by foc_stepper.c under IRQ disable,
// read by foc_control.c from the TIM1 ISR.  Struct is fully visible to both.
// ---------------------------------------------------------------------------
struct foc_home_state {
    struct trsync *trsync;       // NULL when homing inactive
    uint8_t  trigger_reason;
    float    error_threshold;    // radians mechanical
    float    homing_current;     // amps
};
extern volatile struct foc_home_state foc_home;

// ---------------------------------------------------------------------------
// HAL interface (implemented in foc_hal_stm32g4.c)
// ---------------------------------------------------------------------------

// Set normalized duty cycles [0,1] for each phase
void foc_set_duty(float ua, float ub, float uc);

// Read phase currents in amperes (phase W reconstructed as -(ia+ib))
void foc_read_currents(float *ia, float *ib);

// ---------------------------------------------------------------------------
// Sensor interface (implemented in sensor_spi.c or sensor_abz.c)
// ---------------------------------------------------------------------------
// Return mechanical rotor angle in radians [0, 2π)
float foc_sensor_read_angle(void);

// ---------------------------------------------------------------------------
// FOC control entry point (implemented in foc_control.c)
// Called from TIM1 update ISR at PWM frequency
// ---------------------------------------------------------------------------
void foc_control_step(void);

// ---------------------------------------------------------------------------
// CORDIC-accelerated sin/cos
//
// On STM32G4 uses the CORDIC hardware coprocessor (6 iterations ≈ 35 ns).
// Falls back to soft sinf/cosf on other targets so foc_control.c stays
// platform-agnostic.
//
// The CORDIC is configured at startup (foc_hal_init) for:
//   FUNC=COSINE (0), PRECISION=6 cycles, NRES=1 (2 results: cos then sin),
//   NARGS=1, 32-bit I/O, SCALE=0.
// Input range: any radians — normalized to [−1, 1] (representing [−π, π])
// internally before writing to WDATA.
// ---------------------------------------------------------------------------
#if CONFIG_MACH_STM32G4

#include "stm32/internal.h"   // pulls in stm32g4xx.h → stm32g431xx.h

static inline void cordic_sincos(float theta, float *s, float *c)
{
    // Normalize theta to [−1, 1] representing [−π, π].
    // Fast path: use integer division to fold any multiple of 2π down.
    float n = theta * (1.0f / 3.14159265358979f);
    // Clamp by subtracting/adding 2 per out-of-range whole-integer step.
    // In normal FOC operation theta stays near 0 so this rarely loops.
    while (n >  1.0f) n -= 2.0f;
    while (n < -1.0f) n += 2.0f;

    // Convert to Q1.31 and write to CORDIC argument register.
    // The computation starts immediately on write.
    CORDIC->WDATA = (uint32_t)(int32_t)(n * (float)0x80000000UL);

    // Poll RRDY (bit 31 of CSR).  At PRECISION=6, computation takes 7 cycles
    // at 170 MHz ≈ 41 ns, so this loop exits in ≤1 iteration in practice.
    while (!(CORDIC->CSR & CORDIC_CSR_RRDY))
        ;

    // First RDATA read returns cosine, second returns sine (NRES=1, 2 results).
    *c = (float)(int32_t)CORDIC->RDATA * (1.0f / (float)0x80000000UL);
    *s = (float)(int32_t)CORDIC->RDATA * (1.0f / (float)0x80000000UL);
}

#else  // non-STM32G4 fallback

#include <math.h>
static inline void cordic_sincos(float theta, float *s, float *c)
{
    *s = sinf(theta);
    *c = cosf(theta);
}

#endif // CONFIG_MACH_STM32G4

#endif // __FOC_H
