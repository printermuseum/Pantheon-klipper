// FOC control algorithm — Clarke/Park transforms, SVPWM, Tustin PI controllers.
//
// Called from TIM1 Update ISR (foc_hal_stm32g4.c) at CONFIG_FOC_PWM_FREQ Hz.
// All trig via CORDIC hardware through cordic_sincos() in foc.h.
// Reads shared state (foc_target_steps, motor params) set by foc_stepper.c.
// Calls foc_read_currents() and foc_set_duty() from foc_hal_stm32g4.c.
// Calls foc_sensor_read_angle() from sensor_spi.c or sensor_abz.c.
//
// Copyright (C) 2026  Pantheon Design
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stdint.h>
#include "autoconf.h"   // CONFIG_FOC_PWM_FREQ
#include "trsync.h"     // trsync_do_trigger
#include "foc.h"        // shared state, cordic_sincos, HAL/sensor prototypes

// ---------------------------------------------------------------------------
// Math helpers
// ---------------------------------------------------------------------------

#define FOC_PI     3.14159265358979f
#define FOC_2PI    6.28318530717959f
#define INV_2PI    0.15915494309189535f  // 1 / (2π)
#define INV_SQRT3  0.57735026918962f     // 1 / sqrt(3)
#define SQRT3_2    0.86602540378444f     // sqrt(3) / 2

static inline float foc_clamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// libm-free floor: (int32_t) truncates toward zero (VCVT.S32.F32); subtract 1
// if the cast overshot (i.e., truncated upward for negative non-integers).
static inline float foc_floorf(float x)
{
    int32_t i = (int32_t)x;
    float fi = (float)i;
    return fi - (float)(fi > x);
}

// libm-free round: bias by ±0.5 then truncate toward zero.
static inline float foc_roundf(float x)
{
    return (float)(int32_t)(x + (x >= 0.0f ? 0.5f : -0.5f));
}

// Wrap angle to [0, 2π).
static inline float normalize_angle(float a)
{
    return a - FOC_2PI * foc_floorf(a * INV_2PI);
}

// ---------------------------------------------------------------------------
// PI controller state (Tustin / trapezoidal integration, anti-windup clamp)
// ---------------------------------------------------------------------------
struct pi_state {
    float integrator;
    float prev_error;
    float limit;
};

static inline float pi_update(struct pi_state *p, float kp, float ki,
                               float error)
{
    // Tustin: integrator += ki × dt × 0.5 × (e[k] + e[k-1])
    static const float dt = 1.0f / (float)CONFIG_FOC_PWM_FREQ;
    p->integrator += ki * dt * 0.5f * (error + p->prev_error);
    p->integrator  = foc_clamp(p->integrator, -p->limit, p->limit);
    p->prev_error  = error;
    return foc_clamp(kp * error + p->integrator, -p->limit, p->limit);
}

static inline void pi_reset(struct pi_state *p, float limit)
{
    p->integrator = 0.0f;
    p->prev_error = 0.0f;
    p->limit      = limit;
}

// ---------------------------------------------------------------------------
// FOC controller state
// ---------------------------------------------------------------------------
struct foc_ctrl {
    struct pi_state pi_d;
    struct pi_state pi_q;
    float zero_el_angle;   // electrical zero offset calibrated at first run
    uint8_t calibrated;
    uint8_t home_err_count; // consecutive cycles with |error| > threshold
};

static struct foc_ctrl g_ctrl;

// ---------------------------------------------------------------------------
// Clarke transform (ia, ib) → (alpha, beta)
// Uses the simplified 2-of-3 measurement (ic = -(ia+ib)).
// ---------------------------------------------------------------------------
static inline void clarke(float ia, float ib, float *alpha, float *beta)
{
    *alpha = ia;
    *beta  = (ia + 2.0f * ib) * INV_SQRT3;
}

// ---------------------------------------------------------------------------
// Park transform (alpha, beta, theta) → (d, q)
// ---------------------------------------------------------------------------
static inline void park(float alpha, float beta, float theta,
                        float *d, float *q)
{
    float s, c;
    cordic_sincos(theta, &s, &c);
    *d =  c * alpha + s * beta;
    *q = -s * alpha + c * beta;
}

// ---------------------------------------------------------------------------
// Inverse Park + midpoint-clamped SVPWM
//   (d, q, theta, vbus) → normalized duties (ua, ub, uc) ∈ [0, 1]
//
// Midpoint clamp shifts the voltage space vector so vmin → 0, vmax → vbus,
// giving full DC-bus utilisation without overmodulation.
// ---------------------------------------------------------------------------
static void inv_park_svpwm(float d, float q, float theta, float vbus,
                            float *ua, float *ub, float *uc)
{
    float s, c;
    cordic_sincos(theta, &s, &c);

    // Inverse Park → (alpha, beta)
    float alpha = c * d - s * q;
    float beta  = s * d + c * q;

    // Clarke inverse → three-phase voltages (un-normalized, in volts)
    float va =  alpha;
    float vb = -0.5f * alpha + SQRT3_2 * beta;
    float vc = -0.5f * alpha - SQRT3_2 * beta;

    // Midpoint clamp: shift so center of (vmax, vmin) sits at vbus/2.
    float vmax = va > vb ? (va > vc ? va : vc) : (vb > vc ? vb : vc);
    float vmin = va < vb ? (va < vc ? va : vc) : (vb < vc ? vb : vc);
    float shift = 0.5f * vbus - 0.5f * (vmax + vmin);

    // Normalize to [0, 1].  Clamp to guard against floating-point edge cases.
    float inv_vbus = (vbus > 0.001f) ? (1.0f / vbus) : 0.0f;
    *ua = foc_clamp((va + shift) * inv_vbus, 0.0f, 1.0f);
    *ub = foc_clamp((vb + shift) * inv_vbus, 0.0f, 1.0f);
    *uc = foc_clamp((vc + shift) * inv_vbus, 0.0f, 1.0f);
}

// ---------------------------------------------------------------------------
// foc_control_step — called from TIM1 ISR
// ---------------------------------------------------------------------------
void
foc_control_step(void)
{
    // -----------------------------------------------------------------------
    // 1. Read mechanical angle and compute electrical angle
    // -----------------------------------------------------------------------
    float angle_mech = foc_sensor_read_angle();  // [0, 2π)

    // On first run, calibrate zero by assuming current mechanical position
    // is the electrical zero.  This gives open-loop reasonable starting point;
    // a full auto-calibration pass (initFOC equivalent) is out of scope here.
    if (!g_ctrl.calibrated) {
        g_ctrl.zero_el_angle = normalize_angle(angle_mech * (float)foc_pole_pairs);
        pi_reset(&g_ctrl.pi_d, foc_vbus);
        pi_reset(&g_ctrl.pi_q, foc_vbus);
        g_ctrl.calibrated = 1;
        g_ctrl.home_err_count = 0;
    }

    float theta_e = normalize_angle(
        angle_mech * (float)foc_pole_pairs - g_ctrl.zero_el_angle);

    // -----------------------------------------------------------------------
    // 2. Read phase currents and do Clarke + Park
    // -----------------------------------------------------------------------
    float ia, ib;
    foc_read_currents(&ia, &ib);

    float alpha, beta;
    clarke(ia, ib, &alpha, &beta);

    float id, iq;
    park(alpha, beta, theta_e, &id, &iq);

    // -----------------------------------------------------------------------
    // 3. Outer position P-loop → iq setpoint
    // -----------------------------------------------------------------------
    float target_pos = (float)foc_target_steps
                     * (FOC_2PI / (float)foc_steps_per_rev);

    float pos_error  = target_pos - angle_mech;
    // Wrap to ±π using libm-free round.
    pos_error -= FOC_2PI * foc_roundf(pos_error * INV_2PI);

    float iq_setpoint = foc_clamp(foc_kp_pos * pos_error,
                                  -foc_max_current, foc_max_current);

    // Sensorless homing: limit iq to homing_current when active.
    // Cast away the volatile qualifier: we snapshot the pointer once per ISR
    // cycle; the volatile read ensures we see the latest value written by the
    // command handler, and the local copy is safe to dereference within one ISR.
    struct trsync *home_ts = (struct trsync *)foc_home.trsync;
    if (home_ts) {
        float home_cur = foc_home.homing_current;
        iq_setpoint = foc_clamp(iq_setpoint, -home_cur, home_cur);
    }

    float id_setpoint = 0.0f;   // align flux on d-axis (id=0 for PMSM)

    // -----------------------------------------------------------------------
    // 4. Current PI loops (d-axis and q-axis)
    // -----------------------------------------------------------------------
    // Reconfigure PI limits and gains from shared params (updated by host).
    g_ctrl.pi_d.limit = foc_vbus;
    g_ctrl.pi_q.limit = foc_vbus;

    float ud = pi_update(&g_ctrl.pi_d, foc_kp_d, foc_ki_d, id_setpoint - id);
    float uq = pi_update(&g_ctrl.pi_q, foc_kp_q, foc_ki_q, iq_setpoint - iq);

    // -----------------------------------------------------------------------
    // 5. Inverse Park + SVPWM → duty cycles
    // -----------------------------------------------------------------------
    float ua, ub, uc;
    inv_park_svpwm(ud, uq, theta_e, foc_vbus, &ua, &ub, &uc);
    foc_set_duty(ua, ub, uc);

    // -----------------------------------------------------------------------
    // 6. Sensorless homing check
    // -----------------------------------------------------------------------
    if (home_ts) {
        float err = pos_error < 0.0f ? -pos_error : pos_error;
        if (err > foc_home.error_threshold) {
            if (++g_ctrl.home_err_count >= 3)
                trsync_do_trigger(home_ts, foc_home.trigger_reason);
        } else {
            g_ctrl.home_err_count = 0;
        }
    } else {
        g_ctrl.home_err_count = 0;
    }
}
