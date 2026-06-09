// FOC servo stepper — replaces GPIO step toggle with angle accumulator.
//
// Implements the same move queue and timer scheduling as stepper.c, but
// instead of toggling a GPIO pin each step it increments/decrements
// foc_target_steps.  The FOC ISR in foc_control.c reads foc_target_steps
// to compute the target rotor angle.
//
// Copyright (C) 2026  Pantheon Design
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h"       // CONFIG_*
#include "basecmd.h"        // oid_alloc, move_alloc, move_free
#include "board/irq.h"      // irq_disable, irq_enable, irq_save, irq_restore
#include "board/misc.h"     // timer_is_before
#include "command.h"        // DECL_COMMAND, sendf
#include "sched.h"          // struct timer, sched_add_timer, sched_del_timer
#include "trsync.h"         // trsync_add_signal, trsync_do_trigger
#include "foc.h"            // foc_target_steps, foc_steps_per_rev, etc.

// ---------------------------------------------------------------------------
// Shared state read by the FOC ISR
// ---------------------------------------------------------------------------
volatile int32_t foc_target_steps = 0;

// Sensorless homing state — shared with foc_control.c (read from TIM1 ISR).
volatile struct foc_home_state foc_home;
uint32_t foc_steps_per_rev = 200;
uint32_t foc_pole_pairs = 7;

float foc_kp_d = 0.01f, foc_ki_d = 0.1f;
float foc_kp_q = 0.01f, foc_ki_q = 0.1f;
float foc_kp_pos = 1.0f;
float foc_vbus = 24.0f;
float foc_max_current = 5.0f;

// ---------------------------------------------------------------------------
// Move queue structures (identical to stepper.c)
// ---------------------------------------------------------------------------
struct foc_stepper_move {
    struct move_node node;
    uint32_t interval;
    int16_t  add;
    uint16_t count;
    uint8_t  flags;
};

enum { MF_DIR = 1 << 0 };

struct foc_stepper {
    struct timer time;
    uint32_t interval;
    int16_t  add;
    uint32_t count;
    uint32_t next_step_time, step_pulse_ticks;
    uint32_t position;
    struct move_queue_head mq;
    struct trsync_signal stop_signal;
    uint8_t  flags;
};

enum { POSITION_BIAS = 0x40000000 };

enum {
    SF_LAST_DIR     = 1 << 0,
    SF_NEXT_DIR     = 1 << 1,
    SF_NEED_RESET   = 1 << 3,
    SF_SINGLE_SCHED = 1 << 4,
};

// ---------------------------------------------------------------------------
// Move queue helpers (mirrors stepper.c)
// ---------------------------------------------------------------------------
static uint_fast8_t
foc_stepper_load_next(struct foc_stepper *s)
{
    if (move_queue_empty(&s->mq)) {
        s->count = 0;
        return SF_DONE;
    }

    struct move_node *mn = move_queue_pop(&s->mq);
    struct foc_stepper_move *m = container_of(mn, struct foc_stepper_move, node);
    uint32_t  move_interval   = m->interval;
    uint16_t  move_count      = m->count;
    int16_t   move_add        = m->add;
    uint8_t   need_dir_change = m->flags & MF_DIR;
    move_free(m);

    s->position = (need_dir_change ? -s->position : s->position) + move_count;
    s->add      = move_add;
    s->interval = move_interval + move_add;

    // Use fully-scheduled path (no AVR/edge optimisation for FOC)
    uint_fast8_t was_active = !!s->count;
    uint32_t min_next_time = s->time.waketime;
    s->next_step_time += move_interval;
    s->time.waketime   = s->next_step_time;
    s->count = (s->flags & SF_SINGLE_SCHED) ? move_count
                                              : (uint32_t)move_count * 2;

    if (was_active && timer_is_before(s->next_step_time, min_next_time)) {
        int32_t diff = s->next_step_time - min_next_time;
        if (diff < (int32_t)-timer_from_us(1000))
            shutdown("FOC stepper too far in past");
        s->time.waketime = min_next_time;
    }
    if (was_active && need_dir_change)
        s->time.waketime = min_next_time;

    return SF_RESCHEDULE;
}

// ---------------------------------------------------------------------------
// Timer callback — replaces GPIO toggle with atomic angle accumulation
// ---------------------------------------------------------------------------
static uint_fast8_t
foc_stepper_event(struct timer *t)
{
    struct foc_stepper *s = container_of(t, struct foc_stepper, time);

    // Determine step direction and update angle accumulator
    int32_t delta = (s->flags & SF_LAST_DIR) ? 1 : -1;
    foc_target_steps += delta;
    // DMB: drain store buffer so the higher-priority TIM1 FOC ISR sees the write
    __asm volatile("dmb" ::: "memory");

    uint32_t min_next_time = timer_read_time() + s->step_pulse_ticks;
    uint32_t count = s->count - 1;
    if (likely(count & 1 && !(s->flags & SF_SINGLE_SCHED)))
        goto reschedule_min;
    if (likely(count)) {
        s->next_step_time += s->interval;
        s->interval += s->add;
        if (unlikely(timer_is_before(s->next_step_time, min_next_time)))
            goto reschedule_min;
        s->count = count;
        s->time.waketime = s->next_step_time;
        return SF_RESCHEDULE;
    }
    s->time.waketime = min_next_time;
    return foc_stepper_load_next(s);
reschedule_min:
    s->count = count;
    s->time.waketime = min_next_time;
    return SF_RESCHEDULE;
}

// ---------------------------------------------------------------------------
// OID lookup
// ---------------------------------------------------------------------------
void command_config_foc_stepper(uint32_t *args);  // forward decl for lookup

static struct foc_stepper *
foc_stepper_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_foc_stepper);
}

// ---------------------------------------------------------------------------
// config_foc_stepper oid=%c steps_per_rev=%u pole_pairs=%c
// ---------------------------------------------------------------------------
void
command_config_foc_stepper(uint32_t *args)
{
    struct foc_stepper *s = oid_alloc(args[0], command_config_foc_stepper,
                                      sizeof(*s));
    s->position = -POSITION_BIAS;
    // step_pulse_ticks: use a default of 2 µs (not performance-critical here)
    s->step_pulse_ticks = timer_from_us(2);
    s->time.func = foc_stepper_event;
    move_queue_setup(&s->mq, sizeof(struct foc_stepper_move));

    foc_steps_per_rev = args[1];
    foc_pole_pairs    = args[2];
}
DECL_COMMAND(command_config_foc_stepper,
             "config_foc_stepper oid=%c steps_per_rev=%u pole_pairs=%c");

// ---------------------------------------------------------------------------
// set_foc_motor_params — all float args passed as IEEE 754 uint32_t bits
// ---------------------------------------------------------------------------
static void load_float_arg(float *dst, uint32_t arg)
{
    __builtin_memcpy(dst, &arg, sizeof(*dst));
}

void
command_set_foc_motor_params(uint32_t *args)
{
    // args[0] = oid (validated but not needed after lookup in shutdown)
    load_float_arg(&foc_kp_d,        args[1]);
    load_float_arg(&foc_ki_d,        args[2]);
    load_float_arg(&foc_kp_q,        args[3]);
    load_float_arg(&foc_ki_q,        args[4]);
    load_float_arg(&foc_kp_pos,      args[5]);
    load_float_arg(&foc_vbus,        args[6]);
    load_float_arg(&foc_max_current, args[7]);
}
DECL_COMMAND(command_set_foc_motor_params,
             "set_foc_motor_params oid=%c"
             " kp_d=%u ki_d=%u kp_q=%u ki_q=%u kp_pos=%u vbus=%u max_current=%u");

// ---------------------------------------------------------------------------
// queue_foc_step oid=%c interval=%u count=%hu add=%hi
// ---------------------------------------------------------------------------
void
command_queue_foc_step(uint32_t *args)
{
    struct foc_stepper *s = foc_stepper_oid_lookup(args[0]);
    struct foc_stepper_move *m = move_alloc();
    m->interval = args[1];
    m->count    = args[2];
    if (!m->count)
        shutdown("Invalid count parameter");
    m->add   = args[3];
    m->flags = 0;

    irq_disable();
    uint8_t flags = s->flags;
    if (!!(flags & SF_LAST_DIR) != !!(flags & SF_NEXT_DIR)) {
        flags ^= SF_LAST_DIR;
        m->flags |= MF_DIR;
    }
    if (s->count) {
        s->flags = flags;
        move_queue_push(&m->node, &s->mq);
    } else if (flags & SF_NEED_RESET) {
        move_free(m);
    } else {
        s->flags = flags;
        move_queue_push(&m->node, &s->mq);
        foc_stepper_load_next(s);
        sched_add_timer(&s->time);
    }
    irq_enable();
}
DECL_COMMAND(command_queue_foc_step,
             "queue_foc_step oid=%c interval=%u count=%hu add=%hi");

// ---------------------------------------------------------------------------
// set_next_foc_step_dir oid=%c dir=%c
// ---------------------------------------------------------------------------
void
command_set_next_foc_step_dir(uint32_t *args)
{
    struct foc_stepper *s = foc_stepper_oid_lookup(args[0]);
    uint8_t nextdir = args[1] ? SF_NEXT_DIR : 0;
    irq_disable();
    s->flags = (s->flags & ~SF_NEXT_DIR) | nextdir;
    irq_enable();
}
DECL_COMMAND(command_set_next_foc_step_dir,
             "set_next_foc_step_dir oid=%c dir=%c");

// ---------------------------------------------------------------------------
// reset_foc_step_clock oid=%c clock=%u
// ---------------------------------------------------------------------------
void
command_reset_foc_step_clock(uint32_t *args)
{
    struct foc_stepper *s = foc_stepper_oid_lookup(args[0]);
    uint32_t waketime = args[1];
    irq_disable();
    if (s->count)
        shutdown("Can't reset clock while FOC stepper active");
    s->next_step_time = s->time.waketime = waketime;
    s->flags &= ~SF_NEED_RESET;
    irq_enable();
}
DECL_COMMAND(command_reset_foc_step_clock,
             "reset_foc_step_clock oid=%c clock=%u");

// ---------------------------------------------------------------------------
// foc_stepper_get_position oid=%c
// ---------------------------------------------------------------------------
static uint32_t
foc_stepper_get_position(struct foc_stepper *s)
{
    uint32_t position = s->position;
    if (s->flags & SF_SINGLE_SCHED)
        position -= s->count;
    else
        position -= s->count / 2;
    if (position & 0x80000000)
        return -position;
    return position;
}

void
command_foc_stepper_get_position(uint32_t *args)
{
    uint8_t oid = args[0];
    struct foc_stepper *s = foc_stepper_oid_lookup(oid);
    irq_disable();
    uint32_t position = foc_stepper_get_position(s);
    irq_enable();
    sendf("foc_stepper_position oid=%c pos=%i", oid,
          position - POSITION_BIAS);
}
DECL_COMMAND(command_foc_stepper_get_position,
             "foc_stepper_get_position oid=%c");

// ---------------------------------------------------------------------------
// Homing support — stop the step queue on trsync trigger
// ---------------------------------------------------------------------------
static void
foc_stepper_stop(struct trsync_signal *tss, uint8_t reason)
{
    struct foc_stepper *s = container_of(tss, struct foc_stepper, stop_signal);
    sched_del_timer(&s->time);
    s->next_step_time = s->time.waketime = 0;
    s->position = -foc_stepper_get_position(s);
    s->count = 0;
    s->flags = (s->flags & SF_SINGLE_SCHED) | SF_NEED_RESET;
    // Clear homing state visible to the FOC ISR.
    foc_home.trsync = NULL;
    while (!move_queue_empty(&s->mq)) {
        struct move_node *mn = move_queue_pop(&s->mq);
        struct foc_stepper_move *m = container_of(mn, struct foc_stepper_move,
                                                  node);
        move_free(m);
    }
}

void
command_foc_stepper_stop_on_trigger(uint32_t *args)
{
    struct foc_stepper *s = foc_stepper_oid_lookup(args[0]);
    struct trsync *ts = trsync_oid_lookup(args[1]);
    trsync_add_signal(ts, &s->stop_signal, foc_stepper_stop);
}
DECL_COMMAND(command_foc_stepper_stop_on_trigger,
             "foc_stepper_stop_on_trigger oid=%c trsync_oid=%c");

// ---------------------------------------------------------------------------
// Sensorless homing — arm position-error detection in the FOC ISR.
//
// config_foc_sensorless_home arms the FOC control loop to call
// trsync_do_trigger() when |mechanical_angle - target_angle| exceeds
// home_error_threshold for 3 consecutive ISR cycles.  foc_control.c reads
// home_trsync != NULL to know homing is active and reads the threshold and
// homing current fields.
//
// The threshold and homing_current args are IEEE 754 float bits.
// ---------------------------------------------------------------------------
void
command_config_foc_sensorless_home(uint32_t *args)
{
    // Validate OID exists; shutdown if not (oid_lookup handles this).
    (void)foc_stepper_oid_lookup(args[0]);
    struct trsync *ts = trsync_oid_lookup(args[1]);

    float thresh, cur;
    load_float_arg(&thresh, args[3]);
    load_float_arg(&cur,    args[4]);

    irq_disable();
    foc_home.trigger_reason  = (uint8_t)args[2];
    foc_home.error_threshold = thresh;
    foc_home.homing_current  = cur;
    // Publish trsync last so the FOC ISR sees a fully initialised snapshot.
    __asm volatile("dmb" ::: "memory");
    foc_home.trsync = ts;
    irq_enable();
}
DECL_COMMAND(command_config_foc_sensorless_home,
             "config_foc_sensorless_home oid=%c trsync_oid=%c"
             " trigger_reason=%c error_threshold=%u homing_current=%u");

// ---------------------------------------------------------------------------
// Shutdown
// ---------------------------------------------------------------------------
void
foc_stepper_shutdown(void)
{
    uint8_t i;
    struct foc_stepper *s;
    foreach_oid(i, s, command_config_foc_stepper) {
        move_queue_clear(&s->mq);
        foc_stepper_stop(&s->stop_signal, 0);
    }
}
DECL_SHUTDOWN(foc_stepper_shutdown);
