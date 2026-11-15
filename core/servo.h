/*
 * Per-motor position loop on encoder counts, all integer:
 *
 *   e  = setpoint - actual                         (Q8 counts)
 *   u  = Kp e + I + Kd de/dt                       feedback
 *      + Kff v + Kaff a + Kfc sgn(v)               feed-forward from the setpoint
 *   I += Ki e dt, clamped to +-Imax, frozen while the output is saturated
 *        in the direction the error pushes (anti-windup)
 *
 * At rest (setpoint not moving) an error within the deadband outputs zero,
 * which brakes the motor, and clears the integrator, so a DC motor with
 * friction does not hunt around its target; it re-engages at twice the
 * deadband. A holder may keep some of its push there instead ($315): see
 * servo_update(). Output is limited to +-Umax, and further to -press in the press
 * direction (a holder pushing a pen or blade into the material).
 *
 * Gains are kept in internal Q16 units; servo_gains_from_settings() converts
 * from the $150-$233 settings (percent of full PWM per count, and so on).
 */
#ifndef VC_SERVO_H
#define VC_SERVO_H

#include <stdint.h>
#include <stdbool.h>

/* How long a motor at rest may push without reaching its deadband before it lets go. */
#define SERVO_GIVE_UP_MS 300u

typedef struct {
    int32_t kp, ki, kd, kff, kaff;   /* Q16 duty per Q8 unit */
    int32_t kfc;                     /* duty */
    int32_t imax, umax;              /* duty */
    int32_t press_max;               /* duty allowed in the press direction (0: Umax) */
    int8_t press_dir;                /* -1, +1 or 0 when the motor never presses */
    int32_t deadband_q8;
    uint32_t give_up_ticks;          /* at rest outside the deadband this long: let go */
    uint8_t rest;                    /* a holder inside its deadband ($315): SERVO_REST_* */
    uint8_t bleed_shift;             /* the held push bleeds by 1/2^shift a tick (about 32 ms) */
    uint32_t arm_ticks;              /* still this long in the band before the push is watched */
} servo_gains_t;

/* What a holder does inside its deadband at rest ($315). */
enum {
    SERVO_REST_LET_GO = 0,           /* stop pushing, as X and Y do (0.1.1) */
    SERVO_REST_HOLD = 1,             /* keep the push that got it there (0.1.2) */
    SERVO_REST_CREEP = 2,            /* keep it, but bleed it while it pushes the holder along (0.1.3) */
    SERVO_REST_LEAST = 3,            /* bleed it to the least that stops the load moving it */
};

typedef struct {
    servo_gains_t g;
    int64_t iacc;       /* integrator, Q16 duty */
    int32_t e_prev;
    int32_t d_filt;     /* filtered error derivative, Q8 counts/tick, x16 */
    int32_t v_prev;     /* last setpoint velocity, for the acceleration term */
    bool in_db;
    bool let_go;        /* at rest, couldn't reach the deadband: not pushing */
    uint32_t rest_ticks;/* ticks at rest outside the deadband */
    int32_t e_let;      /* error when it let go */
    bool primed;        /* e_prev and v_prev valid */
    /* A holder at rest in its deadband ($315): */
    bool armed;         /* come to rest there: its push is being watched */
    bool bleeding;      /* $315=3: its push still being reduced */
    uint32_t db_still;  /* until armed: ticks without a count; then ($315=2) bleeding ticks left */
    int32_t act_db;     /* where it came to rest (Q8) */
    int64_t i_still;    /* the push it had the last time it was still there */
    int64_t i_entry;    /* the push it came to rest with */
    int32_t u;          /* last output */
    int32_t e;          /* last error */
} servo_t;

void servo_reset(servo_t *s);
/* At rest and not pushing: inside the deadband, or let go after failing to reach it. */
static inline bool servo_resting(const servo_t *s) { return s->in_db || s->let_go; }
/*
 * One tick. sp and act in Q8 counts, vel = setpoint change this tick (Q8).
 * cap > 0 limits |u| further (homing). Returns duty, +-DUTY_FULL.
 */
int32_t servo_update(servo_t *s, int32_t sp, int32_t vel, int32_t act, int32_t cap);

/* From settings for motor m (0..3) at the given control rate. */
void servo_gains_from_settings(servo_gains_t *g, int m, uint32_t rate_hz);

/* Percent (milli-units, 100000 = 100 %) to duty. */
int32_t pct_to_duty(int32_t pct_milli);

#endif
