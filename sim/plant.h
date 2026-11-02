/*
 * A host model of the Cricut Maker's five motor channels, for running the
 * core against something that behaves like the machine (doubles are fine
 * here: this never runs on the PIC32).
 *
 * Each channel is a brushed DC motor on a slow-decay H-bridge, seen at the
 * axis in millimetres:
 *
 *   m dv/dt = u - v/v0 - viscous v/v0 - coulomb sgn(v)      (forces in stall-force units)
 *
 * u is the PWM duty (-1..1) while driven or braked; a coasting motor has no
 * back-EMF term. m = tau / v0, so tau is the no-load time constant. The load
 * (carriage, mat, holder) follows the motor through a dead band of
 * `backlash` mm, can meet hard stops (the carriage's end, a holder's top, the
 * paper under a pen), and for the mat can lose a fraction of the roller's
 * travel (slip). The encoder is on the motor side, as on the real machine:
 * it never sees the backlash or the slip.
 *
 * Encoder edges go to the core's decoder like the change-notification
 * interrupt would deliver them, every edge in order; with `sample_only` the
 * decoder sees only one state per substep, as a late interrupt would.
 */
#ifndef VC_PLANT_H
#define VC_PLANT_H

#include <stdint.h>
#include <stdbool.h>

#define PLANT_CH 5

typedef struct {
    double cpm;          /* encoder counts per mm of axis travel */
    double v0;           /* no-load speed at full duty, mm/s */
    double tau;          /* no-load mechanical time constant, s */
    double coulomb;      /* dry friction, fraction of stall force */
    double viscous;      /* extra viscous friction at v0, fraction of stall force */
    double backlash;     /* play between motor and load, mm */
    double stop_lo, stop_hi;   /* hard stops for the load, mm */
    double slip;         /* fraction of roller travel the load loses (the mat) */
    int fwd_sign;        /* +1 if electrical forward moves the axis +, else -1 */
    int enc_sign;        /* +1 if + travel counts up (A leads B), else -1 */
    int channel;         /* decoder channel the encoder is wired to */
    /* A spring on the load (a pen holder's spring, once the pen meets the paper): past
       spring_from in the direction spring_dir, a force of spring_k (fraction of stall force
       per mm) pushes the load back. spring_k 0: none. */
    double spring_from, spring_k;
    int spring_dir;
} plant_cfg_t;

typedef struct {
    plant_cfg_t c;
    double xm, vm;       /* motor side */
    double xr;           /* roller / pulley side, after the backlash */
    double xl;           /* load */
    int32_t count, emitted;
    bool at_stop;
} plant_axis_t;

typedef struct {
    plant_axis_t ax[PLANT_CH];
    double dt;           /* substep, s */
    bool sample_only;    /* deliver one encoder state per substep (late interrupt) */
} plant_t;

/* The parameters assumed for the Cricut Maker 1 (guesses: see README). */
void plant_default(plant_t *p);
/* Set every channel's decoder from its present state (call before vc_init). */
void plant_attach(plant_t *p);
/* Advance one substep with these electrical duties (DUTY_FULL scale). */
void plant_step(plant_t *p, const int32_t duty[PLANT_CH], const bool enabled[PLANT_CH]);

#endif
