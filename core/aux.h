/*
 * Single-motor moves outside the planner: lifting a tool on hold or reset,
 * homing approaches and pull-offs, loading the mat. A trapezoid in Q16
 * encoder counts, started from rest, that can be asked to stop early (it
 * then decelerates at its own acceleration).
 */
#ifndef VC_AUX_H
#define VC_AUX_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    bool active;
    bool stopping;
    int64_t pos;      /* Q16 counts */
    int64_t target;   /* Q16 counts */
    int32_t v;        /* Q16 counts per tick, signed */
    int32_t vmax;     /* Q16 counts per tick */
    int32_t a;        /* Q16 counts per tick per tick */
} aux_t;

/* Start a move from from_cq8 to to_cq8 at speed (counts/s) and accel (counts/s^2). */
void aux_start(aux_t *x, int32_t from_cq8, int32_t to_cq8, int32_t speed_cps, int32_t accel_cps2);
/* Advance one tick. Returns true while still moving. */
bool aux_step(aux_t *x);
void aux_stop(aux_t *x);              /* decelerate to rest, then finish */
void aux_halt(aux_t *x);              /* finish now, where it is */
static inline int32_t aux_cq8(const aux_t *x) { return (int32_t)(x->pos >> 8); }

#endif
