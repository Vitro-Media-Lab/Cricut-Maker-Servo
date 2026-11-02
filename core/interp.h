/*
 * The interpolator: runs at the control rate inside the timer interrupt and
 * walks the planner's blocks, producing a path position for X, Y and the
 * selected holder's Z every tick, so both axes move together on a straight
 * line rather than one step at a time as in CutcutGo.
 *
 * Each tick it picks a speed no higher than the block's nominal speed, no
 * more than one tick of acceleration above the last, and low enough to slow
 * to the next block's entry speed (or to a stop) in the distance left:
 *     v = min(v + a, v_nominal, sqrt(v_exit^2 + 2 a d_left))
 * and moves that far along the block. What overshoots the block's end is
 * carried into the next one, so corners are taken without stopping.
 *
 * Hold decelerates at the block's acceleration along the path, across block
 * boundaries if needed, and parks exactly where it stops.
 */
#ifndef VC_INTERP_H
#define VC_INTERP_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

typedef enum {
    IP_IDLE,       /* no block */
    IP_RUN,        /* moving along a block */
    IP_HELD,       /* hold requested and speed has reached zero */
    IP_WAIT_Z,     /* a Z-only block finished: waiting for Z to settle */
} ip_state_t;

void interp_init(void);
/*
 * One control tick. path_cq8 holds every motor's path position: the axes the
 * current block moves are updated in place. z_settled tells whether the Z
 * motor has settled (for IP_WAIT_Z). Returns the state after the tick.
 */
ip_state_t interp_tick(int32_t path_cq8[N_MOTORS], bool hold, bool z_settled);
/*
 * The current block is a Z-only move down and the tool has met the material:
 * end it now (the setpoint jumps to its end; the servo is already pushing
 * at its press limit) and go on to waiting for Z to settle. True if it did.
 */
bool interp_cut_zonly_down(int32_t path_cq8[N_MOTORS]);
/* Drop the current block (after a hold, for a reset). The planner is cleared separately. */
void interp_abandon(void);
bool interp_busy(void);          /* a block is loaded or Z is being waited for */
uint32_t interp_speed_ums(void); /* current path speed, um/s */
uint32_t interp_z_timeouts(void);

#endif
