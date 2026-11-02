/*
 * Backlash compensation, per motor ($140-$143, default 0).
 *
 * The encoders are on the motor shafts, so play in the gears and belt is
 * invisible to the servo: when an axis reverses, the motor turns through the
 * gap before the carriage or mat moves. This adds half the gap to the motor
 * setpoint in the direction of travel (minus half when going back), switching
 * at the take-up speed $144 when the direction changes. Reported positions
 * subtract the same offset, so they are where the tool is, not the motor.
 */
#ifndef VC_BACKLASH_H
#define VC_BACKLASH_H

#include <stdint.h>

typedef struct {
    int32_t half_q8;    /* half the play, Q8 counts */
    int32_t step_q8;    /* most the offset moves per tick */
    int32_t off_q8;     /* current offset */
    int8_t dir;         /* last direction of travel, 0 if none yet */
} backlash_t;

void backlash_config(backlash_t *b, int32_t play_q8, int32_t step_q8);
/* Feed the setpoint velocity of this tick; returns the offset to add. */
int32_t backlash_update(backlash_t *b, int32_t vel_q8);
/* Assume the last travel was in direction dir (after homing, say). */
void backlash_set_dir(backlash_t *b, int8_t dir);

#endif
