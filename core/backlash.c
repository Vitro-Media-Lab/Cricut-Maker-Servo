#include "backlash.h"

void backlash_config(backlash_t *b, int32_t play_q8, int32_t step_q8)
{
    b->half_q8 = play_q8 / 2;
    b->step_q8 = step_q8 > 0 ? step_q8 : 1;
    if (b->half_q8 == 0) { b->off_q8 = 0; }
}

void backlash_set_dir(backlash_t *b, int8_t dir)
{
    b->dir = dir;
    b->off_q8 = dir * b->half_q8;
}

int32_t backlash_update(backlash_t *b, int32_t vel_q8)
{
    if (vel_q8 > 0) b->dir = 1;
    else if (vel_q8 < 0) b->dir = -1;
    int32_t target = b->dir * b->half_q8;
    int32_t d = target - b->off_q8;
    if (d > b->step_q8) d = b->step_q8;
    if (d < -b->step_q8) d = -b->step_q8;
    b->off_q8 += d;
    return b->off_q8;
}
