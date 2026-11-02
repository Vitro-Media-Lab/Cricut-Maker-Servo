/*
 * The look-ahead planner: a ring of straight-line blocks with acceleration
 * and junction (corner) speeds, in integer units.
 *
 *   distances    micrometres (um)
 *   speeds       Q16 um per control tick ("vt"); squares in Q32
 *   acceleration Q16 um per tick per tick ("at")
 *   motor counts Q8 encoder counts ("cq8")
 *
 * Corner speeds use the junction deviation idea (the speed at which a
 * circular arc of deviation $11 through the corner would need the axis
 * acceleration). Entry speeds are found by the usual backward pass from a
 * stop at the newest block and forward pass from the executing block.
 *
 * Concurrency: the main loop owns `head` and everything about blocks not yet
 * executed; the control interrupt owns `tail`. The interrupt reads the next
 * block's entry speed as a 32-bit value, and every replan only ever raises
 * entry speeds, so reading a stale one is always safe.
 *
 * A block that moves Z alone (pen or blade up/down) is entered and left at
 * rest, and the interpolator waits for Z to settle before the next block.
 */
#ifndef VC_PLANNER_H
#define VC_PLANNER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#define BLK_ZONLY 1u

typedef struct {
    int32_t target_um[N_AXES];
    int32_t end_cq8[N_AXES];     /* path counts of the axis motors at the end */
    int32_t delta_cq8[N_AXES];   /* and how far they move in this block */
    int64_t ratio[N_AXES];       /* (delta_cq8 << 16) / len_um: counts per Q16 um, Q32 */
    int32_t unit_q30[N_AXES];    /* direction, Q30 */
    uint32_t len_um;
    uint32_t nominal_vt;
    uint32_t accel_at;
    volatile uint32_t entry_vt;  /* published for the interrupt */
    uint64_t entry_sq;           /* planner's own, Q32 */
    uint64_t max_entry_sq;
    uint8_t zmotor;              /* M_ZA or M_ZB */
    uint8_t flags;
} plan_block_t;

void plan_init(void);
/* Recompute derived limits from settings (any time; affects new blocks). */
void plan_apply_settings(void);

/* Main loop side. */
int plan_count(void);                 /* blocks queued, including the executing one */
int plan_free(void);                  /* PLANNER_USABLE - plan_count() */
bool plan_full(void);
/*
 * Queue a straight move to target_um with feed (um/s, 0 = rapid) on holder.
 * Returns 1 if queued, 0 if it was too short to move (nothing queued), -1 if full.
 */
int plan_line(const int32_t target_um[N_AXES], int32_t feed_ums, uint8_t holder);
/* Empty the ring. Only while the interrupt is not executing a block. */
void plan_clear(void);
/* Where the planner thinks it is, after the last queued block. */
void plan_sync(const int32_t pos_um[N_AXES], const int32_t path_cq8[N_MOTORS]);
void plan_position(int32_t pos_um[N_AXES]);

/* Interrupt side. */
plan_block_t *plan_current(void);     /* block at tail, or NULL */
plan_block_t *plan_next(void);        /* the one after it, or NULL */
void plan_discard_current(void);
/* The k-th queued block from the executing one (0), or NULL. For reports and tests. */
plan_block_t *plan_peek(int k);

/* Unit conversions shared with the machine layer. */
extern uint32_t g_rate_hz;                    /* control rate, fixed at init */
extern int32_t g_origin_cq8[N_MOTORS];        /* path counts at logical 0 */
int32_t um_to_cq8(int motor, int32_t um);     /* absolute, includes origin */
int32_t cq8_to_um(int motor, int32_t cq8);    /* absolute, includes origin */
int64_t um_rel_to_cq8(int motor, int64_t um); /* a distance, no origin */
uint32_t ums_to_vt(int64_t ums);              /* um/s to Q16 um/tick */
uint32_t ums2_to_at(int64_t ums2);            /* um/s^2 to Q16 um/tick^2 */
int32_t cpm_milli(int motor);                 /* counts per metre (settings $100-$103) */

#endif
