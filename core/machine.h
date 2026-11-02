/*
 * The machine: one state machine run every control tick (mach_tick, from the
 * timer interrupt) that owns every motor's setpoint, and a set of requests
 * the main loop makes of it. Nothing here waits: homing, hold, reset, loading
 * the mat and settling are all states advanced a tick at a time, so the main
 * loop keeps servicing USB through all of them.
 *
 * Per tick:
 *   1. read the encoders (counts, sign and channel per $250-$263)
 *   2. take requests (hold, resume, reset) and advance the state
 *   3. the active source moves the path positions: the interpolator (RUN),
 *      single-motor moves (lifts, homing, mat), nothing (IDLE)
 *   4. for each motor: backlash offset, PID with feed-forward, following
 *      error check, settle tracking, PWM out
 */
#ifndef VC_MACHINE_H
#define VC_MACHINE_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

typedef enum {
    MS_IDLE, MS_RUN, MS_HOLD, MS_HOME, MS_ALARM, MS_LOAD, MS_STOP, MS_OPENLOOP, MS_FROZEN, MS_OFF
} mstate_t;

/* Events the tick posts for the main loop to report. */
typedef enum {
    EV_NONE,
    EV_ALARM_FOLLOWING,    /* motor, error in um */
    EV_ALARM_HOMING,       /* motor whose stop was not found */
    EV_HOMED,
    EV_STOPPED,            /* a reset finished: tool lifted, idle */
    EV_LOADED,             /* value 1 loaded, 0 unloaded */
    EV_OPENLOOP,           /* motor, counts moved */
    EV_POWER_OFF,          /* lifted, ready to switch off */
    EV_FLUSH,              /* the planner may be cleared now (the interrupt let go of it) */
    EV_ALARM_ENCODER,      /* motor, invalid transitions in the last 100 ms */
} mev_code_t;

typedef struct {
    uint8_t code;
    int8_t motor;
    int32_t value;
} mev_t;

void mach_init(void);
/* Re-read settings into gains, signs and limits. Main loop, machine idle. */
void mach_apply_settings(void);
/* The control tick. */
void mach_tick(void);

/* Requests from the main loop. */
void mach_hold(void);
void mach_resume(void);
void mach_reset(bool then_power_off);
bool mach_home(void);                       /* false unless idle or alarm */
bool mach_mat(void);                        /* load or unload, by mat state; false unless idle */
bool mach_openloop(int motor, int32_t duty_pct_milli, uint32_t ms);
bool mach_unlock(void);
bool mach_freeze(void);                     /* for a flash write; true once frozen */
void mach_thaw(void);
void mach_flush_done(void);                 /* the main loop cleared the planner */
void mach_set_holder(uint8_t holder);       /* T0/T1, machine idle */

/* Queries. */
mstate_t mach_state(void);
const char *mach_state_name(void);
bool mach_idle(void);                       /* IDLE, nothing queued, every motor settled */
bool mach_motion_allowed(void);             /* motion lines may be queued */
bool mach_quiet(void);                      /* nothing queued or running: at most settling */
uint8_t mach_holder(void);
bool mach_homed(int motor);
bool mach_mat_loaded(void);
int mach_alarm_code(void);
bool mach_poll_event(mev_t *ev);
/* A request (home, mat, open loop, unlock, freeze) has been made and not yet taken by the tick. */
bool mach_request_pending(void);
/* Positions sync: true once after anything moved the axes outside the planner. */
bool mach_take_sync(int32_t path_cq8[N_MOTORS], int32_t pos_um[N_AXES]);
/* Where the tool is, from the encoders, minus backlash offsets, in um (X, Y, selected Z). */
void mach_position_um(int32_t out[N_AXES]);
/* Following error per motor in um, last PWM duty per motor. */
void mach_errors_um(int32_t out[N_MOTORS]);
void mach_outputs(int32_t out[N_MOTORS]);
uint32_t mach_speed_ums(void);
uint32_t mach_ticks(void);

/* For tests and the simulation: the raw path and actual positions. */
extern int32_t g_path_cq8[N_MOTORS];
extern int32_t g_act_cq8[N_MOTORS];

#endif
