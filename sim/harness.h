/*
 * Runs the core against the plant in simulated time, the way the PIC32 runs
 * it: plant substeps between control ticks, vc_tick() at the control rate,
 * the main loop (vc_poll) after every tick, and a host on the other end of
 * the byte stream that can send lines, realtime bytes, and wait for answers.
 */
#ifndef VC_HARNESS_H
#define VC_HARNESS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "plant.h"

typedef struct {
    plant_t plant;
    uint64_t us;                 /* simulated time */
    char *out;                   /* everything the firmware sent, NUL terminated */
    size_t out_len, out_cap, out_mark;
    /* per-tick hook for recording traces */
    void (*on_tick)(void *ctx);
    void *ctx;
    uint32_t polls_per_tick;     /* main-loop iterations per control tick */
    uint32_t tx_refuse, tx_writes;  /* refuse every tx_refuse-th USB write (0: never) */
} sim_t;

extern sim_t g_h;

/* Fresh machine: plant at defaults (or *p), blank flash, defaults, motors on. */
void sim_setup(const plant_t *p);
void sim_free(void);
void sim_run_ms(double ms);
void sim_send(const char *s);                     /* raw bytes */
/* Send a line, wait for its ok or error. 0 = ok, >0 = error code, -1 = timeout, -2 = alarm. */
int sim_cmd(const char *line, double timeout_ms);
/* Run until the output since the mark contains needle. */
bool sim_wait_for(const char *needle, double timeout_ms);
/* Run until the machine reports Idle (white box: mach_idle()). */
bool sim_wait_idle(double timeout_ms);
/* Output since the last mark, and set a new mark. */
const char *sim_since_mark(void);
void sim_mark(void);
/* Ask for a status report and return its line. */
const char *sim_status(void);
/* Load (tool) position of motor channel m in mm, in the firmware's axis
   coordinates after homing is not known here: plant coordinates. */
double sim_load(int m);
double sim_motor(int m);

#endif
