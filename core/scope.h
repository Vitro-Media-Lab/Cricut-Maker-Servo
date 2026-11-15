/*
 * A recording of the control loop, tick by tick, for tuning on the machine: what each chosen
 * motor's following error and drive did, and whether it was moving, resting in its deadband
 * or let go. It runs alongside whatever the machine is doing (a job, a pen pressing, nothing).
 *
 *   $TR=mask,ms[,every]   start one now: motors in mask (1 X, 2 Y, 4 holder A, 8 holder B),
 *                         for ms milliseconds, one sample every `every` ticks (default 1)
 *   $TR                   wait for it to finish, then send it (and again, any time after)
 *
 * Sent as
 *   [TR:mask=5,every=1,hz=1000,n=2000,words=10000]
 *   [TRD:<hex, four digits a word>]           ...as many as it takes
 *   [TR:end,sum=<sum of all words, mod 65536, hex>]
 * Each sample is one flags word, then for each motor in the mask, lowest first, its error
 * (setpoint - actual, sixteenths of a count, saturated) and its drive (+-32767 is +-100 %).
 * Flags: bit m moving (setpoint changed this tick), bit 4+m in the deadband, bit 8+m let go,
 * bits 12-15 the machine state (mstate_t). tools/serial-bridge/scope.py reads it.
 */
#ifndef VC_SCOPE_H
#define VC_SCOPE_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#define SCOPE_WORDS 16384u          /* 32 KB */

/* The most samples a recording of these motors can hold. */
uint32_t scope_capacity(uint8_t mask);
/* Start recording now (an earlier recording is dropped). */
void scope_start(uint8_t mask, uint32_t samples, uint16_t every);
/* From the control tick, after every motor's output is decided. */
void scope_tick(const int32_t e_q8[N_MOTORS], const int32_t u[N_MOTORS], uint16_t flags);
bool scope_running(void);
/* What was recorded: 0 words when nothing has been. */
uint8_t scope_mask(void);
uint16_t scope_every(void);
uint32_t scope_samples(void);
uint32_t scope_words(void);
const uint16_t *scope_data(void);

#endif
