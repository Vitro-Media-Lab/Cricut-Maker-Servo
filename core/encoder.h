/*
 * Quadrature decoding with a full transition table.
 *
 * The hardware layer calls enc_update() from the change-notification
 * interrupt with the channel's two pins as ab = (B << 1) | A. The decoder
 * keeps a raw count in which "A leads B" (00 -> 01 -> 11 -> 10) is positive;
 * each motor's own sign is applied by whoever reads it (settings $240-$243).
 *
 * A transition where both pins changed at once (00 <-> 11 or 01 <-> 10) means
 * an edge was missed: the interrupt came too late. CutcutGo counted these and
 * then threw them away, so its position drifted. Here every one is counted in
 * `invalid`, reported in status (Ec:), and, when the channel was last seen
 * moving one way, applied as two counts that way (`guessed`), which is what a
 * missed edge at speed almost always is.
 */
#ifndef VC_ENCODER_H
#define VC_ENCODER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

typedef struct {
    volatile int32_t count;     /* raw position, A-leads-B positive */
    volatile uint32_t invalid;  /* transitions where both pins changed */
    volatile uint32_t guessed;  /* of those, how many were applied as +-2 */
    uint8_t state;              /* last (B << 1) | A */
    int8_t last_dir;            /* direction of the last valid step, 0 if none yet */
} enc_t;

extern enc_t g_enc[N_ENC];
/* When false, invalid transitions are only counted, never applied. */
extern volatile bool g_enc_guess;

void enc_init(enc_t *e, uint8_t ab);
void enc_update(enc_t *e, uint8_t ab);

/* Delta for (old << 2) | new: -1, 0, +1, or ENC_BAD. Exposed for tests. */
#define ENC_BAD 2
extern const int8_t enc_table[16];

#endif
