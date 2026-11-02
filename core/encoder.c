#include "encoder.h"

enc_t g_enc[N_ENC];
volatile bool g_enc_guess = true;

/*
 * Index (old << 2) | new, state = (B << 1) | A.
 * Forward (A leads B): 0 -> 1 -> 3 -> 2 -> 0.
 */
const int8_t enc_table[16] = {
    /* old 0 */ 0, +1, -1, ENC_BAD,
    /* old 1 */ -1, 0, ENC_BAD, +1,
    /* old 2 */ +1, ENC_BAD, 0, -1,
    /* old 3 */ ENC_BAD, -1, +1, 0,
};

void enc_init(enc_t *e, uint8_t ab)
{
    e->count = 0;
    e->invalid = 0;
    e->guessed = 0;
    e->state = ab & 3;
    e->last_dir = 0;
}

void enc_update(enc_t *e, uint8_t ab)
{
    ab &= 3;
    int8_t d = enc_table[(e->state << 2) | ab];
    e->state = ab;
    if (d == ENC_BAD) {
        e->invalid++;
        if (g_enc_guess && e->last_dir != 0) {
            e->count += 2 * e->last_dir;
            e->guessed++;
        }
        return;
    }
    if (d != 0) {
        e->count += d;
        e->last_dir = d;
    }
}
