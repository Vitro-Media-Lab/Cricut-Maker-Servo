#include "scope.h"

static uint16_t s_buf[SCOPE_WORDS];
/* Set up from the main loop, filled by the control tick (an interrupt on the PIC32): all
   volatile, so the compiler keeps the set-up stores before the one that starts it. */
static volatile uint8_t s_mask;
static volatile uint16_t s_every, s_skip;
static volatile uint32_t s_want, s_n, s_w;
static volatile bool s_run;

static int motors(uint8_t mask)
{
    int n = 0;
    for (int m = 0; m < N_MOTORS; m++) n += (mask >> m) & 1;
    return n;
}

uint32_t scope_capacity(uint8_t mask)
{
    return SCOPE_WORDS / (uint32_t)(1 + 2 * motors(mask));
}

void scope_start(uint8_t mask, uint32_t samples, uint16_t every)
{
    s_run = false;                  /* the tick leaves the buffer alone while this is set up */
    mask &= (uint8_t)((1u << N_MOTORS) - 1);
    uint32_t cap = scope_capacity(mask);
    s_mask = mask;
    s_every = every ? every : 1;
    s_skip = 0;
    s_want = samples < cap ? samples : cap;
    s_n = 0;
    s_w = 0;
    s_run = s_want > 0;
}

static int16_t sat16(int32_t v)
{
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

void scope_tick(const int32_t e_q8[N_MOTORS], const int32_t u[N_MOTORS], uint16_t flags)
{
    if (!s_run) return;
    if (s_skip) { s_skip--; return; }
    s_skip = (uint16_t)(s_every - 1);
    s_buf[s_w++] = flags;
    for (int m = 0; m < N_MOTORS; m++) {
        if (!((s_mask >> m) & 1)) continue;
        /* Q8 to Q4, rounding toward zero for either sign */
        int32_t e = e_q8[m] >= 0 ? e_q8[m] >> 4 : -((-e_q8[m]) >> 4);
        s_buf[s_w++] = (uint16_t)sat16(e);
        s_buf[s_w++] = (uint16_t)sat16(u[m]);
    }
    if (++s_n >= s_want) s_run = false;
}

bool scope_running(void) { return s_run; }
uint8_t scope_mask(void) { return s_mask; }
uint16_t scope_every(void) { return s_every; }
uint32_t scope_samples(void) { return s_run ? 0 : s_n; }
uint32_t scope_words(void) { return s_run ? 0 : s_w; }
const uint16_t *scope_data(void) { return s_buf; }
