#include "test.h"
#include "../core/encoder.h"
#include "../core/fixed.h"

static const uint8_t FWD[4] = {0, 1, 3, 2};

/* Every one of the 16 transitions, checked against the definition. */
static void encoder_table_complete(void)
{
    for (int o = 0; o < 4; o++) {
        for (int n = 0; n < 4; n++) {
            int io = -1, in = -1;
            for (int k = 0; k < 4; k++) { if (FWD[k] == o) io = k; if (FWD[k] == n) in = k; }
            int step = (in - io + 4) % 4;
            int want = step == 0 ? 0 : step == 1 ? 1 : step == 3 ? -1 : ENC_BAD;
            CHECK_EQ(enc_table[(o << 2) | n], want);
        }
    }
}

static void encoder_counts_both_ways(void)
{
    enc_t e;
    enc_init(&e, 0);
    for (int i = 1; i <= 400; i++) enc_update(&e, FWD[i & 3]);
    CHECK_EQ(e.count, 400);
    CHECK_EQ(e.invalid, 0);
    for (int i = 399; i >= 0; i--) enc_update(&e, FWD[i & 3]);
    CHECK_EQ(e.count, 0);
    /* Repeated states (a bounce on the other pin's interrupt) change nothing. */
    enc_update(&e, 0); enc_update(&e, 0);
    CHECK_EQ(e.count, 0);
}

static void encoder_jitter_on_one_edge(void)
{
    enc_t e;
    enc_init(&e, 0);
    for (int i = 0; i < 1000; i++) { enc_update(&e, 1); enc_update(&e, 0); }
    CHECK_EQ(e.count, 0);
    CHECK_EQ(e.invalid, 0);
}

static void encoder_invalid_counted_and_guessed(void)
{
    enc_t e;
    g_enc_guess = true;
    enc_init(&e, 0);
    /* Moving forward, then an edge is missed: 1 -> 2 skips 3. */
    enc_update(&e, 1);                 /* +1 */
    enc_update(&e, 2);                 /* invalid: really +2 */
    CHECK_EQ(e.invalid, 1);
    CHECK_EQ(e.guessed, 1);
    CHECK_EQ(e.count, 3);
    enc_update(&e, 0);                 /* +1 */
    CHECK_EQ(e.count, 4);

    /* Moving backward, missed edge: applied backward. */
    enc_update(&e, 2);                 /* -1 */
    enc_update(&e, 1);                 /* invalid: really -2 */
    CHECK_EQ(e.count, 1);
    CHECK_EQ(e.invalid, 2);

    /* No direction known yet: counted, not applied. */
    enc_t f;
    enc_init(&f, 0);
    enc_update(&f, 3);
    CHECK_EQ(f.count, 0);
    CHECK_EQ(f.invalid, 1);
    CHECK_EQ(f.guessed, 0);

    /* Guessing switched off: counted only. */
    g_enc_guess = false;
    enc_t h;
    enc_init(&h, 0);
    enc_update(&h, 1);
    enc_update(&h, 2);
    CHECK_EQ(h.count, 1);
    CHECK_EQ(h.invalid, 1);
    g_enc_guess = true;
}

/* At speed with a late interrupt, a stream with skipped states still tracks. */
static void encoder_fast_stream_with_skips(void)
{
    enc_t e;
    enc_init(&e, 0);
    int truth = 0;
    unsigned seed = 12345;
    for (int i = 0; i < 20000; i++) {
        seed = seed * 1103515245u + 12345u;
        int step = ((seed >> 16) % 10) == 0 ? 2 : 1;   /* one in ten reads misses an edge */
        truth += step;
        enc_update(&e, FWD[truth & 3]);
    }
    CHECK_EQ(e.count, truth);
    CHECK(e.invalid > 1000);
    CHECK_EQ(e.invalid, e.guessed);
}

static void fixed_isqrt(void)
{
    CHECK_EQ(isqrt64(0), 0);
    CHECK_EQ(isqrt64(1), 1);
    CHECK_EQ(isqrt64(3), 1);
    CHECK_EQ(isqrt64(4), 2);
    CHECK_EQ(isqrt64(1000000), 1000);
    CHECK_EQ(isqrt64(999999), 999);
    uint64_t big = (uint64_t)4000000000u * 4000000000u;
    CHECK_EQ(isqrt64(big), 4000000000u);
    CHECK_EQ(isqrt64(big - 1), 3999999999u);
    CHECK_EQ(isqrt64(UINT64_MAX), 4294967295u);
    for (uint64_t v = 1; v < 5000000000ull; v = v * 3 + 7) {
        uint64_t r = isqrt64(v);
        CHECK(r * r <= v && (r + 1) * (r + 1) > v);
    }
    CHECK_EQ(div_round_i64(7, 2), 4);
    CHECK_EQ(div_round_i64(-7, 2), -4);
    CHECK_EQ(div_round_i64(5, 3), 2);
    CHECK_EQ(mul_shr_round(3, 1 << 15, 16), 2);
    CHECK_EQ(mul_shr_round(-3, 1 << 15, 16), -2);
}

void test_encoder_all(void)
{
    RUN(encoder_table_complete);
    RUN(encoder_counts_both_ways);
    RUN(encoder_jitter_on_one_edge);
    RUN(encoder_invalid_counted_and_guessed);
    RUN(encoder_fast_stream_with_skips);
    RUN(fixed_isqrt);
}
