#include "planner.h"
#include "settings.h"
#include "fixed.h"
#include <string.h>

#define Q30 (1LL << 30)

static plan_block_t s_blk[PLANNER_SIZE];
static uint64_t s_bwd_sq[PLANNER_SIZE];   /* backward-pass bound per block, Q32 */
static volatile uint16_t s_head;          /* next free slot: main loop */
static volatile uint16_t s_tail;          /* executing block: interrupt */
static int32_t s_pos_um[N_AXES];
static int32_t s_pos_cq8[N_MOTORS];

uint32_t g_rate_hz = 1000;
int32_t g_origin_cq8[N_MOTORS];

static inline uint16_t next_i(uint16_t i) { return (uint16_t)((i + 1) % PLANNER_SIZE); }
static inline uint16_t prev_i(uint16_t i) { return (uint16_t)((i + PLANNER_SIZE - 1) % PLANNER_SIZE); }

int32_t cpm_milli(int motor) { return g_set[S_CPM_X + motor]; }

int64_t um_rel_to_cq8(int motor, int64_t um)
{
    /* counts = um * cpm_milli / 1e6; Q8 is * 256: um * cpm * 32 / 125000 */
    return div_round_i64(um * (int64_t)cpm_milli(motor) * 32, 125000);
}

int32_t um_to_cq8(int motor, int32_t um)
{
    return sat_i32(g_origin_cq8[motor] + um_rel_to_cq8(motor, um));
}

int32_t cq8_to_um(int motor, int32_t cq8)
{
    int64_t rel = (int64_t)cq8 - g_origin_cq8[motor];
    return sat_i32(div_round_i64(rel * 125000, (int64_t)cpm_milli(motor) * 32));
}

uint32_t ums_to_vt(int64_t ums)
{
    if (ums <= 0) return 0;
    int64_t v = div_round_i64(ums * 65536, (int64_t)g_rate_hz);
    return v > UINT32_MAX / 2 ? UINT32_MAX / 2 : (uint32_t)v;
}

uint32_t ums2_to_at(int64_t ums2)
{
    if (ums2 <= 0) return 0;
    int64_t r2 = (int64_t)g_rate_hz * g_rate_hz;
    int64_t v = div_round_i64(ums2 * 65536, r2);
    return v > UINT32_MAX / 2 ? UINT32_MAX / 2 : (uint32_t)v;
}

void plan_init(void)
{
    memset(s_blk, 0, sizeof s_blk);
    memset(s_bwd_sq, 0, sizeof s_bwd_sq);
    s_head = s_tail = 0;
    memset(s_pos_um, 0, sizeof s_pos_um);
    memset(s_pos_cq8, 0, sizeof s_pos_cq8);
}

void plan_apply_settings(void) { /* limits are read from g_set per block */ }

int plan_count(void)
{
    uint16_t h = s_head, t = s_tail;
    return (int)((h + PLANNER_SIZE - t) % PLANNER_SIZE);
}

int plan_free(void) { return PLANNER_USABLE - plan_count(); }
bool plan_full(void) { return plan_count() >= PLANNER_USABLE; }

void plan_clear(void)
{
    s_head = s_tail = 0;
}

void plan_sync(const int32_t pos_um[N_AXES], const int32_t path_cq8[N_MOTORS])
{
    memcpy(s_pos_um, pos_um, sizeof s_pos_um);
    memcpy(s_pos_cq8, path_cq8, sizeof s_pos_cq8);
}

void plan_position(int32_t pos_um[N_AXES]) { memcpy(pos_um, s_pos_um, sizeof s_pos_um); }

plan_block_t *plan_current(void)
{
    uint16_t t = s_tail;
    return t == s_head ? NULL : &s_blk[t];
}

plan_block_t *plan_next(void)
{
    uint16_t t = s_tail;
    if (t == s_head) return NULL;
    uint16_t n = next_i(t);
    return n == s_head ? NULL : &s_blk[n];
}

plan_block_t *plan_peek(int k)
{
    if (k < 0 || k >= plan_count()) return NULL;
    return &s_blk[(s_tail + k) % PLANNER_SIZE];
}

void plan_discard_current(void)
{
    uint16_t t = s_tail;
    if (t != s_head) s_tail = next_i(t);
}

/* Q32 speed squared gained over a block at its acceleration: 2 * a * L. */
static uint64_t gain_sq(const plan_block_t *b)
{
    return ((uint64_t)b->accel_at * b->len_um * 2u) << 16;
}

static uint64_t junction_sq(const plan_block_t *p, const plan_block_t *b)
{
    if ((p->flags | b->flags) & BLK_ZONLY) return 0;
    int64_t dot = 0;
    for (int i = 0; i < N_AXES; i++) dot += (int64_t)p->unit_q30[i] * b->unit_q30[i];
    int64_t cos_t = -(dot >> 30);                   /* Q30, 1 = full reversal */
    uint64_t cap = min_u64((uint64_t)p->nominal_vt * p->nominal_vt, (uint64_t)b->nominal_vt * b->nominal_vt);
    if (cos_t > Q30 - 1074) return 0;               /* reversal (cos > 0.999999) */
    if (cos_t < -Q30 + 1074) return cap;            /* straight on */
    uint64_t half = (uint64_t)(Q30 - cos_t) / 2u;   /* (1 - cos) / 2, Q30 */
    uint64_t sin_h = isqrt64(half << 30);           /* Q30 */
    if (sin_h >= (uint64_t)Q30) return cap;
    uint64_t ratio = (sin_h << 16) / ((uint64_t)Q30 - sin_h);  /* sin / (1 - sin), Q16 */
    uint64_t a = min_u32(p->accel_at, b->accel_at);
    uint64_t x = a * (uint64_t)g_set[S_JUNCTION_DEV];          /* Q16 um^2/tick^2 */
    if (ratio && x > UINT64_MAX / ratio) return cap;
    return min_u64(x * ratio, cap);
}

/* Re-plan entry speeds after block `nw` (not yet published) was written. */
static void recalc(uint16_t nw)
{
    uint16_t t = s_tail;
    if (nw == t) return;                            /* the only block: starts from rest */

    plan_block_t *b = &s_blk[nw];
    s_bwd_sq[nw] = min_u64(b->max_entry_sq, gain_sq(b));
    uint16_t first = nw;
    uint16_t i = prev_i(nw);
    while (i != t) {
        plan_block_t *c = &s_blk[i];
        uint64_t lim = s_bwd_sq[next_i(i)] + gain_sq(c);
        uint64_t bwd = min_u64(c->max_entry_sq, lim);
        if (bwd == s_bwd_sq[i]) break;              /* unchanged: nothing before it changes */
        s_bwd_sq[i] = bwd;
        first = i;
        i = prev_i(i);
    }

    for (i = first;; i = next_i(i)) {
        plan_block_t *c = &s_blk[i];
        plan_block_t *p = &s_blk[prev_i(i)];
        uint64_t fwd = p->entry_sq + gain_sq(p);
        uint64_t e = min_u64(s_bwd_sq[i], fwd);
        if (e != c->entry_sq || i == nw) {
            c->entry_sq = e;
            c->entry_vt = isqrt64(e);
        }
        if (i == nw) break;
    }
}

int plan_line(const int32_t target_um[N_AXES], int32_t feed_ums, uint8_t holder)
{
    if (plan_full()) return -1;

    int64_t d[N_AXES], sum = 0;
    for (int i = 0; i < N_AXES; i++) {
        d[i] = (int64_t)target_um[i] - s_pos_um[i];
        sum += d[i] * d[i];
    }
    uint32_t len = isqrt64((uint64_t)sum);
    if (len == 0) return 0;

    uint16_t h = s_head;
    plan_block_t *b = &s_blk[h];
    memset(b, 0, sizeof *b);
    b->len_um = len;
    b->zmotor = holder ? M_ZB : M_ZA;
    if (d[AX_X] == 0 && d[AX_Y] == 0) b->flags |= BLK_ZONLY;

    int64_t v = feed_ums > 0 ? feed_ums : INT32_MAX;
    int64_t a = INT32_MAX;
    int32_t new_cq8[N_MOTORS];
    memcpy(new_cq8, s_pos_cq8, sizeof new_cq8);
    for (int i = 0; i < N_AXES; i++) {
        int m = i == AX_Z ? b->zmotor : i;
        b->target_um[i] = target_um[i];
        int32_t end = um_to_cq8(m, target_um[i]);
        b->end_cq8[i] = end;
        b->delta_cq8[i] = end - s_pos_cq8[m];
        new_cq8[m] = end;
        b->ratio[i] = ((int64_t)b->delta_cq8[i] * 65536) / (int64_t)len;
        b->unit_q30[i] = (int32_t)((d[i] * Q30) / (int64_t)len);
        if (d[i] != 0) {
            int64_t ad = abs_i64(d[i]);
            int64_t rate = (int64_t)g_set[S_RATE_X + m] * 1000 / 60;      /* um/s */
            int64_t acc = (int64_t)g_set[S_ACC_X + m] * 1000;             /* um/s^2 */
            int64_t vl = rate * len / ad, al = acc * len / ad;
            if (vl < v) v = vl;
            if (al < a) a = al;
        }
    }
    b->nominal_vt = ums_to_vt(v);
    if (b->nominal_vt < 1) b->nominal_vt = 1;
    b->accel_at = ums2_to_at(a);
    if (b->accel_at < 1) b->accel_at = 1;

    if (plan_count() == 0) {
        b->max_entry_sq = 0;
    } else {
        b->max_entry_sq = junction_sq(&s_blk[prev_i(h)], b);
    }
    b->entry_sq = 0;
    b->entry_vt = 0;
    s_bwd_sq[h] = 0;

    recalc(h);

    /* Publish: the block is complete before the interrupt can see it. */
    __asm__ __volatile__("" ::: "memory");
    s_head = next_i(h);

    memcpy(s_pos_um, target_um, sizeof s_pos_um);
    memcpy(s_pos_cq8, new_cq8, sizeof s_pos_cq8);
    return 1;
}
