#include "interp.h"
#include "planner.h"
#include "settings.h"
#include "fixed.h"

static plan_block_t *s_cur;
static int64_t s_s;            /* distance along s_cur, Q16 um */
static uint32_t s_v;           /* speed, Q16 um per tick */
static bool s_wait_z;
static uint32_t s_wait_ticks;
static uint32_t s_z_timeouts;

void interp_init(void)
{
    s_cur = 0;
    s_s = 0;
    s_v = 0;
    s_wait_z = false;
    s_wait_ticks = 0;
    s_z_timeouts = 0;
}

/* (s * r) >> 32 for s >= 0, rounding toward zero. */
static inline int32_t mul_shr32(int64_t s, int64_t r)
{
    int64_t p = s * (r < 0 ? -r : r);
    int32_t q = (int32_t)(p >> 32);
    return r < 0 ? -q : q;
}

static void set_axes(const plan_block_t *b, int64_t s, int32_t path[N_MOTORS])
{
    for (int i = 0; i < N_AXES; i++) {
        int m = i == AX_Z ? b->zmotor : i;
        path[m] = b->end_cq8[i] - b->delta_cq8[i] + mul_shr32(s, b->ratio[i]);
    }
}

static void set_axes_end(const plan_block_t *b, int32_t path[N_MOTORS])
{
    for (int i = 0; i < N_AXES; i++) {
        int m = i == AX_Z ? b->zmotor : i;
        path[m] = b->end_cq8[i];
    }
}

ip_state_t interp_tick(int32_t path[N_MOTORS], bool hold, bool z_settled)
{
    if (s_wait_z) {
        uint32_t limit = (uint32_t)g_set[S_Z_WAIT_MS] * g_rate_hz / 1000u;
        s_wait_ticks++;
        if (z_settled || s_wait_ticks >= limit) {
            if (!z_settled) s_z_timeouts++;
            s_wait_z = false;
        } else {
            return hold ? IP_HELD : IP_WAIT_Z;
        }
    }
    if (!s_cur) {
        if (hold) { s_v = 0; return IP_HELD; }
        s_cur = plan_current();
        if (!s_cur) { s_v = 0; return IP_IDLE; }
        s_s = 0;
    }

    int64_t len = (int64_t)s_cur->len_um << 16;
    uint32_t a = s_cur->accel_at;
    uint32_t v;
    if (hold) {
        v = s_v > a ? s_v - a : 0;
    } else {
        plan_block_t *nx = plan_next();
        uint32_t vexit = (nx && !(s_cur->flags & BLK_ZONLY)) ? nx->entry_vt : 0;
        v = s_v + a;
        if (v > s_cur->nominal_vt) v = s_cur->nominal_vt;
        int64_t left = len - s_s;
        if (left < 0) left = 0;
        uint64_t lim = (uint64_t)vexit * vexit + 2u * (uint64_t)a * (uint64_t)left;
        if ((uint64_t)v * v > lim) v = isqrt64(lim);
        if (v == 0 && left > 0) v = 1;
    }
    s_v = v;
    if (v == 0) {
        set_axes(s_cur, s_s, path);
        return IP_HELD;
    }

    s_s += v;
    while (s_s >= len) {
        int64_t carry = s_s - len;
        set_axes_end(s_cur, path);
        bool zonly = (s_cur->flags & BLK_ZONLY) != 0;
        plan_discard_current();
        s_cur = plan_current();
        s_s = 0;
        if (zonly) {
            /* Z-only blocks end at rest; the next block waits until Z has got there. */
            s_cur = 0;
            s_v = 0;
            s_wait_z = true;
            s_wait_ticks = 0;
            return IP_WAIT_Z;
        }
        if (!s_cur) { s_v = 0; return IP_IDLE; }
        s_s = carry;
        len = (int64_t)s_cur->len_um << 16;
    }
    set_axes(s_cur, s_s, path);
    return IP_RUN;
}

bool interp_cut_zonly_down(int32_t path[N_MOTORS])
{
    if (!s_cur || !(s_cur->flags & BLK_ZONLY) || s_cur->delta_cq8[AX_Z] >= 0) return false;
    set_axes_end(s_cur, path);
    plan_discard_current();
    s_cur = 0;
    s_s = 0;
    s_v = 0;
    s_wait_z = true;
    s_wait_ticks = 0;
    return true;
}

void interp_abandon(void)
{
    s_cur = 0;
    s_s = 0;
    s_v = 0;
    s_wait_z = false;
}

bool interp_busy(void) { return s_cur != 0 || s_wait_z; }

uint32_t interp_speed_ums(void)
{
    return (uint32_t)(((uint64_t)s_v * g_rate_hz) >> 16);
}

uint32_t interp_z_timeouts(void) { return s_z_timeouts; }
