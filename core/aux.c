#include "aux.h"
#include "planner.h"
#include "fixed.h"

void aux_start(aux_t *x, int32_t from_cq8, int32_t to_cq8, int32_t speed_cps, int32_t accel_cps2)
{
    x->pos = (int64_t)from_cq8 * 256;
    x->target = (int64_t)to_cq8 * 256;
    x->v = 0;
    /* counts/s to Q16 counts/tick, counts/s^2 to Q16 counts/tick^2 */
    int64_t vm = ((int64_t)speed_cps << 16) / (int64_t)g_rate_hz;
    int64_t am = ((int64_t)accel_cps2 << 16) / ((int64_t)g_rate_hz * g_rate_hz);
    x->vmax = (int32_t)clamp_i64(vm, 1, INT32_MAX / 4);
    x->a = (int32_t)clamp_i64(am, 1, INT32_MAX / 4);
    x->stopping = false;
    x->active = x->pos != x->target;
}

void aux_stop(aux_t *x) { if (x->active) x->stopping = true; }

void aux_halt(aux_t *x)
{
    x->active = false;
    x->stopping = false;
    x->v = 0;
    x->target = x->pos;
}

bool aux_step(aux_t *x)
{
    if (!x->active) return false;
    int64_t d = x->target - x->pos;
    int32_t dir = d > 0 ? 1 : (d < 0 ? -1 : 0);
    int64_t left = abs_i64(d);
    int64_t sp = abs_i32(x->v);

    if (x->stopping) {
        sp = sp > x->a ? sp - x->a : 0;
        if (sp == 0) { aux_halt(x); return false; }
        dir = x->v > 0 ? 1 : -1;
    } else {
        sp += x->a;
        if (sp > x->vmax) sp = x->vmax;
        uint64_t lim = 2u * (uint64_t)x->a * (uint64_t)left;
        if ((uint64_t)sp * (uint64_t)sp > lim) sp = isqrt64(lim);
        if (sp == 0) sp = 1;
        if (sp >= left) {
            x->pos = x->target;
            x->v = 0;
            x->active = false;
            return false;
        }
    }
    x->pos += dir * sp;
    x->v = (int32_t)(dir * sp);
    return true;
}
