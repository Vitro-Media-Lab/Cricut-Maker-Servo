#include "servo.h"
#include "settings.h"
#include "config.h"
#include "fixed.h"
#include <string.h>

/* x / 2^n, rounding toward zero, for any sign. */
static inline int64_t shr_tz(int64_t x, unsigned n)
{
    return x >= 0 ? (x >> n) : -((-x) >> n);
}

int32_t pct_to_duty(int32_t pct_milli)
{
    return (int32_t)(((int64_t)pct_milli * DUTY_FULL) / 100000);
}

static int32_t gain(int64_t num, int64_t den)
{
    return (int32_t)clamp_i64(num / den, 0, INT32_MAX);
}

void servo_gains_from_settings(servo_gains_t *g, int m, uint32_t rate_hz)
{
    int64_t D = DUTY_FULL, r = rate_hz;
    memset(g, 0, sizeof *g);
    /* Kp: % per count            -> Q16 duty per Q8 count       */
    g->kp = gain((int64_t)SETM(S_KP_X, m) * D * 256, 100000);
    /* Ki: % per count per second -> Q16 duty per Q8 count tick  */
    g->ki = gain((int64_t)SETM(S_KI_X, m) * D * 256, 100000 * r);
    /* Kd, Kff: % per count/ms    -> Q16 duty per Q8 count/tick  */
    g->kd = gain((int64_t)SETM(S_KD_X, m) * D * r * 256, 100000000LL);
    g->kff = gain((int64_t)SETM(S_KFF_X, m) * D * r * 256, 100000000LL);
    /* Kaff: % per count/ms^2     -> Q16 duty per Q8 count/tick^2 */
    {
        int64_t t = (int64_t)SETM(S_KAFF_X, m) * D * 256 / 1000;   /* stays inside int64 at 4 kHz */
        g->kaff = gain((t * r / 10000) * r, 10000);
    }
    g->kfc = pct_to_duty(SETM(S_KFC_X, m));
    g->imax = pct_to_duty(SETM(S_IMAX_X, m));
    g->umax = pct_to_duty(SETM(S_UMAX_X, m));
    g->deadband_q8 = SETM(S_DEADBAND_X, m) * 256;
    g->give_up_ticks = rate_hz * SERVO_GIVE_UP_MS / 1000u;
    g->rest = (uint8_t)g_set[S_HOLDER_REST];
    g->arm_ticks = rate_hz / 100u;
    g->bleed_shift = 0;
    while ((1u << (g->bleed_shift + 1)) <= rate_hz * 32u / 1000u) g->bleed_shift++;
    if (m == M_ZA || m == M_ZB) {
        g->press_dir = -1;                      /* down, into the material */
        g->press_max = pct_to_duty(g_set[S_PRESS_DUTY]);
    }
}

void servo_reset(servo_t *s)
{
    s->iacc = 0;
    s->e_prev = 0;
    s->d_filt = 0;
    s->v_prev = 0;
    s->in_db = false;
    s->let_go = false;
    s->rest_ticks = 0;
    s->e_let = 0;
    s->primed = false;
    s->bleeding = false;
    s->armed = false;
    s->db_still = 0;
    s->act_db = 0;
    s->i_still = 0;
    s->i_entry = 0;
    s->u = 0;
    s->e = 0;
}

int32_t servo_update(servo_t *s, int32_t sp, int32_t vel, int32_t act, int32_t cap)
{
    const servo_gains_t *g = &s->g;
    int32_t e = sp - act;
    if (!s->primed) { s->e_prev = e; s->v_prev = vel; s->primed = true; }
    int32_t de = e - s->e_prev;
    s->e_prev = e;
    s->d_filt += (de * 16 - s->d_filt) / 4;     /* first order, alpha 1/4, kept x16 */
    int32_t acc = vel - s->v_prev;
    s->v_prev = vel;
    s->e = e;

    bool was_db = s->in_db;
    if (vel == 0 && g->deadband_q8 > 0) {
        int32_t ae = abs_i32(e);
        if (s->in_db) { if (ae > 2 * g->deadband_q8) s->in_db = false; }
        else if (ae <= g->deadband_q8 && abs_i32(de) <= g->deadband_q8) s->in_db = true;
    } else {
        s->in_db = false;
    }
    /*
     * Let go at rest. A geared DC motor held by friction can stop a few counts
     * short and never close them: the integrator winds up past the friction,
     * the motor jumps past, winds up the other way, and hunts (a buzz) for as
     * long as it stands there. At rest, outside the deadband for longer than
     * give_up_ticks, it stops pushing and the brake holds it where it is. It
     * pushes again when the setpoint moves, or if the motor is moved by more
     * than twice the deadband (and a count) from where it let go. A holder
     * pressing into the material never lets go: that push is the pen pressure.
     */
    if (vel != 0) {
        s->let_go = false;
        s->rest_ticks = 0;
    } else if (s->let_go) {
        if (abs_i32(e - s->e_let) > 2 * g->deadband_q8 + 256) { s->let_go = false; s->rest_ticks = 0; }
    } else if (s->in_db) {
        s->rest_ticks = 0;
    } else if (g->give_up_ticks > 0 && !(g->press_dir != 0 && (int64_t)e * g->press_dir > 0)) {
        if (++s->rest_ticks >= g->give_up_ticks) { s->let_go = true; s->e_let = e; }
    }
    int32_t hi = g->umax, lo = -g->umax;
    if (cap > 0) { if (hi > cap) hi = cap; if (lo < -cap) lo = -cap; }
    if (g->press_dir < 0 && g->press_max > 0 && lo < -g->press_max) lo = -g->press_max;
    if (g->press_dir > 0 && g->press_max > 0 && hi > g->press_max) hi = g->press_max;

    /*
     * Inside the deadband an axis stops correcting. X and Y let go entirely: friction holds
     * them and nothing pushes back. A holder has a load that does push back (the pen's spring
     * once it meets the paper, the holder's own weight), so it keeps the steady push that got
     * it there (the integrator, frozen): let go ($315=0), the spring would lift it out of the
     * band, the loop would grab it again from nothing, and it would stutter through the gears
     * for as long as the pen is down (heard on the author's machine, 2 November 2026).
     */
    if (s->in_db && g->press_dir != 0 && g->rest != SERVO_REST_LET_GO) {
        /*
         * The push it entered with is whatever the integrator held on arrival, and that is not
         * always what the holder needs. Coming up from pressing a pen it can still be pushing
         * down, at hover, with nothing to push against: friction holds it until the gears or
         * the carriage's vibration let it creep, it leaves the band, is pulled back, and enters
         * with another leftover push, and it grinds where it hovers (the author's machine,
         * November 2026, with 0.1.2: $315=1). Once it has come to rest in the band (10 ms
         * without a count: it can enter still coasting), the push is watched:
         *   $315=2  pushed along by its own push, a count or more past where it came to rest,
         *           nothing is pushing back: the push bleeds until it stops.
         *   $315=3  the push bleeds while it stays put, to nothing at hover; the moment its load
         *           (the pen's spring) moves it a count back against the push, it holds halfway
         *           between that push and the one it came to rest with.
         */
        if (!was_db) { s->act_db = act; s->db_still = 0; s->armed = false; s->bleeding = false; }
        if (!s->armed) {
            if (act != s->act_db) { s->act_db = act; s->db_still = 0; }
            else if (++s->db_still >= g->arm_ticks) {
                s->armed = true;
                s->db_still = 0;
                s->i_still = s->i_entry = s->iacc;
                s->bleeding = g->rest == SERVO_REST_LEAST;
            }
        } else {
            int dir = s->iacc > 0 ? 1 : s->iacc < 0 ? -1 : 0;
            int32_t ahead = (act - s->act_db) * dir;      /* Q8, + = the way it pushes */
            int64_t d = shr_tz(s->iacc, g->bleed_shift);
            if (g->rest == SERVO_REST_CREEP) {
                /* each count it creeps buys another 10 ms of bleeding: it stops when the holder does */
                if (dir != 0 && ahead >= 256) { s->act_db = act; s->db_still = g->arm_ticks; }
                if (s->db_still > 0) { s->db_still--; s->iacc = d ? s->iacc - d : 0; }
            } else if (s->bleeding) {
                if (dir != 0 && ahead <= -256) {
                    /* Both pushes held it still: the one it came to rest with, and the last one
                       before the load won. Halfway between is well inside what holds it. */
                    s->iacc = shr_tz(s->i_still + s->i_entry, 1);
                    s->bleeding = false;
                } else {
                    if (ahead == 0) s->i_still = s->iacc;
                    s->iacc = d ? s->iacc - d : 0;
                    if (s->iacc == 0) s->bleeding = false;
                }
            }
        }
        int32_t hold = (int32_t)clamp_i64(shr_tz(s->iacc, 16), lo, hi);
        s->u = hold;
        return hold;
    }
    if (s->in_db || s->let_go) {
        s->iacc = 0;
        s->u = 0;
        return 0;
    }

    int64_t u = shr_tz((int64_t)g->kp * e, 16)
              + shr_tz((int64_t)g->kd * s->d_filt, 20)
              + shr_tz((int64_t)g->kff * vel, 16)
              + shr_tz((int64_t)g->kaff * acc, 16);
    if (vel != 0 && g->kfc) u += (g->kfc * clamp_i32(vel, -16, 16)) / 16;   /* 32-bit: |kfc| <= DUTY_FULL */
    int64_t total = u + shr_tz(s->iacc, 16);

    bool windup = (total > hi && e > 0) || (total < lo && e < 0);
    if (!windup) {
        int64_t lim = (int64_t)g->imax * 65536;
        s->iacc = clamp_i64(s->iacc + (int64_t)g->ki * e, -lim, lim);
    }
    int32_t out = (int32_t)clamp_i64(total, lo, hi);
    s->u = out;
    return out;
}
