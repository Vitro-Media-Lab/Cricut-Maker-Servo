#include "machine.h"
#include "planner.h"
#include "interp.h"
#include "aux.h"
#include "servo.h"
#include "backlash.h"
#include "encoder.h"
#include "settings.h"
#include "fixed.h"
#include "hal.h"
#include "scope.h"
#include <string.h>

int32_t g_path_cq8[N_MOTORS];
int32_t g_act_cq8[N_MOTORS];

static volatile mstate_t s_state;
static servo_t s_sv[N_MOTORS];
static backlash_t s_bl[N_MOTORS];
static aux_t s_aux[N_MOTORS];
static int32_t s_off[N_MOTORS];
static int32_t s_act_prev[N_MOTORS];
static int32_t s_out[N_MOTORS];
static uint32_t s_ticks;

/* settings, cached by mach_apply_settings */
static int8_t s_dsign[N_MOTORS], s_esign[N_MOTORS];
static uint8_t s_ch[N_MOTORS];
static uint8_t s_enable;
static int32_t s_settle_q8;
static uint32_t s_settle_ticks, s_fe_ticks;
static int32_t s_fe_q8[N_MOTORS], s_stall_q8[N_MOTORS];

/* per-motor tracking */
static uint32_t s_settle_cnt[N_MOTORS];
static bool s_settled[N_MOTORS];
static uint32_t s_fe_cnt[N_MOTORS];
static bool s_fe_off[N_MOTORS];
static int32_t s_cap[N_MOTORS];
static bool s_homed[N_MOTORS];

static volatile uint8_t s_holder;
static volatile bool s_mat_loaded;
static volatile int s_alarm;
static volatile bool s_sync;

/* requests (main loop sets, tick clears) */
static volatile uint8_t r_hold, r_resume, r_reset, r_reset_off, r_home, r_mat, r_ol, r_unlock, r_freeze, r_thaw, r_flush_done;
static int r_ol_motor;
static int32_t r_ol_duty;
static uint32_t r_ol_ticks;

/* events (tick posts, main loop takes) */
#define EVQ 8
static mev_t s_evq[EVQ];
static volatile uint8_t s_ev_head, s_ev_tail;

static void post(uint8_t code, int8_t motor, int32_t value)
{
    uint8_t h = s_ev_head, n = (uint8_t)((h + 1) % EVQ);
    if (n == s_ev_tail) return;
    s_evq[h].code = code;
    s_evq[h].motor = motor;
    s_evq[h].value = value;
    s_ev_head = n;
}

bool mach_poll_event(mev_t *ev)
{
    uint8_t t = s_ev_tail;
    if (t == s_ev_head) return false;
    *ev = s_evq[t];
    s_ev_tail = (uint8_t)((t + 1) % EVQ);
    return true;
}

static inline bool enabled(int m) { return (s_enable >> m) & 1u; }
static inline int zmotor(void) { return s_holder ? M_ZB : M_ZA; }

/* mm/min and mm/s^2 to counts/s and counts/s^2 for motor m */
static int32_t cps(int m, int32_t mm_min) { return (int32_t)((int64_t)mm_min * cpm_milli(m) / 60000); }
static int32_t cps2(int m, int32_t mm_s2) { return (int32_t)((int64_t)mm_s2 * cpm_milli(m) / 1000); }
static int32_t mm_cq8(int m, int32_t um) { return (int32_t)um_rel_to_cq8(m, um); }

/* ------------------------------------------------------------------ */
/* Holding, stopping, homing, loading                                   */
/* ------------------------------------------------------------------ */

typedef enum { HP_DECEL, HP_LIFT, HP_DONE, HP_LOWER, HP_SETTLE } hold_phase_t;
static hold_phase_t s_hp;
static int32_t s_held_z;
static bool s_lifted;

typedef enum { SP_DECEL, SP_FLUSH, SP_LIFT } stop_phase_t;
static stop_phase_t s_sp;
static bool s_stop_off;
static mstate_t s_stop_from;

typedef enum { H_Z_SEEK, H_Z_BACK, H_Z_LOCATE, H_Z_PULL, H_X_SEEK, H_X_BACK, H_X_LOCATE, H_X_PULL, H_Y } home_phase_t;
static home_phase_t s_h;
static uint8_t s_hmask;          /* motors taking part in the current phase */
static uint8_t s_found;
static uint8_t s_stall_cnt[N_MOTORS];
static int32_t s_still_ref[N_MOTORS];     /* actual position at the start of the stillness window */
static bool s_still[N_MOTORS];            /* moved no more than 2 counts over the last window */
static uint32_t s_enc_ref[N_MOTORS];      /* invalid transitions at the start of the encoder check window */
static int32_t s_enc_limit;               /* $314, invalid transitions per second before an alarm */
static uint16_t s_still_ticks[N_MOTORS];  /* ticks since the encoder last changed */

static bool s_loading;
static int s_ol_motor;
static int32_t s_ol_duty, s_ol_start;
static uint32_t s_ol_left;

static void snap(int m)
{
    /* path to where the motor is: the setpoint stops pushing */
    g_path_cq8[m] = g_act_cq8[m] - s_off[m];
}

static void alarm(int code, int8_t motor, int32_t value, uint8_t ev)
{
    for (int m = 0; m < N_MOTORS; m++) { aux_halt(&s_aux[m]); s_cap[m] = 0; s_fe_off[m] = false; }
    interp_abandon();
    s_alarm = code;
    s_state = MS_ALARM;
    post(ev, motor, value);
    post(EV_FLUSH, -1, 0);
}

static int8_t dir_of(uint8_t mask_m, int m) { (void)mask_m; return m == M_X ? -1 : +1; }

static void seek_start(uint8_t mask, int32_t dist_um, int32_t feed_mm_min)
{
    s_hmask = 0;
    s_found = 0;
    for (int m = 0; m < N_MOTORS; m++) {
        if (!((mask >> m) & 1u) || !enabled(m)) continue;
        int8_t d = dir_of(mask, m);
        int32_t rate = SETM(S_RATE_X, m) / 2;
        int32_t f = feed_mm_min < rate ? feed_mm_min : rate;
        aux_start(&s_aux[m], g_path_cq8[m], g_path_cq8[m] + d * mm_cq8(m, dist_um), cps(m, f), cps2(m, SETM(S_ACC_X, m)));
        s_fe_off[m] = true;
        s_cap[m] = pct_to_duty(g_set[S_HOME_DUTY]);
        s_stall_cnt[m] = 0;
        s_still[m] = false;
        s_still_ref[m] = g_act_cq8[m];
        s_hmask |= (uint8_t)(1u << m);
    }
}

/* 1: every motor found its stop; 0: still going; -1: one ran out of travel (its index in *bad). */
static int seek_step(int *bad)
{
    for (int m = 0; m < N_MOTORS; m++) {
        if (!((s_hmask >> m) & 1u) || ((s_found >> m) & 1u)) continue;
        int8_t d = dir_of(s_hmask, m);
        /* stalled: well behind the setpoint and not moving (a weak motor that only lags is still moving) */
        if (s_sv[m].e * d > s_stall_q8[m] && s_still[m]) {
            if (++s_stall_cnt[m] >= 4) {
                aux_halt(&s_aux[m]);
                snap(m);
                s_found |= (uint8_t)(1u << m);
                s_cap[m] = 0;
                s_fe_off[m] = false;
                continue;
            }
        } else {
            s_stall_cnt[m] = 0;
        }
        if (!aux_step(&s_aux[m]) && !((s_found >> m) & 1u)) { *bad = m; return -1; }
        g_path_cq8[m] = aux_cq8(&s_aux[m]);
    }
    return s_found == s_hmask ? 1 : 0;
}

static void move_start(uint8_t mask, int32_t dist_um, int8_t sign)
{
    s_hmask = 0;
    for (int m = 0; m < N_MOTORS; m++) {
        if (!((mask >> m) & 1u) || !enabled(m)) continue;
        int8_t d = (int8_t)(dir_of(mask, m) * sign);
        aux_start(&s_aux[m], g_path_cq8[m], g_path_cq8[m] + d * mm_cq8(m, dist_um),
                  cps(m, SETM(S_RATE_X, m) / 2), cps2(m, SETM(S_ACC_X, m)));
        s_hmask |= (uint8_t)(1u << m);
    }
}

/* true when every move in s_hmask is done */
static bool moves_step(void)
{
    bool busy = false;
    for (int m = 0; m < N_MOTORS; m++) {
        if (!((s_hmask >> m) & 1u)) continue;
        if (aux_step(&s_aux[m])) busy = true;
        g_path_cq8[m] = aux_cq8(&s_aux[m]);
    }
    return !busy;
}

#define ZMASK ((1u << M_ZA) | (1u << M_ZB))
#define XMASK (1u << M_X)

static void home_phase(home_phase_t h)
{
    s_h = h;
    int32_t pull = g_set[S_HOME_PULLOFF] > 0 ? g_set[S_HOME_PULLOFF] : 0;
    int32_t back = pull > 500 ? pull : 1000;
    switch (h) {
    case H_Z_SEEK: seek_start(ZMASK, g_set[S_DEPTH_Z] + 5000, g_set[S_HOME_SEEK]); break;
    case H_Z_BACK: move_start(ZMASK, back, -1); break;
    case H_Z_LOCATE: seek_start(ZMASK, back + 2000, g_set[S_HOME_LOCATE]); break;
    case H_Z_PULL: move_start(ZMASK, pull, -1); break;
    case H_X_SEEK: seek_start(XMASK, g_set[S_TRAVEL_X] * 1200 + 10000, g_set[S_HOME_SEEK]); break;
    case H_X_BACK: move_start(XMASK, back, -1); break;
    case H_X_LOCATE: seek_start(XMASK, back + 2000, g_set[S_HOME_LOCATE]); break;
    case H_X_PULL: move_start(XMASK, pull, -1); break;
    case H_Y: break;
    }
}

static void home_step(void)
{
    int bad = -1, r;
    bool locate = g_set[S_HOME_LOCATE] > 0;
    switch (s_h) {
    case H_Z_SEEK:
    case H_Z_LOCATE:
    case H_X_SEEK:
    case H_X_LOCATE:
        r = seek_step(&bad);
        if (r < 0) { alarm(9, (int8_t)bad, 0, EV_ALARM_HOMING); return; }
        if (r == 0) return;
        if (s_h == H_Z_SEEK) home_phase(locate ? H_Z_BACK : H_Z_PULL);
        else if (s_h == H_Z_LOCATE) home_phase(H_Z_PULL);
        else if (s_h == H_X_SEEK) home_phase(locate ? H_X_BACK : H_X_PULL);
        else home_phase(H_X_PULL);
        return;
    case H_Z_BACK:
        if (moves_step()) home_phase(H_Z_LOCATE);
        return;
    case H_X_BACK:
        if (moves_step()) home_phase(H_X_LOCATE);
        return;
    case H_Z_PULL:
        if (!moves_step()) return;
        for (int m = M_ZA; m <= M_ZB; m++) {
            if (!enabled(m)) continue;
            g_origin_cq8[m] = g_path_cq8[m];
            s_homed[m] = true;
        }
        home_phase(H_X_SEEK);
        return;
    case H_X_PULL:
        if (!moves_step()) return;
        if (enabled(M_X)) {
            g_origin_cq8[M_X] = g_path_cq8[M_X];
            s_homed[M_X] = true;
        }
        home_phase(H_Y);
        return;
    case H_Y:
        /* No Y home on this machine: Y is zeroed where the mat is, as CutcutGo did. */
        g_origin_cq8[M_Y] = g_path_cq8[M_Y];
        s_homed[M_Y] = true;
        s_state = MS_IDLE;
        s_sync = true;
        post(EV_HOMED, -1, 0);
        return;
    }
}

static void hold_step(void)
{
    int zm = zmotor();
    switch (s_hp) {
    case HP_DECEL: {
        ip_state_t ip = interp_tick(g_path_cq8, true, s_settled[zm]);
        if (ip == IP_RUN) return;
        int32_t z0 = g_origin_cq8[zm];
        s_lifted = false;
        if (g_set[S_HOLD_LIFT] && enabled(zm) && g_path_cq8[zm] < z0 - 16) {
            s_held_z = g_path_cq8[zm];
            aux_start(&s_aux[zm], g_path_cq8[zm], z0, cps(zm, SETM(S_RATE_X, zm)), cps2(zm, SETM(S_ACC_X, zm)));
            s_lifted = true;
            s_hp = HP_LIFT;
        } else {
            s_hp = HP_DONE;
        }
        return;
    }
    case HP_LIFT:
        if (!aux_step(&s_aux[zm])) s_hp = HP_DONE;
        g_path_cq8[zm] = aux_cq8(&s_aux[zm]);
        return;
    case HP_DONE:
        return;
    case HP_LOWER:
        if (!aux_step(&s_aux[zm])) s_hp = HP_SETTLE;
        g_path_cq8[zm] = aux_cq8(&s_aux[zm]);
        return;
    case HP_SETTLE:
        if (s_settled[zm]) s_state = MS_RUN;
        return;
    }
}

static void stop_begin(bool off)
{
    s_stop_off = off;
    s_stop_from = s_state;
    if (s_state == MS_ALARM) {
        post(EV_FLUSH, -1, 0);
        return;
    }
    if (s_state == MS_HOME) {
        for (int m = 0; m < N_MOTORS; m++) {
            if (s_aux[m].active) { aux_halt(&s_aux[m]); snap(m); }
            s_cap[m] = 0;
            s_fe_off[m] = false;
        }
    }
    for (int m = 0; m < N_MOTORS; m++) aux_stop(&s_aux[m]);
    s_state = MS_STOP;
    s_sp = SP_DECEL;
}

static void stop_step(void)
{
    switch (s_sp) {
    case SP_DECEL: {
        bool moving = false;
        if (interp_busy()) {
            ip_state_t ip = interp_tick(g_path_cq8, true, true);
            if (ip == IP_RUN) moving = true;
        }
        for (int m = 0; m < N_MOTORS; m++) {
            if (s_aux[m].active) {
                if (aux_step(&s_aux[m])) moving = true;
                g_path_cq8[m] = aux_cq8(&s_aux[m]);
            }
        }
        if (moving) return;
        interp_abandon();
        r_flush_done = 0;
        s_sp = SP_FLUSH;
        post(EV_FLUSH, -1, 0);
        return;
    }
    case SP_FLUSH:
        if (!r_flush_done) return;
        r_flush_done = 0;
        s_hmask = 0;
        for (int m = M_ZA; m <= M_ZB; m++) {
            if (!enabled(m) || g_path_cq8[m] >= g_origin_cq8[m]) continue;
            aux_start(&s_aux[m], g_path_cq8[m], g_origin_cq8[m], cps(m, SETM(S_RATE_X, m)), cps2(m, SETM(S_ACC_X, m)));
            s_hmask |= (uint8_t)(1u << m);
        }
        s_sp = SP_LIFT;
        return;
    case SP_LIFT:
        if (!moves_step()) return;
        s_sync = true;
        if (s_stop_off) {
            s_state = MS_OFF;
            post(EV_POWER_OFF, -1, 0);
        } else {
            s_state = MS_IDLE;
            post(EV_STOPPED, -1, 0);
        }
        return;
    }
}

/* ------------------------------------------------------------------ */
/* Tick                                                                */
/* ------------------------------------------------------------------ */

static void take_requests(void)
{
    if (r_reset) {
        bool off = r_reset_off;
        r_reset = 0;
        r_reset_off = 0;
        r_hold = r_resume = r_home = r_mat = r_ol = 0;
        if (s_state != MS_STOP && s_state != MS_OFF && s_state != MS_FROZEN) stop_begin(off);
        else if (s_state == MS_STOP && off) s_stop_off = true;
    }
    if (r_hold) {
        r_hold = 0;
        if (s_state == MS_RUN || (s_state == MS_IDLE && (interp_busy() || plan_count() > 0))) { s_state = MS_HOLD; s_hp = HP_DECEL; }
    }
    if (r_resume) {
        r_resume = 0;
        if (s_state == MS_HOLD && s_hp == HP_DONE) {
            int zm = zmotor();
            if (s_lifted) {
                aux_start(&s_aux[zm], g_path_cq8[zm], s_held_z, cps(zm, SETM(S_RATE_X, zm)), cps2(zm, SETM(S_ACC_X, zm)));
                s_hp = HP_LOWER;
            } else {
                s_state = MS_RUN;
            }
        }
    }
    if (r_home) {
        r_home = 0;
        if (s_state == MS_IDLE || s_state == MS_ALARM) {
            s_alarm = 0;
            for (int m = 0; m < N_MOTORS; m++) { snap(m); servo_reset(&s_sv[m]); }
            s_state = MS_HOME;
            home_phase(H_Z_SEEK);
        }
    }
    if (r_mat) {
        r_mat = 0;
        if (s_state == MS_IDLE && enabled(M_Y)) {
            int32_t to;
            s_loading = !s_mat_loaded;
            if (s_loading) to = g_path_cq8[M_Y] + mm_cq8(M_Y, g_set[S_LOAD_MM]);
            else to = g_origin_cq8[M_Y] - mm_cq8(M_Y, g_set[S_UNLOAD_MM]);
            aux_start(&s_aux[M_Y], g_path_cq8[M_Y], to, cps(M_Y, g_set[S_LOAD_FEED]), cps2(M_Y, g_set[S_ACC_Y]));
            s_state = MS_LOAD;
        }
    }
    if (r_ol) {
        r_ol = 0;
        if (s_state == MS_IDLE) {
            s_ol_motor = r_ol_motor;
            s_ol_duty = r_ol_duty;
            s_ol_left = r_ol_ticks;
            s_ol_start = s_ol_motor < N_MOTORS ? g_act_cq8[s_ol_motor] : g_enc[2].count * 256;
            s_state = MS_OPENLOOP;
        }
    }
    if (r_unlock) {
        r_unlock = 0;
        if (s_state == MS_ALARM) {
            for (int m = 0; m < N_MOTORS; m++) { snap(m); servo_reset(&s_sv[m]); }
            s_alarm = 0;
            s_state = MS_IDLE;
            s_sync = true;
        }
    }
    if (r_freeze) {
        r_freeze = 0;
        if (s_state == MS_IDLE && !interp_busy() && plan_count() == 0) s_state = MS_FROZEN;
    }
    if (r_thaw) {
        r_thaw = 0;
        if (s_state == MS_FROZEN) {
            for (int m = 0; m < N_MOTORS; m++) servo_reset(&s_sv[m]);
            s_state = MS_IDLE;
        }
    }
}

void mach_tick(void)
{
    s_ticks++;
    for (int m = 0; m < N_MOTORS; m++) {
        s_act_prev[m] = g_act_cq8[m];
        g_act_cq8[m] = s_esign[m] * g_enc[s_ch[m]].count * 256;
        if (g_act_cq8[m] != s_act_prev[m]) s_still_ticks[m] = 0;
        else if (s_still_ticks[m] < 60000) s_still_ticks[m]++;
    }

    take_requests();

    /* every 20 ms: has each motor moved, and are its encoder edges arriving cleanly? */
    uint32_t win = g_rate_hz / 50u;
    if (win == 0) win = 1;
    if (s_ticks % win == 0) {
        for (int m = 0; m < N_MOTORS; m++) {
            s_still[m] = abs_i32(g_act_cq8[m] - s_still_ref[m]) <= 2 * 256;
            s_still_ref[m] = g_act_cq8[m];
        }
    }
    if (s_ticks % (win * 5) == 0) {
        for (int m = 0; m < N_MOTORS; m++) {
            uint32_t inv = g_enc[s_ch[m]].invalid;
            uint32_t d = inv - s_enc_ref[m];
            s_enc_ref[m] = inv;
            /* more missed edges than $314 per second: the interrupt is losing them, and a servo
               that loses counts drives harder and loses more. Stop before it runs away. */
            if (s_enc_limit > 0 && enabled(m) && d * 10u > (uint32_t)s_enc_limit &&
                s_state != MS_ALARM && s_state != MS_OFF) {
                alarm(1, (int8_t)m, (int32_t)d, EV_ALARM_ENCODER);
            }
        }
    }

    int32_t prev[N_MOTORS];
    memcpy(prev, g_path_cq8, sizeof prev);

    switch (s_state) {
    case MS_IDLE:
        if (plan_count() == 0 && !interp_busy()) break;
        s_state = MS_RUN;
        /* fall through */
    case MS_RUN: {
        /* A pen or blade going down has met the material when its holder is well behind the
           setpoint and has not moved for 8 ms: end that Z move there rather than spend the
           rest of it pushing in place (the pen would sit on the paper and bleed). */
        plan_block_t *b = plan_current();
        if (b && (b->flags & BLK_ZONLY) && b->delta_cq8[AX_Z] < 0) {
            int zm = b->zmotor;
            if (s_sv[zm].e < -s_stall_q8[zm] / 2 && s_still_ticks[zm] * 1000u >= 8u * g_rate_hz)
                interp_cut_zonly_down(g_path_cq8);
        }
        ip_state_t ip = interp_tick(g_path_cq8, false, s_settled[zmotor()]);
        if (ip == IP_IDLE && plan_count() == 0) s_state = MS_IDLE;
        break;
    }
    case MS_HOLD: hold_step(); break;
    case MS_HOME: home_step(); break;
    case MS_STOP: stop_step(); break;
    case MS_LOAD:
        if (!aux_step(&s_aux[M_Y])) {
            if (s_loading) g_origin_cq8[M_Y] = aux_cq8(&s_aux[M_Y]);
            s_mat_loaded = s_loading;
            s_state = MS_IDLE;
            s_sync = true;
            post(EV_LOADED, -1, s_loading);
        }
        g_path_cq8[M_Y] = aux_cq8(&s_aux[M_Y]);
        break;
    case MS_OPENLOOP:
        if (s_ol_left > 0) { s_ol_left--; break; }
        {
            int32_t now = s_ol_motor < N_MOTORS ? g_act_cq8[s_ol_motor] : g_enc[2].count * 256;
            post(EV_OPENLOOP, (int8_t)s_ol_motor, (now - s_ol_start) / 256);
            if (s_ol_motor < N_MOTORS) { snap(s_ol_motor); servo_reset(&s_sv[s_ol_motor]); }
            s_state = MS_IDLE;
            s_sync = true;
        }
        break;
    case MS_ALARM:
    case MS_FROZEN:
    case MS_OFF:
        break;
    }

    bool braked = s_state == MS_ALARM || s_state == MS_FROZEN || s_state == MS_OFF;
    uint16_t moving = 0;
    for (int m = 0; m < N_MOTORS; m++) {
        int32_t vel = g_path_cq8[m] - prev[m];
        if (vel) moving |= (uint16_t)(1u << m);
        int32_t off0 = s_off[m];
        s_off[m] = backlash_update(&s_bl[m], vel);
        int32_t sp = g_path_cq8[m] + s_off[m];
        int32_t u = 0;

        if (s_state == MS_OPENLOOP && m == s_ol_motor) {
            u = s_ol_duty;
            s_out[m] = u;
            hal_motor_output(m, u * s_dsign[m], true);
            continue;
        }
        if (braked || !enabled(m)) {
            servo_reset(&s_sv[m]);
            s_sv[m].e = sp - g_act_cq8[m];
            s_out[m] = 0;
            s_settled[m] = true;
            s_settle_cnt[m] = 0;
            s_fe_cnt[m] = 0;
            hal_motor_output(m, 0, braked && enabled(m));
            continue;
        }

        u = servo_update(&s_sv[m], sp, vel + (s_off[m] - off0), g_act_cq8[m], s_cap[m]);
        s_out[m] = u;
        int32_t e = s_sv[m].e;

        /* following error: X and Y either way; a holder only when it can't get up */
        if (!s_fe_off[m]) {
            bool press = s_sv[m].g.press_dir < 0;
            bool bad = press ? e > s_fe_q8[m] : abs_i32(e) > s_fe_q8[m];
            s_fe_cnt[m] = bad ? s_fe_cnt[m] + 1 : 0;
            if (s_fe_cnt[m] >= s_fe_ticks && s_state != MS_ALARM) {
                hal_motor_output(m, 0, true);
                alarm(1, (int8_t)m, (int32_t)((int64_t)e * 125000 / ((int64_t)cpm_milli(m) * 32)), EV_ALARM_FOLLOWING);
                continue;
            }
        }

        /* settled: at rest and on target, or resting (inside the deadband, or let go: the
           loop has stopped pushing), or (a holder) pressing on the material and still */
        bool ok = false;
        if (vel == 0) {
            if (abs_i32(e) <= s_settle_q8 || servo_resting(&s_sv[m])) ok = true;
            else if (s_sv[m].g.press_dir < 0 && e < 0 && g_act_cq8[m] == s_act_prev[m]) ok = true;
        }
        s_settle_cnt[m] = ok ? s_settle_cnt[m] + 1 : 0;
        s_settled[m] = s_settle_cnt[m] >= s_settle_ticks;

        hal_motor_output(m, u * s_dsign[m], true);
    }
    if (scope_running()) {
        int32_t e[N_MOTORS];
        uint16_t fl = (uint16_t)(moving | ((uint16_t)s_state << 12));
        for (int m = 0; m < N_MOTORS; m++) {
            e[m] = s_sv[m].e;
            if (s_sv[m].in_db) fl |= (uint16_t)(1u << (4 + m));
            if (s_sv[m].let_go) fl |= (uint16_t)(1u << (8 + m));
        }
        scope_tick(e, s_out, fl);
    }
    /* The accessory gear is not servoed yet: driven only by the open-loop test. */
    if (s_state == MS_OPENLOOP && s_ol_motor == 4) hal_motor_output(4, s_ol_duty, true);
    else hal_motor_output(4, 0, false);
}

/* ------------------------------------------------------------------ */
/* Main-loop side                                                      */
/* ------------------------------------------------------------------ */

void mach_apply_settings(void)
{
    uint32_t irq = hal_irq_save();
    uint8_t was = s_enable;
    s_enable = (uint8_t)g_set[S_ENABLE];
    s_settle_q8 = g_set[S_SETTLE_WIN] * 256;
    s_settle_ticks = (uint32_t)g_set[S_SETTLE_MS] * g_rate_hz / 1000u;
    s_fe_ticks = (uint32_t)g_set[S_FERR_MS] * g_rate_hz / 1000u;
    if (s_fe_ticks < 1) s_fe_ticks = 1;
    g_enc_guess = g_set[S_ENC_GUESS] != 0;
    s_enc_limit = g_set[S_ENC_LIMIT];
    for (int m = 0; m < N_MOTORS; m++) {
        int pol = SETM(S_POL_X, m);
        s_dsign[m] = (pol & 1) ? -1 : 1;
        s_esign[m] = (pol & 2) ? -1 : 1;
        s_ch[m] = (uint8_t)SETM(S_ENC_X, m);
        servo_gains_from_settings(&s_sv[m].g, m, g_rate_hz);
        s_fe_q8[m] = mm_cq8(m, SETM(S_FERR_X, m));
        s_stall_q8[m] = mm_cq8(m, g_set[S_STALL_MM]);
        int32_t play = mm_cq8(m, SETM(S_BL_X, m));
        int32_t step = (int32_t)(((int64_t)g_set[S_BL_SPEED] * cpm_milli(m) * 256 / 1000) / (int64_t)g_rate_hz);
        backlash_config(&s_bl[m], play, step);
        g_act_cq8[m] = s_esign[m] * g_enc[s_ch[m]].count * 256;
        s_enc_ref[m] = g_enc[s_ch[m]].invalid;
        /* a motor just switched on starts where it is, never with a jump */
        if (((s_enable >> m) & 1u) && !((was >> m) & 1u)) {
            snap(m);
            servo_reset(&s_sv[m]);
            s_sync = true;
        }
    }
    hal_irq_restore(irq);
}

void mach_init(void)
{
    s_state = MS_IDLE;
    s_holder = 0;
    s_mat_loaded = false;
    s_alarm = 0;
    s_ticks = 0;
    s_enable = 0;
    g_rate_hz = (uint32_t)g_set[S_RATE_HZ];
    interp_init();
    memset(s_aux, 0, sizeof s_aux);
    memset(s_bl, 0, sizeof s_bl);
    memset(s_off, 0, sizeof s_off);
    memset(s_homed, 0, sizeof s_homed);
    memset(s_cap, 0, sizeof s_cap);
    memset(s_fe_off, 0, sizeof s_fe_off);
    r_hold = r_resume = r_reset = r_reset_off = r_home = r_mat = r_ol = r_unlock = r_freeze = r_thaw = r_flush_done = 0;
    s_ev_head = s_ev_tail = 0;
    mach_apply_settings();
    for (int m = 0; m < N_MOTORS; m++) {
        g_act_cq8[m] = s_esign[m] * g_enc[s_ch[m]].count * 256;
        s_act_prev[m] = g_act_cq8[m];
        g_path_cq8[m] = g_act_cq8[m];
        g_origin_cq8[m] = g_act_cq8[m];      /* everything reads 0 at power-on */
        servo_reset(&s_sv[m]);
        s_settled[m] = true;
        s_settle_cnt[m] = s_settle_ticks;
    }
    s_sync = true;
}

void mach_hold(void) { r_hold = 1; }
void mach_resume(void) { r_resume = 1; }
void mach_reset(bool then_power_off) { r_reset_off = then_power_off; r_reset = 1; }
void mach_flush_done(void) { r_flush_done = 1; }

bool mach_home(void)
{
    if (s_state != MS_IDLE && s_state != MS_ALARM) return false;
    r_home = 1;
    return true;
}

bool mach_mat(void)
{
    if (s_state != MS_IDLE || !enabled(M_Y)) return false;
    r_mat = 1;
    return true;
}

bool mach_openloop(int motor, int32_t duty_pct_milli, uint32_t ms)
{
    if (s_state != MS_IDLE || motor < 0 || motor > 4) return false;
    r_ol_motor = motor;
    r_ol_duty = pct_to_duty(duty_pct_milli);
    r_ol_ticks = ms * g_rate_hz / 1000u;
    r_ol = 1;
    return true;
}

bool mach_unlock(void)
{
    if (s_state != MS_ALARM) return false;
    r_unlock = 1;
    return true;
}

bool mach_freeze(void)
{
    if (s_state == MS_FROZEN) return true;
    r_freeze = 1;
    return false;
}

void mach_thaw(void) { r_thaw = 1; }

void mach_set_holder(uint8_t holder) { s_holder = holder ? 1 : 0; s_sync = true; }

mstate_t mach_state(void) { return s_state; }
bool mach_request_pending(void) { return r_home || r_mat || r_ol || r_unlock || r_freeze || r_thaw || r_reset; }
uint8_t mach_holder(void) { return s_holder; }
bool mach_homed(int motor) { return s_homed[motor]; }
bool mach_mat_loaded(void) { return s_mat_loaded; }
int mach_alarm_code(void) { return s_alarm; }
uint32_t mach_ticks(void) { return s_ticks; }

static bool all_settled(void)
{
    for (int m = 0; m < N_MOTORS; m++) if (!s_settled[m]) return false;
    return true;
}

bool mach_idle(void)
{
    return s_state == MS_IDLE && plan_count() == 0 && !interp_busy() && all_settled() && !r_home && !r_mat && !r_ol;
}

bool mach_quiet(void)
{
    mstate_t s = s_state;
    return (s == MS_IDLE || s == MS_RUN) && plan_count() == 0 && !interp_busy() && !r_home && !r_mat && !r_ol;
}

bool mach_motion_allowed(void)
{
    mstate_t s = s_state;
    return s == MS_IDLE || s == MS_RUN || s == MS_HOLD;
}

const char *mach_state_name(void)
{
    switch (s_state) {
    case MS_IDLE: return mach_idle() ? "Idle" : "Run";
    case MS_RUN: return "Run";
    case MS_HOLD: return s_hp == HP_DONE ? "Hold:0" : (s_hp == HP_LOWER || s_hp == HP_SETTLE) ? "Run" : "Hold:1";
    case MS_HOME: return "Home";
    case MS_ALARM: return "Alarm";
    case MS_LOAD: return "";          /* as CutcutGo reported mat loading; Vitro Studio reads it as busy */
    case MS_STOP: return "Run";
    case MS_OPENLOOP: return "Run";
    case MS_FROZEN: return "Idle";
    case MS_OFF: return "Sleep";
    }
    return "Idle";
}

bool mach_take_sync(int32_t path_cq8[N_MOTORS], int32_t pos_um[N_AXES])
{
    if (!s_sync) return false;
    uint32_t irq = hal_irq_save();
    s_sync = false;
    memcpy(path_cq8, g_path_cq8, sizeof g_path_cq8);
    hal_irq_restore(irq);
    pos_um[AX_X] = cq8_to_um(M_X, path_cq8[M_X]);
    pos_um[AX_Y] = cq8_to_um(M_Y, path_cq8[M_Y]);
    pos_um[AX_Z] = cq8_to_um(zmotor(), path_cq8[zmotor()]);
    return true;
}

void mach_position_um(int32_t out[N_AXES])
{
    out[AX_X] = cq8_to_um(M_X, g_act_cq8[M_X] - s_off[M_X]);
    out[AX_Y] = cq8_to_um(M_Y, g_act_cq8[M_Y] - s_off[M_Y]);
    int zm = zmotor();
    out[AX_Z] = cq8_to_um(zm, g_act_cq8[zm] - s_off[zm]);
}

void mach_errors_um(int32_t out[N_MOTORS])
{
    for (int m = 0; m < N_MOTORS; m++)
        out[m] = (int32_t)div_round_i64((int64_t)s_sv[m].e * 125000, (int64_t)cpm_milli(m) * 32);
}

void mach_outputs(int32_t out[N_MOTORS]) { memcpy(out, s_out, sizeof s_out); }

uint32_t mach_speed_ums(void) { return s_state == MS_RUN ? interp_speed_ums() : 0; }
