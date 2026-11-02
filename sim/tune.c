/*
 * Gain tuning against the plant model. For each motor, a coordinate search
 * over Kp, Kd and Ki (with feed-forward from the model) scoring:
 *   peak following error during a fast long move and back,
 *   overshoot and settle time after short moves,
 *   hunting at rest (output sign changes),
 * with an alarm or a missed target as a large penalty.
 *
 * The result only fits the model. Real gains must be found on the machine;
 * README.md says how.
 *
 *   build/tune            tune all four motors and print settings
 *   build/tune report     score the current defaults only
 */
#include "harness.h"
#include "simhal.h"
#include "../core/settings.h"
#include "../core/machine.h"
#include "../core/planner.h"
#include "../core/numfmt.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

typedef struct { double peak, overshoot, settle_ms, hunt, final_err; bool alarm; } score_t;

static int g_m;                 /* motor under test */
static double s_peak;
static int s_sign_changes, s_last_sign;
static bool s_watch_rest;

static void hook(void *ctx)
{
    (void)ctx;
    int32_t e[N_MOTORS], u[N_MOTORS];
    mach_errors_um(e);
    mach_outputs(u);
    double em = fabs(e[g_m] / 1000.0);
    if (em > s_peak) s_peak = em;
    if (s_watch_rest) {
        int sg = (u[g_m] > 0) - (u[g_m] < 0);
        if (sg != 0 && sg != s_last_sign) { s_sign_changes++; s_last_sign = sg; }
    }
}

static const char *axis_letter(int m) { return m == M_X ? "X" : m == M_Y ? "Y" : "Z"; }

static void set_gain(int base, int m, double v)
{
    g_set[base + m] = (int32_t)lround(v * 1000);
}

static double motion_feed(int m)
{
    return m == M_X ? 6000 : m == M_Y ? 6000 : m == M_ZA ? 3000 : 1500;
}

static score_t run_once(int m)
{
    score_t s;
    memset(&s, 0, sizeof s);
    char line[96];
    const char *ax = axis_letter(m);
    if (m == M_ZB) { if (sim_cmd("T1", 2000)) s.alarm = true; }
    double big = m == M_X ? 200 : m == M_Y ? 300 : 6;      /* Z: within the holder's free travel */
    double start = m >= M_ZA ? -0.5 : 0;

    g_h.on_tick = hook;
    s_peak = 0;
    snprintf(line, sizeof line, "G01%s%.3fF%.0f", ax, (m >= M_ZA ? -big : big), motion_feed(m));
    if (sim_cmd(line, 3000)) s.alarm = true;
    snprintf(line, sizeof line, "G01%s%.3fF%.0f", ax, start, motion_feed(m));
    if (sim_cmd(line, 3000)) s.alarm = true;
    if (!sim_wait_idle(20000)) s.alarm = true;
    s.peak = s_peak;

    /* short moves: overshoot and settle */
    double worst_settle = 0, worst_over = 0;
    for (int k = 0; k < 4; k++) {
        double d = (k & 1) ? -0.5 : 0.5;
        if (m >= M_ZA) d = -fabs(d) * (k + 1) / 2;
        snprintf(line, sizeof line, "G01%s%.3fF1500", ax, start + d);
        uint64_t t0 = g_h.us;
        if (sim_cmd(line, 2000)) s.alarm = true;
        double target_counts = 0;
        /* watch until idle, track overshoot past the target */
        double over = 0;
        int32_t tgt = um_to_cq8(m, (int32_t)lround((start + d) * 1000));
        int dir = d > 0 ? 1 : -1;
        bool idle = false;
        for (int t = 0; t < 3000 && !idle; t++) {
            sim_run_ms(1);
            double past = (double)(g_act_cq8[m] - tgt) * dir / 256.0;   /* counts past the target */
            if (past > over) over = past;
            idle = mach_idle();
        }
        (void)target_counts;
        if (!idle) s.alarm = true;
        double settle = (g_h.us - t0) / 1000.0;
        if (settle > worst_settle) worst_settle = settle;
        if (over > worst_over) worst_over = over;
    }
    s.settle_ms = worst_settle;
    s.overshoot = worst_over / (cpm_milli(m) / 1000.0);    /* mm */

    /* rest: hunting */
    s_watch_rest = true;
    s_sign_changes = 0;
    s_last_sign = 0;
    sim_run_ms(500);
    s_watch_rest = false;
    s.hunt = s_sign_changes;
    g_h.on_tick = 0;
    if (mach_state() == MS_ALARM) s.alarm = true;
    return s;
}

static double cost(const score_t *s)
{
    if (s->alarm) return 1e9;
    return s->peak * 10 + s->overshoot * 40 + s->settle_ms / 50.0 + s->hunt * 0.5;
}

/* fresh homed machine with settings applied */
static score_t evaluate(int m)
{
    int32_t keep[S_COUNT];
    memcpy(keep, g_set, sizeof keep);
    sim_setup(NULL);
    memcpy(g_set, keep, sizeof keep);
    g_set[S_ENABLE] = 15;
    mach_apply_settings();
    sim_cmd("$H", 30000);
    sim_wait_idle(2000);
    g_m = m;
    return run_once(m);
}

static void model_ff(int m)
{
    plant_t p;
    plant_default(&p);
    plant_cfg_t *c = &p.ax[m].c;
    double cpms = c->v0 * c->cpm / 1000.0;                /* counts per ms at full duty */
    set_gain(S_KFF_X, m, 100.0 / cpms * (1 + c->viscous));
    set_gain(S_KAFF_X, m, 100.0 * c->tau / c->v0 * 1e6 / c->cpm);
    set_gain(S_KFC_X, m, 100.0 * c->coulomb);
}

static void print_score(const char *tag, int m, const score_t *s)
{
    printf("%-8s motor %d  Kp %.3f Ki %.3f Kd %.3f  | peak %.3f mm  overshoot %.4f mm  settle %.0f ms  hunt %.0f  %s\n",
           tag, m, SETM(S_KP_X, m) / 1000.0, SETM(S_KI_X, m) / 1000.0, SETM(S_KD_X, m) / 1000.0,
           s->peak, s->overshoot, s->settle_ms, s->hunt, s->alarm ? "ALARM" : "");
}

int main(int argc, char **argv)
{
    bool report = argc > 1 && !strcmp(argv[1], "report");
    settings_defaults();
    for (int m = 0; m < N_MOTORS; m++) {
        if (report) {
            score_t s = evaluate(m);
            print_score("default", m, &s);
            continue;
        }
        model_ff(m);
        double kp = 1.0, ki = 10.0, kd = 5.0;
        set_gain(S_KP_X, m, kp); set_gain(S_KI_X, m, ki); set_gain(S_KD_X, m, kd);
        score_t best = evaluate(m);
        double bc = cost(&best);
        print_score("start", m, &best);
        double step[3] = {0.5, 0.5, 0.5};      /* multiplicative steps, log scale */
        for (int iter = 0; iter < 6; iter++) {
            for (int g = 0; g < 3; g++) {
                int base = g == 0 ? S_KP_X : g == 1 ? S_KI_X : S_KD_X;
                double cur = SETM(base, m) / 1000.0;
                for (int dir = -1; dir <= 1; dir += 2) {
                    double v = cur * exp(dir * step[g]);
                    set_gain(base, m, v);
                    score_t s = evaluate(m);
                    double c = cost(&s);
                    if (c < bc) { bc = c; best = s; cur = v; print_score("better", m, &s); break; }
                    set_gain(base, m, cur);
                }
                set_gain(base, m, cur);
            }
            for (int g = 0; g < 3; g++) step[g] *= 0.6;
        }
        print_score("best", m, &best);
    }
    if (!report) {
        printf("\nTuned settings (for the model only):\n");
        char buf[40];
        int ids[] = {S_KP_X, S_KI_X, S_KD_X, S_KFF_X, S_KAFF_X, S_KFC_X};
        for (unsigned k = 0; k < sizeof ids / sizeof ids[0]; k++)
            for (int m = 0; m < N_MOTORS; m++) { settings_format(buf, ids[k] + m); printf("%s\n", buf); }
    }
    sim_free();
    return 0;
}
