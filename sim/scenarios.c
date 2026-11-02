/*
 * Simulation scenarios: the firmware core against the plant model, driven by
 * G-code lines over the link as Vitro Studio sends them, measured on the load
 * (pen tip) side, which is what ends up on paper.
 *
 *   build/scenarios
 *
 * Every number here depends on the plant's guessed parameters (sim/plant.c).
 * They show how the control behaves and compare designs; they are not
 * measurements of the real machine.
 */
#include "harness.h"
#include "simhal.h"
#include "../core/settings.h"
#include "../core/machine.h"
#include "../core/planner.h"
#include "../core/encoder.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---------- trace recording ---------- */

#define MAXPTS 400000
static double tx[MAXPTS], ty[MAXPTS];
static int npts;
static bool rec;
static double fe_peak[4];
static double hx0, hy0;          /* plant load at machine X0 Y0 */

static void hook(void *ctx)
{
    (void)ctx;
    if (rec && npts < MAXPTS) { tx[npts] = g_h.plant.ax[0].xl; ty[npts] = g_h.plant.ax[1].xl; npts++; }
    int32_t e[4];
    mach_errors_um(e);
    for (int m = 0; m < 4; m++) if (fabs(e[m] / 1000.0) > fe_peak[m]) fe_peak[m] = fabs(e[m] / 1000.0);
}

static void reset_peaks(void) { for (int m = 0; m < 4; m++) fe_peak[m] = 0; }

static void cmd(const char *fmt, ...)
{
    char line[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    int r = sim_cmd(line, 60000);
    if (r) printf("    (line %s answered %d)\n", line, r);
}

static void setup(const plant_t *p, double bx, double by)
{
    sim_setup(p);
    g_h.on_tick = hook;
    g_set[S_BL_X] = (int32_t)lround(bx * 1000);
    g_set[S_BL_Y] = (int32_t)lround(by * 1000);
    mach_apply_settings();
    cmd("$H");
    sim_wait_idle(5000);
    /* where the machine's 0,0 is on the plant, without the play: measured by moving there both ways */
    hx0 = g_h.plant.ax[0].xl;
    hy0 = g_h.plant.ax[1].xl;
    cmd("G21");
    cmd("G90");
}

/* distance from point to segment */
static double seg_dist(double px, double py, double ax, double ay, double bx, double by)
{
    double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    double qx = ax + t * dx - px, qy = ay + t * dy - py;
    return sqrt(qx * qx + qy * qy);
}

typedef struct { double close, dev, rms, seconds, vmin_frac; } shape_t;

static double vc_rate(void) { return (double)g_rate_hz; }

/* Draw a closed polyline with the pen down; measure on the load side. */
static shape_t draw(const double *px, const double *py, int n, double feed)
{
    shape_t r;
    memset(&r, 0, sizeof r);
    cmd("G01X%.3fY%.3fF%.0f", px[0], py[0], feed);
    cmd("G01Z-8.500F1500");
    sim_wait_idle(5000);
    npts = 0;
    rec = true;
    uint64_t t0 = g_h.us;
    for (int i = 1; i < n; i++) cmd("G01X%.3fY%.3fF%.0f", px[i], py[i], feed);
    sim_wait_idle(60000);
    rec = false;
    r.seconds = (g_h.us - t0) / 1e6;
    cmd("G01Z-6.500F1500");

    /* the drawn line's start and end, where the pen really was */
    r.close = hypot(tx[npts - 1] - tx[0], ty[npts - 1] - ty[0]);
    /* shape error against the ideal, after removing the overall offset (the pen's own zero) */
    double ox = tx[0] - px[0], oy = ty[0] - py[0];
    double sum = 0;
    for (int k = 0; k < npts; k++) {
        double best = 1e9;
        for (int i = 0; i + 1 < n; i++) {
            double d = seg_dist(tx[k] - ox, ty[k] - oy, px[i], py[i], px[i + 1], py[i + 1]);
            if (d < best) best = d;
        }
        if (best > r.dev) r.dev = best;
        sum += best * best;
    }
    r.rms = sqrt(sum / npts);
    /* slowest speed along the middle of the drawing, as a share of the feed */
    double vmin = 1e9;
    int lo = npts / 10, hi = npts - npts / 10;
    for (int k = lo + 1; k < hi; k++) {
        double v = hypot(tx[k] - tx[k - 1], ty[k] - ty[k - 1]) * vc_rate();
        if (v < vmin) vmin = v;
    }
    r.vmin_frac = vmin / (feed / 60.0);
    return r;
}


/* CutcutGo's own timing (Vitro Studio's cricutMoveMs): whole-millisecond step delays, one axis at a time per step. */
static double cutcutgo_ms(const double *px, const double *py, int n, double feed)
{
    double f = feed < 1500 ? 1500 : feed > 5000 ? 5000 : feed;
    double sx = 60000.0 / (ceil(60000.0 / (f * 11.76) - 1e-9) * 11.76);
    double sy = 60000.0 / (ceil(60000.0 / (f * 29.14) - 1e-9) * 29.14);
    double ms = 0;
    for (int i = 1; i < n; i++) {
        double a = fabs(px[i] - px[i - 1]) / sx, b = fabs(py[i] - py[i - 1]) / sy;
        ms += 60000.0 * (a > b ? a : b);
    }
    return ms;
}

static int square(double *px, double *py, double x0, double y0, double s, bool cw)
{
    double X[5] = {x0, x0 + s, x0 + s, x0, x0}, Y[5] = {y0, y0, y0 + s, y0 + s, y0};
    for (int i = 0; i < 5; i++) { px[i] = X[cw ? i : 4 - i]; py[i] = Y[cw ? i : 4 - i]; }
    return 5;
}

static int circle(double *px, double *py, double cx, double cy, double rr, double tol, bool cw)
{
    int n = (int)ceil(M_PI / acos(1 - tol / rr));
    for (int i = 0; i <= n; i++) {
        double a = 2 * M_PI * i / n * (cw ? -1 : 1);
        px[i] = cx + rr * cos(a);
        py[i] = cy + rr * sin(a);
    }
    return n + 1;
}

static plant_t mismatched(void)
{
    plant_t p;
    plant_default(&p);
    for (int m = 0; m < 4; m++) {
        p.ax[m].c.v0 *= 0.7;          /* motors 30 % weaker than modelled */
        p.ax[m].c.tau *= 1.5;         /* 50 % more inertia */
        p.ax[m].c.coulomb *= 2.0;     /* twice the friction */
    }
    return p;
}

int main(void)
{
    static double px[4096], py[4096];
    plant_t def;
    plant_default(&def);

    printf("Plant: X backlash %.2f mm, Y %.2f mm, holders %.2f mm; Coulomb friction X %.0f%%, Y %.0f%% of stall.\n",
           def.ax[0].c.backlash, def.ax[1].c.backlash, def.ax[2].c.backlash, def.ax[0].c.coulomb * 100, def.ax[1].c.coulomb * 100);
    printf("Control rate %d Hz. Measured on the load (pen tip) side.\n\n", g_setting_info[S_RATE_HZ].def);

    /* ---------- 1. 100 mm square ---------- */
    printf("1. 100 mm square, pen down, F3000 (50 mm/s)\n");
    printf("   %-28s %10s %10s %10s %8s\n", "", "closing", "max dev", "rms dev", "time");
    for (int comp = 0; comp <= 1; comp++) {
        for (int cw = 1; cw >= 0; cw--) {
            setup(&def, comp ? 0.15 : 0, comp ? 0.08 : 0);
            int n = square(px, py, 50, 50, 100, cw);
            shape_t r = draw(px, py, n, 3000);
            printf("   %-28s %7.3f mm %7.3f mm %7.3f mm %6.2f s\n",
                   comp ? (cw ? "compensated, clockwise" : "compensated, anticlockwise") : (cw ? "no compensation, clockwise" : "no compensation, anticlockwise"),
                   r.close, r.dev, r.rms, r.seconds);
        }
    }
    {
        int n = square(px, py, 50, 50, 100, true);
        printf("   CutcutGo timing model for the same square: %.2f s (its own lower bound)\n\n", cutcutgo_ms(px, py, n, 3000) / 1000);
    }

    /* ---------- 2. circle ---------- */
    printf("2. Circle, radius 50 mm, 0.05 mm chords (as Vitro Studio simplifies), pen down, F3000\n");
    for (int comp = 0; comp <= 1; comp++) {
        setup(&def, comp ? 0.15 : 0, comp ? 0.08 : 0);
        int n = circle(px, py, 120, 120, 50, 0.05, false);
        shape_t r = draw(px, py, n, 3000);
        printf("   %-16s %d points: closing %.3f mm, max radial dev %.3f mm, rms %.3f mm, %.2f s, slowest %.0f%% of feed\n",
               comp ? "compensated" : "no compensation", n, r.close, r.dev, r.rms, r.seconds, r.vmin_frac * 100);
        if (comp) printf("   CutcutGo timing model: %.2f s, stopping at each of the %d points\n\n", cutcutgo_ms(px, py, n, 3000) / 1000, n);
    }

    /* ---------- 3. long diagonal ---------- */
    printf("3. Long diagonal, X 0 -> 250, Y 0 -> 400 mm, F5000 asked (Y-limited to its $111)\n");
    {
        setup(&def, 0.15, 0.08);
        cmd("G01X10.000Y10.000F3000");
        sim_wait_idle(5000);
        reset_peaks();
        npts = 0;
        rec = true;
        uint64_t t0 = g_h.us;
        cmd("G01X260.000Y410.000F5000");
        sim_wait_idle(60000);
        rec = false;
        double secs = (g_h.us - t0) / 1e6;
        /* cross-track against the straight line through the first and last points */
        double ax = tx[0], ay = ty[0], bx = tx[npts - 1], by = ty[npts - 1];
        double dmax = 0;
        for (int k = 0; k < npts; k++) {
            double d = seg_dist(tx[k], ty[k], ax, ay, bx, by);
            if (d > dmax) dmax = d;
        }
        /* speed ripple through the cruise (middle 60 %) */
        double sum = 0, sum2 = 0;
        int c = 0;
        for (int k = npts / 5 + 1; k < npts - npts / 5; k++) {
            double v = hypot(tx[k] - tx[k - 1], ty[k] - ty[k - 1]) * 1000.0;
            sum += v; sum2 += v * v; c++;
        }
        double mean = sum / c, sd = sqrt(sum2 / c - mean * mean);
        printf("   %.2f s; peak following error X %.3f mm, Y %.3f mm; max cross-track %.3f mm;\n"
               "   cruise speed %.1f mm/s, ripple %.2f mm/s (%.2f%%) per 1 ms sample\n\n",
               secs, fe_peak[0], fe_peak[1], dmax, mean, sd, 100 * sd / mean);
    }

    /* ---------- 4. hold and resume ---------- */
    printf("4. Feed hold mid-move and resume (same diagonal, '!' after 1.5 s, '~' 1 s later)\n");
    {
        setup(&def, 0.15, 0.08);
        g_set[S_HOLD_LIFT] = 0;
        cmd("G01X260.000Y410.000F5000");
        sim_run_ms(1500);
        double x0 = sim_load(0), y0 = sim_load(1);
        double v0 = mach_speed_ums() / 1000.0;
        uint64_t t0 = g_h.us;
        sim_send("!");
        while (!strstr(sim_status(), "Hold:0") && g_h.us - t0 < 3000000) {}
        double ts = (g_h.us - t0) / 1e3;
        double dist = hypot(sim_load(0) - x0, sim_load(1) - y0);
        /* path accel on this diagonal: Y's limit over its share of the path */
        double ang = atan2(400, 250), apath = g_set[S_ACC_Y] / sin(ang);
        if (g_set[S_ACC_X] / cos(ang) < apath) apath = g_set[S_ACC_X] / cos(ang);
        printf("   speed %.1f mm/s when held; stopped in %.0f ms over %.2f mm (v^2/2a = %.2f mm at %.0f mm/s^2)\n",
               v0, ts, dist, v0 * v0 / (2 * apath), apath);
        sim_run_ms(1000);
        double drift = hypot(sim_load(0) - x0, sim_load(1) - y0) - dist;
        sim_send("~");
        sim_wait_idle(60000);
        const char *s = sim_status();
        const char *mp = strstr(s, "MPos:");
        double fx = atof(mp + 5), fy = atof(strchr(mp, ',') + 1);
        printf("   drift while held %.4f mm; after resume, end at X%.3f Y%.3f (asked 260, 410)\n\n", fabs(drift), fx, fy);
    }

    /* ---------- 5. reset mid-move ---------- */
    printf("5. Ctrl-X (reset) mid-stroke with the pen pressing on the paper\n");
    {
        setup(&def, 0, 0);
        cmd("G01X20.000Y20.000F3000");
        cmd("G01Z-8.500F1500");
        for (int i = 0; i < 20; i++) cmd("G01X%d.000Y%d.000F4500", 30 + 10 * i, 20 + 15 * (i % 2));
        sim_run_ms(800);
        uint64_t t0 = g_h.us;
        double v0 = mach_speed_ums() / 1000.0;
        sim_send("\x18");
        int asked = 0, answered = 0;
        double t_stop = -1, t_up = -1, t_idle = -1;
        double lx = sim_load(0), ly = sim_load(1);
        while (g_h.us - t0 < 3000000) {
            size_t from = g_h.out_len;
            sim_send("?");
            asked++;
            sim_run_ms(5);
            const char *o = g_h.out + from;
            if (strchr(o, '<')) answered++;
            double moved = hypot(sim_load(0) - lx, sim_load(1) - ly);
            lx = sim_load(0); ly = sim_load(1);
            double t = (g_h.us - t0) / 1e3;
            if (t_stop < 0 && moved < 1e-4) t_stop = t;
            if (t_up < 0 && strstr(o, "MPos")) {
                const char *mp = strstr(o, "MPos:");
                double z = atof(strchr(strchr(mp, ',') + 1, ',') + 1);
                if (z > -0.05) t_up = t;
            }
            if (t_idle < 0 && strstr(o, "<Idle")) { t_idle = t; break; }
        }
        printf("   moving at %.1f mm/s; XY stopped after %.0f ms, pen up (Z0) after %.0f ms, Idle after %.0f ms\n",
               v0, t_stop, t_up, t_idle);
        printf("   status requests answered while stopping: %d of %d; planner after: %d blocks; alarms: %s\n",
               answered, asked, plan_count(), strstr(g_h.out, "ALARM") ? "yes" : "none");
        int r = sim_cmd("G01X5.000Y5.000F3000", 500);
        printf("   next command after the reset answered: %s\n\n", r == 0 ? "ok" : "no");
    }

    /* ---------- 6. homing by stall ---------- */
    printf("6. Homing by stall ($H) from 10 random positions\n");
    {
        double xs[10], za[10], zb[10], secs = 0;
        unsigned seed = 42;
        for (int k = 0; k < 10; k++) {
            plant_t p = def;
            seed = seed * 1103515245u + 12345u;
            double x = -55 + (seed >> 16) % 300;
            seed = seed * 1103515245u + 12345u;
            double z = -4 + ((seed >> 16) % 600) / 100.0;
            p.ax[0].xm = p.ax[0].xr = p.ax[0].xl = x;
            p.ax[2].xm = p.ax[2].xr = p.ax[2].xl = z;
            p.ax[3].xm = p.ax[3].xr = p.ax[3].xl = z / 2;
            sim_setup(&p);
            uint64_t t0 = g_h.us;
            if (sim_cmd("$H", 60000)) printf("   homing failed from X %.1f\n", x);
            secs += (g_h.us - t0) / 1e6;
            xs[k] = g_h.plant.ax[0].xl; za[k] = g_h.plant.ax[2].xl; zb[k] = g_h.plant.ax[3].xl;
        }
        double xl = 1e9, xh = -1e9, al = 1e9, ah = -1e9, bl = 1e9, bh = -1e9;
        for (int k = 0; k < 10; k++) {
            xl = fmin(xl, xs[k]); xh = fmax(xh, xs[k]);
            al = fmin(al, za[k]); ah = fmax(ah, za[k]);
            bl = fmin(bl, zb[k]); bh = fmax(bh, zb[k]);
        }
        printf("   X zero spread %.4f mm, holder A %.4f mm, holder B %.4f mm; average %.1f s per homing\n\n",
               xh - xl, ah - al, bh - bl, secs / 10);
    }

    /* ---------- 7. mat slip ---------- */
    printf("7. The same square with the mat slipping 0.5 %% under the rollers (not corrected: the encoder can't see it)\n");
    {
        plant_t p = def;
        p.ax[1].c.slip = 0.005;
        setup(&p, 0.15, 0.08);
        int n = square(px, py, 50, 50, 100, true);
        shape_t r = draw(px, py, n, 3000);
        printf("   closing %.3f mm, max dev %.3f mm (0.5 %% of 100 mm is 0.5 mm per side)\n\n", r.close, r.dev);
    }

    /* ---------- 8. robustness ---------- */
    printf("8. Default gains on a plant unlike the model (motors 30%% weaker, 50%% more inertia, twice the friction)\n");
    {
        plant_t p = mismatched();
        setup(&p, 0.15, 0.08);
        reset_peaks();
        int n = circle(px, py, 120, 120, 50, 0.05, false);
        shape_t r = draw(px, py, n, 3000);
        printf("   circle: closing %.3f mm, max dev %.3f mm, peak following error X %.3f Y %.3f mm, alarms: %s\n\n",
               r.close, r.dev, fe_peak[0], fe_peak[1], strstr(g_h.out, "ALARM") ? "yes" : "none");
    }

    /* ---------- 9. missed encoder edges ---------- */
    printf("9. A late encoder interrupt (pins seen every 100 us), Y 300 mm at 75 mm/s\n");
    for (int variant = 0; variant < 3; variant++) {
        setup(&def, 0, 0);
        g_h.plant.dt = 100e-6;
        g_h.plant.sample_only = true;
        if (variant == 1) { g_set[S_ENC_LIMIT] = 0; }
        if (variant == 2) { g_set[S_ENC_LIMIT] = 0; g_set[S_ENC_GUESS] = 0; }
        mach_apply_settings();
        double y0 = sim_load(1);
        size_t mark = g_h.out_len;
        cmd("G01Y300.000F4500");
        sim_wait_idle(20000);
        sim_run_ms(200);
        const char *why = strstr(g_h.out + mark, "[MSG:");
        char msg[160] = "no alarm";
        if (why && strstr(g_h.out + mark, "ALARM")) {
            const char *e = strchr(why, ']');
            snprintf(msg, sizeof msg, "ALARM: %.*s", (int)(e ? e - why - 5 : 40), why + 5);
        }
        printf("   %-38s invalid %6u, travelled %7.2f mm of 300\n      %s\n",
               variant == 0 ? "defaults ($313=1 guess, $314=500 limit)" : variant == 1 ? "guessing, no limit ($314=0)" : "no guessing, no limit",
               (unsigned)g_enc[1].invalid, sim_load(1) - y0, msg);
    }

    sim_free();
    return 0;
}
