/*
 * The firmware as a host sees it, running against the plant model: the
 * commands Vitro Studio sends, the replies and status reports it parses, and
 * the things CutcutGo could not do (hold, reset, a true planner count, USB
 * that never stops answering).
 */
#define _POSIX_C_SOURCE 200809L
#include "test.h"
#include "../sim/harness.h"
#include "../sim/simhal.h"
#include "../core/machine.h"
#include "../core/settings.h"
#include "../core/planner.h"
#include "../core/encoder.h"
#include "../core/vc.h"
#include "../core/servo.h"
#include "../core/hal.h"
#include "../core/nvstore.h"
#include <regex.h>
#include <stdlib.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Vitro Studio's parseStatus (cricutLink.ts), as regular expressions. */
static int app_parse_status(const char *line, char *state, int *free_slots)
{
    regex_t re, bf;
    regmatch_t m[3];
    int ok = 0;
    regcomp(&re, "^<([A-Za-z]*)(:[0-9]+)?[|,]?(.*)>$", REG_EXTENDED);
    regcomp(&bf, "\\|Bf:([0-9]+),[0-9]+", REG_EXTENDED);
    if (regexec(&re, line, 3, m, 0) == 0) {
        int n = (int)(m[1].rm_eo - m[1].rm_so);
        memcpy(state, line + m[1].rm_so, (size_t)n);
        state[n] = 0;
        ok = 1;
        *free_slots = -1;
        if (regexec(&bf, line, 2, m, 0) == 0) *free_slots = atoi(line + m[1].rm_so);
    }
    regfree(&re);
    regfree(&bf);
    return ok;
}

static double mpos(const char *status, int axis)
{
    const char *p = strstr(status, "MPos:");
    if (!p) return NAN;
    p += 5;
    for (int a = 0; a < axis; a++) { p = strchr(p, ','); if (!p) return NAN; p++; }
    return atof(p);
}

/* The default plant without backlash, for tests about something else. */
static plant_t ideal(void)
{
    plant_t p;
    plant_default(&p);
    for (int m = 0; m < 4; m++) p.ax[m].c.backlash = 0;
    return p;
}

static void homed_machine(void)
{
    plant_t p = ideal();
    sim_setup(&p);
    CHECK_EQ(sim_cmd("$H", 20000), 0);
}

/* ------------------------------------------------------------------ */

static void proto_status_parses_as_the_app_expects(void)
{
    sim_setup(NULL);
    char state[16];
    int fr;
    const char *s = sim_status();
    CHECK(app_parse_status(s, state, &fr));
    CHECK_STR(state, "Idle");
    CHECK_EQ(fr, -1);                                   /* no Bf until $10=3 */
    CHECK_CONTAINS(s, "|MPos:0.000,0.000,0.000|");
    CHECK_EQ(sim_cmd("$10=3", 1000), 0);
    s = sim_status();
    CHECK(app_parse_status(s, state, &fr));
    CHECK_EQ(fr, 127);                                  /* the app counts 127 slots */
    CHECK_CONTAINS(s, "|Bf:127,");
    /* diagnostics only when asked: $10 bit 4 */
    CHECK(!strstr(s, "|Fe:"));
    CHECK_EQ(sim_cmd("$10=7", 1000), 0);
    s = sim_status();
    CHECK_CONTAINS(s, "|Fe:");
    CHECK_CONTAINS(s, "|Pw:");
    CHECK(app_parse_status(s, state, &fr));
    CHECK_EQ(fr, 127);
}

static void proto_lines_and_replies(void)
{
    sim_setup(NULL);
    sim_mark();
    sim_send("\n");                                     /* empty line: ok, as GRBL */
    CHECK(sim_wait_for("ok\r\n", 50));
    sim_mark();
    sim_send("G21\r\n");                                /* CR LF is one line: one ok */
    sim_run_ms(20);
    const char *o = sim_since_mark();
    CHECK_STR(o, "ok\r\n");
    CHECK_EQ(sim_cmd("g90 ; absolute", 100), 0);        /* lower case and comments */
    CHECK_EQ(sim_cmd("(only a comment)", 100), 0);
    CHECK_EQ(sim_cmd("G1X5", 100), 22);                 /* no feed yet */
    CHECK_EQ(sim_cmd("G2X1Y1I1", 100), 20);
    CHECK_EQ(sim_cmd("$999=1", 100), 3);
    CHECK_EQ(sim_cmd("$10=300", 100), 33);
    CHECK_EQ(sim_cmd("$BOGUS", 100), 3);
    CHECK_EQ(sim_cmd("T2", 100), 38);
    CHECK_EQ(sim_cmd("$G", 100), 0);
    CHECK_EQ(sim_cmd("$I", 100), 0);
    CHECK_EQ(sim_cmd("$$", 100), 0);
    o = g_h.out;
    CHECK_CONTAINS(o, "[GC:G1 G54 G17 G21 G90 G94 M5 M9 T0 F0 S0]");
    CHECK_CONTAINS(o, "[VER:1.1h.");
    CHECK_CONTAINS(o, "[OPT:,127,1023]");
    CHECK_CONTAINS(o, "$100=94.080");
    CHECK_CONTAINS(o, "$300=15");
}

/* A whole Cricut writer file, sent one line at a time as cricutLink.ts does. */
static void proto_app_job_runs(void)
{
    sim_setup(NULL);
    const char *job[] = {
        "G21", "G90", "T0", "$H", "$10=3",
        "G01X20.000F1500", "G01Y30.000F1500",
        "G01Z-8.500F1500",
        "G01X60.000Y30.000F2552", "G01X60.000Y70.000F2552", "G01X20.000Y70.000F2552", "G01X20.000Y30.000F2552",
        "G01Z-6.500F1500",
        "G01X80.000F2552", "G01Y40.000F2552",
        "G01Z-8.500F1500", "G01X90.000Y45.000F2552",
        "G01Z0F1500", "G01Y0F2552",
    };
    for (unsigned i = 0; i < sizeof job / sizeof job[0]; i++) {
        int r = sim_cmd(job[i], 20000);
        if (r) printf("  line %s -> %d\n", job[i], r);
        CHECK_EQ(r, 0);
    }
    CHECK(sim_wait_idle(20000));
    const char *s = sim_status();
    CHECK_NEAR(mpos(s, 0), 90.0, 0.02);
    CHECK_NEAR(mpos(s, 1), 0.0, 0.02);
    CHECK_NEAR(mpos(s, 2), 0.0, 0.02);
    CHECK_CONTAINS(s, "<Idle|");
    CHECK(!strstr(g_h.out, "ALARM"));
    CHECK(!strstr(g_h.out, "error"));
}

/* Hold, then queue: Bf counts what is really queued; resume runs it all. */
static void proto_planner_count_is_true(void)
{
    homed_machine();
    CHECK_EQ(sim_cmd("$10=3", 100), 0);
    /* a feed hold with nothing moving is ignored, as in GRBL: hold during a slow move */
    CHECK_EQ(sim_cmd("G01X40.000F600", 100), 0);
    sim_run_ms(100);
    sim_send("!");
    sim_run_ms(200);
    char line[64];
    for (int i = 1; i <= 30; i++) {
        snprintf(line, sizeof line, "G01X%d.000Y%d.000F3000", 40 - i, (i % 2) * 2);
        CHECK_EQ(sim_cmd(line, 100), 0);
    }
    char state[16];
    int fr;
    const char *s = sim_status();
    CHECK(app_parse_status(s, state, &fr));
    CHECK_STR(state, "Hold");
    CHECK_CONTAINS(s, "<Hold:0|");
    CHECK_EQ(fr, 127 - 31);                              /* 30 queued and the held one */
    sim_send("~");
    CHECK(sim_wait_idle(10000));
    s = sim_status();
    CHECK(app_parse_status(s, state, &fr));
    CHECK_STR(state, "Idle");
    CHECK_EQ(fr, 127);
    CHECK_NEAR(mpos(s, 0), 10.0, 0.02);
}

/* USB is answered while homing and while a line waits for a full planner. */
static void proto_never_stops_answering(void)
{
    sim_setup(NULL);
    sim_send("$H\n");
    int answered = 0, homing_seen = 0;
    for (int k = 0; k < 40; k++) {
        size_t from = g_h.out_len;
        sim_send("?");
        sim_run_ms(2);
        const char *o = g_h.out + from;
        if (strstr(o, "<")) answered++;
        if (strstr(o, "<Home|")) homing_seen++;
        sim_run_ms(48);
    }
    CHECK_EQ(answered, 40);
    CHECK(homing_seen >= 30);
    CHECK(sim_wait_for("ok", 20000));

    /* fill the planner while holding, then one more line waits; '?' still answered */
    CHECK_EQ(sim_cmd("G01X20.000F300", 100), 0);
    sim_run_ms(100);
    sim_send("!");
    sim_run_ms(100);
    char line[64];
    for (int i = 1; i <= 126; i++) {
        snprintf(line, sizeof line, "G01X%d.000F3000", 1 + (i % 2));
        CHECK_EQ(sim_cmd(line, 100), 0);
    }
    CHECK_EQ(plan_free(), 0);
    sim_mark();
    sim_send("G01X5.000F3000\n");
    sim_run_ms(50);
    CHECK(!strstr(g_h.out + g_h.out_mark, "ok"));       /* waiting for room */
    const char *s = sim_status();
    CHECK_CONTAINS(s, "<Hold:0|");
    sim_send("~");
    CHECK(sim_wait_for("ok", 5000));                     /* room appears, the line is taken */
    CHECK(sim_wait_idle(20000));
    CHECK_NEAR(mpos(sim_status(), 0), 5.0, 0.02);
}

/* '!' decelerates along the path, '~' carries on to the exact target. */
static void proto_hold_and_resume(void)
{
    homed_machine();
    g_set[S_HOLD_LIFT] = 0;
    CHECK_EQ(sim_cmd("G01X150.000Y100.000F5000", 100), 0);
    sim_run_ms(1200);
    double x0 = sim_load(0), y0 = sim_load(1);
    sim_send("!");
    sim_run_ms(3);
    CHECK_CONTAINS(sim_status(), "<Hold:1|");
    CHECK(sim_wait_for("", 1));
    sim_run_ms(400);
    CHECK_CONTAINS(sim_status(), "<Hold:0|");
    double dx = sim_load(0) - x0, dy = sim_load(1) - y0;
    double stop = sqrt(dx * dx + dy * dy);
    /* 83.3 mm/s, path accel limited by Y's 500 mm/s^2 over sin: about 7 to 9 mm */
    CHECK(stop > 3.0 && stop < 12.0);
    double hx = sim_load(0);
    sim_run_ms(300);
    CHECK_NEAR(sim_load(0), hx, 0.01);                   /* parked */
    sim_send("~");
    CHECK(sim_wait_idle(10000));
    const char *s = sim_status();
    CHECK_NEAR(mpos(s, 0), 150.0, 0.02);
    CHECK_NEAR(mpos(s, 1), 100.0, 0.02);
}

/* Hold with lift ($320=1): the pen comes up while held and goes back down. */
static void proto_hold_lifts_the_pen(void)
{
    homed_machine();
    CHECK_EQ(sim_cmd("G01Z-6.000F1500", 2000), 0);
    CHECK_EQ(sim_cmd("G01X120.000F3000", 100), 0);
    CHECK(sim_wait_for("ok", 100));
    sim_run_ms(800);
    sim_send("!");
    sim_run_ms(600);
    const char *s = sim_status();
    CHECK_CONTAINS(s, "<Hold:0|");
    CHECK_NEAR(mpos(s, 2), 0.0, 0.05);                   /* lifted to Z0 */
    double xh = mpos(s, 0);
    CHECK(xh > 20 && xh < 110);
    sim_send("~");
    sim_run_ms(400);
    s = sim_status();
    CHECK_NEAR(mpos(s, 2), -6.0, 0.05);                  /* back down before moving on */
    CHECK(sim_wait_idle(10000));
    s = sim_status();
    CHECK_NEAR(mpos(s, 0), 120.0, 0.02);
    CHECK_NEAR(mpos(s, 2), -6.0, 0.05);
}

/* Ctrl-X mid-move: controlled stop, pen up, Idle, answering, ready for more. */
static void proto_reset_recovers_without_power_cycle(void)
{
    homed_machine();
    CHECK_EQ(sim_cmd("G01Z-8.500F1500", 2000), 0);       /* pen on the paper, pressing */
    for (int i = 0; i < 20; i++) {
        char line[48];
        snprintf(line, sizeof line, "G01X%d.000Y%d.000F3000", 10 * (i + 1), 10 * (i % 2));
        CHECK_EQ(sim_cmd(line, 100), 0);
    }
    sim_run_ms(700);
    CHECK_EQ(mach_state(), MS_RUN);
    sim_mark();
    sim_send("\x18");
    int answered = 0;
    for (int k = 0; k < 20; k++) {
        size_t from = g_h.out_len;
        sim_send("?");
        sim_run_ms(20);
        if (strstr(g_h.out + from, "<")) answered++;
    }
    CHECK_EQ(answered, 20);
    CHECK(sim_wait_for("Grbl 1.1h", 3000));
    CHECK(sim_wait_idle(2000));
    const char *s = sim_status();
    CHECK_CONTAINS(s, "<Idle|");
    CHECK(mpos(s, 2) > -0.05);                           /* tool lifted */
    CHECK_EQ(plan_count(), 0);
    CHECK(!strstr(g_h.out, "ALARM"));
    /* and it takes the next job */
    CHECK_EQ(sim_cmd("G01X5.000Y5.000F3000", 200), 0);
    CHECK(sim_wait_idle(10000));
    s = sim_status();
    CHECK_NEAR(mpos(s, 0), 5.0, 0.02);
    CHECK_NEAR(mpos(s, 1), 5.0, 0.02);
}

/* A blocked carriage raises a following-error alarm; $X clears it. */
static void proto_blocked_axis_alarms(void)
{
    plant_t p;
    plant_default(&p);
    sim_setup(&p);
    CHECK_EQ(sim_cmd("$H", 20000), 0);
    g_h.plant.ax[0].c.stop_hi = g_h.plant.ax[0].xl + 30.0;   /* something in the way 30 mm on */
    sim_mark();
    CHECK_EQ(sim_cmd("G01X100.000F3000", 100), 0);
    CHECK(sim_wait_for("ALARM:1", 5000));
    CHECK_CONTAINS(g_h.out + g_h.out_mark, "Following error on X");
    CHECK_CONTAINS(sim_status(), "<Alarm|");
    CHECK_EQ(plan_count(), 0);
    CHECK(!g_sim.duty[0]);                               /* motor braked */
    CHECK_EQ(sim_cmd("G01X1F3000", 100), 9);
    CHECK_EQ(sim_cmd("$X", 1000), 0);
    CHECK(sim_wait_idle(1000));
    CHECK_EQ(sim_cmd("G01X1.000F3000", 100), 0);
    CHECK(sim_wait_idle(10000));
}

static void proto_homing_without_a_stop_fails(void)
{
    plant_t p;
    plant_default(&p);
    p.ax[0].c.stop_lo = -1e9;
    sim_setup(&p);
    sim_mark();
    CHECK_EQ(sim_cmd("$H", 30000), 9);
    CHECK_CONTAINS(g_h.out + g_h.out_mark, "ALARM:9");
    CHECK_EQ(mach_state(), MS_ALARM);
}

/* Homing finds X's stop and both holders' tops, from anywhere. */
static void proto_homing_by_stall_is_repeatable(void)
{
    double lo = 1e9, hi = -1e9;
    for (int k = 0; k < 6; k++) {
        plant_t p;
        plant_default(&p);
        for (int m = 0; m < 4; m++) p.ax[m].xm = p.ax[m].xr = p.ax[m].xl = 0;
        p.ax[0].xm = p.ax[0].xr = p.ax[0].xl = -50.0 + 40.0 * k;   /* carriage anywhere */
        p.ax[2].xm = p.ax[2].xr = p.ax[2].xl = -3.0 + k;           /* holder anywhere */
        sim_setup(&p);
        CHECK_EQ(sim_cmd("$H", 30000), 0);
        double x = sim_load(0);
        if (x < lo) lo = x;
        if (x > hi) hi = x;
        /* top 3.0, 1 mm pull-off, less the 0.1 mm play taken up on the way back */
        CHECK_NEAR(sim_load(2), 2.1, 0.02);
        CHECK_NEAR(sim_load(3), 2.1, 0.02);
        const char *s = sim_status();
        CHECK_NEAR(mpos(s, 0), 0.0, 0.02);
        CHECK_NEAR(mpos(s, 2), 0.0, 0.02);
    }
    CHECK_NEAR(lo, -59.15, 0.03);                        /* stop at -60, 1 mm pull-off, 0.15 play */
    CHECK(hi - lo < 0.02);                               /* repeatable to 0.02 mm */
}

/* T0/T1: Z drives the selected holder, each keeps its own position. */
static void proto_tool_select(void)
{
    homed_machine();
    CHECK_EQ(sim_cmd("G01Z-3.000F1500", 2000), 0);
    CHECK(sim_wait_idle(3000));
    double za = sim_load(2), zb = sim_load(3);
    CHECK_NEAR(za, 2.0 - 3.0, 0.05);
    CHECK_EQ(sim_cmd("T1", 3000), 0);
    CHECK_NEAR(mpos(sim_status(), 2), 0.0, 0.02);        /* holder B is still at its top */
    CHECK_EQ(sim_cmd("G01Z-2.000F1500", 2000), 0);
    CHECK(sim_wait_idle(3000));
    CHECK_NEAR(sim_load(3), zb - 2.0, 0.05);
    CHECK_NEAR(sim_load(2), za, 0.02);                   /* A did not move */
    CHECK_EQ(sim_cmd("T0", 3000), 0);
    CHECK_NEAR(mpos(sim_status(), 2), -3.0, 0.03);
}

/* A pen deeper than the paper presses (limited duty), settles, and is not an alarm. */
static void proto_pen_presses_without_alarm(void)
{
    homed_machine();
    uint64_t t0 = g_h.us;
    CHECK_EQ(sim_cmd("G01Z-8.500F1500", 2000), 0);      /* paper at Z-7 */
    CHECK_EQ(sim_cmd("G01X10.000F1500", 2000), 0);
    CHECK(sim_wait_idle(5000));
    CHECK(!strstr(g_h.out, "ALARM"));
    CHECK_NEAR(sim_load(2), -5.0, 0.01);                 /* on the paper */
    const char *s = sim_status();
    CHECK_NEAR(mpos(s, 2), -7.0, 0.1);                   /* reports where it really is */
    CHECK_CONTAINS(s, "<Idle|");
    /* pressing at no more than $312 */
    CHECK(abs(g_sim.duty[2]) <= pct_to_duty(g_set[S_PRESS_DUTY]) + 1);
    (void)t0;
}

/* A pen sent below the paper stops pushing in place: XY starts within a few tens of ms of contact. */
static void proto_pen_down_does_not_dwell(void)
{
    homed_machine();
    CHECK_EQ(sim_cmd("G01Z-6.500F1500", 2000), 0);       /* hover, 0.5 mm above the paper */
    CHECK(sim_wait_idle(2000));
    CHECK_EQ(sim_cmd("G01Z-8.500F1500", 100), 0);
    CHECK_EQ(sim_cmd("G01X30.000F1500", 100), 0);
    double contact = -1, moved = -1;
    double x0 = sim_load(0);
    for (int t = 0; t < 1000 && moved < 0; t++) {
        sim_run_ms(1);
        if (contact < 0 && sim_load(2) <= -4.999) contact = t;
        if (moved < 0 && fabs(sim_load(0) - x0) > 0.005) moved = t;
    }
    CHECK(contact >= 0 && moved >= 0);
    CHECK(moved - contact < 40);
    CHECK(!strstr(g_h.out, "ALARM"));
}

static void proto_dwell_waits(void)
{
    homed_machine();
    CHECK_EQ(sim_cmd("G01X20.000F3000", 100), 0);
    uint64_t t0 = g_h.us;
    CHECK_EQ(sim_cmd("G4P0.3", 5000), 0);
    double ms = (g_h.us - t0) / 1000.0;
    CHECK(ms > 300 + 400 && ms < 2000);                  /* the move (about 0.5 s) and then 0.3 s */
    CHECK_NEAR(sim_load(0) - (-59.0), 20.0, 0.1);
}

/* The load/unload button: busy (no state name, as CutcutGo), Y set to 0 there. */
static void proto_mat_load_and_unload(void)
{
    homed_machine();
    double y0 = sim_load(1);
    g_sim.buttons = VC_BTN_LOAD;
    sim_run_ms(60);
    g_sim.buttons = 0;
    sim_run_ms(100);
    const char *s = sim_status();
    char state[16];
    int fr;
    CHECK(app_parse_status(s, state, &fr));
    CHECK_STR(state, "");                                /* the app reads this as busy */
    CHECK(sim_wait_for("Mat loaded", 10000));
    CHECK(sim_wait_idle(2000));
    CHECK_NEAR(sim_load(1) - y0, 50.0, 0.05);
    CHECK_NEAR(mpos(sim_status(), 1), 0.0, 0.02);
    CHECK(mach_mat_loaded());
    CHECK(g_sim.leds & VC_LED_LOAD);
    CHECK_EQ(sim_cmd("$MAT", 10000), 0);                 /* the same from the console */
    CHECK_NEAR(sim_load(1) - y0, 0.0, 0.05);             /* out by 50 from where it went in */
    CHECK(!mach_mat_loaded());
}

/* The load button acts as soon as nothing is queued, not only once every motor has settled: a
   motor still closing its last counts (or hunting at rest) left the button doing nothing. */
static void proto_mat_button_works_before_settling(void)
{
    /* A sticky carriage: it stops short of its last counts and takes a while to close them. */
    plant_t p = ideal();
    p.ax[0].c.coulomb = 0.25;
    sim_setup(&p);
    CHECK_EQ(sim_cmd("$H", 20000), 0);
    g_sim.buttons = VC_BTN_LOAD; sim_run_ms(60); g_sim.buttons = 0;
    CHECK(sim_wait_for("Mat loaded", 10000));
    CHECK(sim_wait_idle(2000));
    CHECK_EQ(sim_cmd("G01X40Y30F6000", 1000), 0);
    /* Run until the move is out of the planner and interpolated, then press at once. */
    for (int i = 0; i < 20000 && !mach_quiet(); i++) sim_run_ms(1);
    CHECK(mach_quiet());
    CHECK(!mach_idle());                                  /* not settled yet: the old button did nothing here */
    g_sim.buttons = VC_BTN_LOAD; sim_run_ms(30);
    CHECK(!mach_idle());                                  /* still not settled when the press registers */
    g_sim.buttons = 0;
    CHECK(sim_wait_for("Mat unloaded", 20000));
    CHECK(!mach_mat_loaded());
}

/* $300=0: nothing is driven, the link still works (dry run for bring-up). */
static void proto_motors_off_dry_run(void)
{
    sim_setup(NULL);
    CHECK_EQ(sim_cmd("$300=0", 100), 0);
    CHECK_EQ(sim_cmd("G01X50.000Y20.000F3000", 100), 0);
    CHECK(sim_wait_idle(5000));
    for (int m = 0; m < 4; m++) CHECK(!g_sim.enabled[m]);
    const char *s = sim_status();
    CHECK_NEAR(mpos(s, 0), 0.0, 0.001);                  /* actual position: nothing moved */
    CHECK_NEAR(sim_load(0), 0.0, 0.001);
    CHECK_EQ(sim_cmd("$300=15", 100), 0);                /* on again: no jump to the dry-run target */
    sim_run_ms(200);
    CHECK_NEAR(sim_load(0), 0.0, 0.01);
    CHECK_EQ(sim_cmd("G01X1.000F3000", 100), 0);
    CHECK(sim_wait_idle(5000));
    CHECK_NEAR(mpos(sim_status(), 0), 1.0, 0.02);
}

/* $OL: open-loop pulse to check a motor's polarity before trusting the servo. */
static void proto_openloop_polarity(void)
{
    sim_setup(NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$OL=0,15,100", 1000), 0);
    const char *o = sim_since_mark();
    const char *p = strstr(o, "[OL:X,");
    CHECK(p != NULL);
    if (p) CHECK(atoi(p + 6) > 20);                      /* + duty moved + counts */
    CHECK_EQ(sim_cmd("$OL=1,-15,100", 1000), 0);
    o = sim_since_mark();
    p = strstr(o, "[OL:Y,");
    CHECK(p != NULL);
    if (p) CHECK(atoi(p + 6) < -20);
    CHECK_EQ(sim_cmd("$OL=0,50,100", 1000), 33);         /* capped at 30 % */
}

/* Settings survive a power cycle (CutcutGo's lived in RAM). */
static void proto_settings_persist(void)
{
    sim_setup(NULL);
    CHECK_EQ(sim_cmd("$10=3", 100), 0);
    CHECK_EQ(sim_cmd("$140=0.150", 100), 0);
    sim_run_ms(400);                                     /* saved once idle for a moment */
    CHECK(nv_sequence() >= 1);
    CHECK_EQ(g_sim.program_violations, 0);
    /* power cycle: keep the flash, start the core again */
    uint8_t flash[2][SIM_NV_PAGE];
    memcpy(flash, g_sim.flash, sizeof flash);
    sim_setup(NULL);
    memcpy(g_sim.flash, flash, sizeof flash);
    vc_init();
    g_set[S_ENABLE] = 15;
    mach_apply_settings();
    CHECK_EQ(g_set[S_STATUS_MASK], 3);
    CHECK_EQ(g_set[S_BL_X], 150);
    CHECK(vc_settings_loaded());
}

/* A late encoder interrupt: missed edges are counted and shown, position holds. */
static void proto_missed_edges_are_reported(void)
{
    plant_t p;
    plant_default(&p);
    sim_setup(&p);
    CHECK_EQ(sim_cmd("$H", 20000), 0);
    g_h.plant.dt = 100e-6;                               /* the interrupt sees the pins every 100 us */
    g_h.plant.sample_only = true;
    CHECK_EQ(sim_cmd("$314=0", 100), 0);                 /* no rate limit: see the guessing at work */
    CHECK_EQ(sim_cmd("G01Y300.000F4500", 100), 0);       /* 75 mm/s: 17.5 counts per ms on Y */
    CHECK(sim_wait_idle(10000));
    const char *s = sim_status();
    CHECK_CONTAINS(s, "|Ec:");
    CHECK(g_enc[1].invalid > 0);
    CHECK_EQ(g_enc[1].invalid, g_enc[1].guessed);
    /* each missed edge was a skipped state at speed: guessing keeps the count right */
    double counted = mpos(s, 1);
    CHECK_NEAR(counted, 300.0, 0.05);
    CHECK_NEAR(sim_load(1) - 0.0, 300.0, 0.1);
}

/* Losing edges without guessing makes the servo run away; the rate limit stops it. */
static void proto_encoder_fault_alarm(void)
{
    homed_machine();
    g_h.plant.dt = 100e-6;
    g_h.plant.sample_only = true;
    CHECK_EQ(sim_cmd("$313=0", 100), 0);
    double y0 = sim_load(1);
    sim_mark();
    CHECK_EQ(sim_cmd("G01Y300.000F4500", 100), 0);
    CHECK(sim_wait_for("ALARM:1", 5000));
    CHECK_CONTAINS(g_h.out + g_h.out_mark, "Encoder on Y is missing edges");
    sim_run_ms(500);
    CHECK(fabs(sim_load(1) - y0) < 120);                 /* stopped, far short of a runaway */
    CHECK_EQ(mach_state(), MS_ALARM);
}

/* Default gains on motors unlike the model: still homes, draws, no alarm. */
static void proto_robust_to_plant_mismatch(void)
{
    plant_t p;
    plant_default(&p);
    for (int m = 0; m < 4; m++) { p.ax[m].c.v0 *= 0.7; p.ax[m].c.tau *= 1.5; p.ax[m].c.coulomb *= 2; }
    sim_setup(&p);
    CHECK_EQ(sim_cmd("$H", 30000), 0);
    CHECK_EQ(sim_cmd("G01X40.000Y40.000F3000", 1000), 0);
    CHECK_EQ(sim_cmd("G01Z-8.500F1500", 3000), 0);
    for (int i = 0; i <= 36; i++) {
        char line[64];
        snprintf(line, sizeof line, "G01X%.3fY%.3fF3000", 80 + 40 * cos(M_PI + i * M_PI / 18), 40 + 40 * sin(M_PI + i * M_PI / 18));
        CHECK_EQ(sim_cmd(line, 3000), 0);
    }
    CHECK_EQ(sim_cmd("G01Z0F1500", 3000), 0);
    CHECK(sim_wait_idle(20000));
    CHECK(!strstr(g_h.out, "ALARM"));
    const char *s = sim_status();
    CHECK_NEAR(mpos(s, 0), 40.0, 0.03);
    CHECK_NEAR(mpos(s, 1), 40.0, 0.03);
}

/*
 * Found on the machine (1 November 2026): with the mat in, the rollers stopped a few counts
 * short of a small move and hunted there (a buzz) for as long as they stood, the machine never
 * reported Idle, and every setting change waited for that Idle. Here: friction too high for
 * the integrator to ever close the gap.
 */
static void proto_stuck_at_rest_lets_go(void)
{
    sim_setup(NULL);
    CHECK_EQ(sim_cmd("$H", 30000), 0);
    CHECK(sim_wait_idle(2000));
    g_h.plant.ax[1].c.coulomb = 0.6;                     /* Y: the pinch rollers on the mat */
    CHECK_EQ(sim_cmd("G91", 100), 0);
    CHECK_EQ(sim_cmd("G01Y0.030F300", 100), 0);          /* 7 counts: never reachable */
    CHECK_EQ(sim_cmd("G90", 100), 0);
    /* A setting is taken while Y is still trying: nothing is queued. */
    sim_run_ms(100);
    CHECK(!mach_idle());
    CHECK_EQ(sim_cmd("$141=0.000", 50), 0);
    /* Within the give-up time and a settle, Y stops pushing and the machine is Idle. */
    CHECK(sim_wait_idle(SERVO_GIVE_UP_MS + 300));
    int32_t u[N_MOTORS];
    sim_run_ms(50);
    mach_outputs(u);
    CHECK_EQ(u[1], 0);
    CHECK(strstr(sim_status(), "<Idle") != NULL);
    CHECK(!strstr(g_h.out, "ALARM"));
    /* And it moves again when asked. */
    g_h.plant.ax[1].c.coulomb = 0.08;
    CHECK_EQ(sim_cmd("G01Y20.000F1500", 100), 0);
    CHECK(sim_wait_idle(3000));
    CHECK_NEAR(mpos(sim_status(), 1), 20.0, 0.03);
}

/*
 * Found on the machine (2 November 2026): with the pen down on the paper the holder stuttered
 * through its gears. The pen's spring pushes it back; let go inside its deadband it was lifted
 * out, grabbed again from nothing, and so on. A holder keeps its steady push instead.
 */
static void pen_on_spring_holds_steady(const char *rest)
{
    plant_t p;
    plant_default(&p);
    p.ax[2].c.stop_lo = -1e9;                            /* no hard paper: a spring instead */
    p.ax[2].c.spring_from = -5.0;                        /* the pen meets the paper at Z-7 */
    p.ax[2].c.spring_dir = -1;
    p.ax[2].c.spring_k = 0.07;                           /* 1.5 mm past it takes about 10 % */
    sim_setup(&p);
    CHECK_EQ(sim_cmd("$232=3", 100), 0);                 /* the deadband on the author's machine */
    CHECK_EQ(sim_cmd(rest, 100), 0);
    CHECK_EQ(sim_cmd("$H", 30000), 0);
    CHECK_EQ(sim_cmd("T0", 1000), 0);
    CHECK_EQ(sim_cmd("G01Z-8.500F1500", 3000), 0);
    CHECK(sim_wait_idle(3000));
    sim_run_ms(500);
    /* For the next second: the push never drops to nothing and comes back, and Z stays put. */
    int32_t u[N_MOTORS], prev = 0;
    int flips = 0, zero_ticks = 0;
    double z0 = sim_load(2), zmin = z0, zmax = z0;
    for (int t = 0; t < 1000; t++) {
        sim_run_ms(1);
        mach_outputs(u);
        if (t && (u[2] == 0) != (prev == 0)) flips++;
        if (u[2] == 0) zero_ticks++;
        prev = u[2];
        double z = sim_load(2);
        if (z < zmin) zmin = z;
        if (z > zmax) zmax = z;
    }
    CHECK_EQ(flips, 0);
    CHECK_EQ(zero_ticks, 0);
    CHECK(zmax - zmin < 0.02);
    CHECK(!strstr(g_h.out, "ALARM"));
}

/* Every way a holder can rest in its band but letting go ($315=0, the 0.1.1 stutter) holds a
   pen pressed into its spring without a sound. */
static void proto_pen_on_spring_holds_steady(void)
{
    pen_on_spring_holds_steady("$315=1");
    pen_on_spring_holds_steady("$315=2");
    pen_on_spring_holds_steady("$315=3");
}

/* Hovering after a cut, a holder doesn't keep the push left over from pressing into the
   material, and stays put (0.1.2 held that push and crept with it: the grinding at hover). */
static double holder_b_hover(const char *rest, double *push)
{
    plant_t p;
    plant_default(&p);
    sim_setup(&p);
    CHECK_EQ(sim_cmd(rest, 100), 0);
    CHECK_EQ(sim_cmd("$233=3", 100), 0);
    CHECK_EQ(sim_cmd("$312=20", 100), 0);
    CHECK_EQ(sim_cmd("$H", 30000), 0);
    CHECK_EQ(sim_cmd("T1", 1000), 0);
    double zmin = 1e9, zmax = -1e9, umax = 0;
    for (int c = 0; c < 3; c++) {
        CHECK_EQ(sim_cmd("G01Z-9.000F1500", 3000), 0);       /* into the material at Z-8.5 */
        CHECK_EQ(sim_cmd("G01X40.000F1500", 3000), 0);
        CHECK_EQ(sim_cmd("G01Z-7.000F1500", 3000), 0);       /* hover above it */
        CHECK_EQ(sim_cmd("G01X10.000F3000", 3000), 0);
        CHECK(sim_wait_idle(8000));
        sim_run_ms(300);
        int32_t u[N_MOTORS];
        for (int t = 0; t < 1000; t++) {
            sim_run_ms(1);
            mach_outputs(u);
            if (fabs((double)u[3]) > umax) umax = fabs((double)u[3]);
            double z = sim_load(3);
            if (z < zmin) zmin = z;
            if (z > zmax) zmax = z;
        }
    }
    CHECK(!strstr(g_h.out, "ALARM"));
    *push = umax * 100.0 / DUTY_FULL;
    return zmax - zmin;
}

static void proto_holder_hover_drops_leftover_push(void)
{
    double push, moved = holder_b_hover("$315=2", &push);
    CHECK(moved < 0.003);
    CHECK(push < 0.5);
    moved = holder_b_hover("$315=3", &push);
    CHECK(moved < 0.003);
    CHECK(push < 0.5);
    /* 0.1.2's way, for the record: it held a push at hover, and moved with it. */
    moved = holder_b_hover("$315=1", &push);
    CHECK(moved > 0.01);
    CHECK(push > 2.0);
}

/* $TR: a recording of the loop, taken alongside a move, comes back whole and decodes to what
   the motors did: X moving and following, holder A pressing on the pen's spring throughout. */
static void proto_trace_records_and_sends(void)
{
    plant_t p;
    plant_default(&p);
    p.ax[2].c.stop_lo = -1e9;
    p.ax[2].c.spring_from = -5.0;
    p.ax[2].c.spring_dir = -1;
    p.ax[2].c.spring_k = 0.07;
    sim_setup(&p);
    sim_mark();
    CHECK_EQ(sim_cmd("$TR", 100), 0);
    CHECK(strstr(sim_since_mark(), "Nothing recorded yet"));
    CHECK_EQ(sim_cmd("$H", 30000), 0);
    CHECK_EQ(sim_cmd("T0", 1000), 0);
    CHECK_EQ(sim_cmd("G01Z-8.500F1500", 3000), 0);
    CHECK(sim_wait_idle(3000));
    CHECK_EQ(sim_cmd("$TR=5,600", 100), 0);
    CHECK_EQ(sim_cmd("G01X20.000F3000", 100), 0);
    sim_mark();
    CHECK_EQ(sim_cmd("$TR", 3000), 0);
    const char *o = sim_since_mark();
    const char *h = strstr(o, "[TR:mask=5,every=1,hz=1000,n=600,words=3000,cpm=94.080/89.280]");
    CHECK(h != NULL);
    if (!h) return;
    static uint16_t w[4000];
    int nw = 0, lines = 0;
    unsigned sum = 0, want = 0x10000;
    for (const char *q = strstr(h, "[TRD:"); q; q = strstr(q, "[TRD:")) {
        q += 5;
        lines++;
        while (*q != ']' && nw < 4000) {
            unsigned v;
            if (sscanf(q, "%4x", &v) != 1) break;
            w[nw++] = (uint16_t)v;
            sum = (sum + v) & 0xFFFF;
            q += 4;
        }
    }
    const char *e = strstr(h, "[TR:end,sum=");
    CHECK(e != NULL);
    if (e) sscanf(e + 12, "%4x", &want);
    CHECK_EQ(nw, 3000);
    CHECK_EQ(lines, 47);                                  /* 64 words a line */
    CHECK_EQ(sum, want);
    CHECK(strstr(o, "error") == NULL);
    /* samples: flags, X e, X u, holder A e, holder A u */
    int x_moving = 0, za_pushing = 0, za_moving = 0;
    double x_emax = 0;
    for (int i = 0; i + 5 <= nw; i += 5) {
        uint16_t f = w[i];
        if (f & 1) x_moving++;
        if (f & 4) za_moving++;
        CHECK(((f >> 12) & 15) == MS_RUN || ((f >> 12) & 15) == MS_IDLE);
        double ex = (int16_t)w[i + 1] / 16.0 / 94.080;     /* mm */
        if (fabs(ex) > x_emax) x_emax = fabs(ex);
        if ((int16_t)w[i + 4] < 0) za_pushing++;          /* down, into the paper */
    }
    CHECK(x_moving > 300);                                /* 20 mm at 50 mm/s: most of 600 ms */
    CHECK(x_emax > 0.001 && x_emax < 0.5);
    CHECK_EQ(za_moving, 0);
    CHECK_EQ(za_pushing, 600);
    /* Sent again on asking, the same (the output buffer may move: keep a copy of the end). */
    char end[32];
    snprintf(end, sizeof end, "[TR:end,sum=%04X]", want);
    sim_mark();
    CHECK_EQ(sim_cmd("$TR", 3000), 0);
    CHECK(strstr(sim_since_mark(), end) != NULL);
    /* Longer than fits: recorded as long as it fits, said, not refused. */
    sim_mark();
    CHECK_EQ(sim_cmd("$TR=15,100000", 100), 0);
    CHECK(strstr(sim_since_mark(), "[MSG:Recording 1820 ms, all that fits for these motors]"));
    CHECK_EQ(sim_cmd("$TR=0,100", 100), 33);
}

/* The head's two-wire bus: a scan finds the one device there, its registers read and write,
   and a bus with no pull-ups of its own gets the MCU's, and says so. */
static void proto_i2c_finds_and_reads_a_device(void)
{
    sim_setup(NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$I2C", 500), 0);
    CHECK(strstr(sim_since_mark(), "[I2C:idle SCL 1, SDA 1, MCU pull-ups off]") != NULL);
    sim_setup(NULL);
    g_sim.i2c_addr = 0x29;
    for (int i = 0; i < 256; i++) g_sim.i2c_regs[i] = (uint8_t)(i ^ 0x5A);
    g_sim.i2c_regs[0x12] = 0x44;
    sim_mark();
    CHECK_EQ(sim_cmd("$I2C", 500), 0);
    CHECK(strstr(sim_since_mark(), "[I2C:found 29]") != NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$I2C=29,12,1", 500), 0);
    CHECK(strstr(sim_since_mark(), "[I2C:29 12: 44]") != NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$I2C=0x29,0x13,3", 500), 0);
    CHECK(strstr(sim_since_mark(), "[I2C:29 13: 49 4E 4F]") != NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$I2CW=29,80,03,A5", 500), 0);
    CHECK(strstr(sim_since_mark(), "[I2C:29 80 written]") != NULL);
    CHECK_EQ(g_sim.i2c_regs[0x80], 0x03);
    CHECK_EQ(g_sim.i2c_regs[0x81], 0xA5);
    sim_mark();
    CHECK_EQ(sim_cmd("$I2C=29,,2", 500), 0);                 /* no register: from where it was */
    CHECK(strstr(sim_since_mark(), "[I2C:29: ") != NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$I2C=30,00,1", 500), 0);
    CHECK(strstr(sim_since_mark(), "[I2C:30 00 no answer]") != NULL);
    CHECK_EQ(sim_cmd("$I2C=29,12,0", 500), 33);
    CHECK_EQ(sim_cmd("$I2C=29,12", 500), 2);
    /* No pull-ups on the bus: it reads low, the MCU's are switched on, and the scan goes on. */
    sim_setup(NULL);
    g_sim.i2c_addr = 0x39;
    g_sim.i2c_no_pullups = true;
    sim_mark();
    CHECK_EQ(sim_cmd("$I2C", 500), 0);
    const char *o = sim_since_mark();
    CHECK(strstr(o, "[I2C:idle SCL 0, SDA 0, MCU pull-ups off]") != NULL);
    CHECK(strstr(o, "The bus had no pull-ups: the MCU's own are on now") != NULL);
    CHECK(strstr(o, "[I2C:found 39]") != NULL);
    CHECK(g_sim.i2c_pullups);
    g_sim.unknown_pins = 5;
    sim_mark();
    CHECK_EQ(sim_cmd("$PINS", 500), 0);
    CHECK(strstr(sim_since_mark(), "[PINS:RB14 1, RD8 0, RD9 1]") != NULL);
    /* Driven for a moment, then let go by itself. */
    sim_mark();
    CHECK_EQ(sim_cmd("$PINS=1,2,300", 500), 0);
    CHECK(strstr(sim_since_mark(), "[PINS:RB14 0, RD8 1, RD9 1]") != NULL);
    CHECK_EQ(g_sim.unknown_low, 1u);
    CHECK(sim_wait_for("[PINS:let go]", 1000));
    CHECK_EQ(g_sim.unknown_low | g_sim.unknown_high, 0u);
    CHECK_EQ(sim_cmd("$PINS=3,1", 500), 33);
}

/* $SURVEY says how each spare pin reads; $PIN= drives one, and lets it go after a while. */
static void proto_pin_survey_and_drive(void)
{
    sim_setup(NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$SURVEY", 500), 0);
    const char *o = sim_since_mark();
    CHECK(strstr(o, "[PIN:RX1 in, reads 1, pull-down 1, pull-up 1: held high]") != NULL);
    CHECK(strstr(o, "[PIN:RX2 in, reads 0, pull-down 0, pull-up 0: held low]") != NULL);
    CHECK(strstr(o, "[PIN:RX3 in, reads 0, pull-down 0, pull-up 1: floats]") != NULL);
    sim_mark();
    CHECK_EQ(sim_cmd("$PIN=RX1,0,300", 500), 0);
    CHECK(strstr(sim_since_mark(), "[PIN:RX1 low]") != NULL);
    CHECK(g_sim.light);
    CHECK(sim_wait_for("[PIN:RX1 let go]", 1000));
    CHECK(!g_sim.light);
    CHECK_EQ(g_sim.pin_drive[0], -1);
    /* driving another lets the first go */
    CHECK_EQ(sim_cmd("$PIN=RX1,0,2000", 500), 0);
    CHECK_EQ(sim_cmd("$PIN=RX4,1", 500), 0);
    CHECK_EQ(g_sim.pin_drive[0], -1);
    CHECK_EQ(g_sim.pin_drive[3], 1);
    CHECK_EQ(sim_cmd("$PIN=RX4,-1", 500), 0);
    CHECK_EQ(g_sim.pin_drive[3], -1);
    CHECK_EQ(sim_cmd("$PIN=RG0,0", 500), 3);                 /* an encoder pin: not a spare */
    CHECK_EQ(sim_cmd("$LIGHT=1", 500), 0);
    CHECK(g_sim.light);
    CHECK_EQ(sim_cmd("$LIGHT=0", 500), 0);
    CHECK(!g_sim.light);
    CHECK_EQ(sim_cmd("$PIN=RX1,2", 500), 33);
}

/* $SR: the sensor read against the carriage's position while it moves, sent back whole. */
static void proto_sensor_recording(void)
{
    sim_setup(NULL);
    g_sim.i2c_addr = 0x44;
    g_sim.i2c_regs[0x00] = 0x7D;
    for (int i = 0; i < 6; i++) g_sim.i2c_regs[0x09 + i] = (uint8_t)(0x10 + i);   /* G 1110, R 1312, B 1514 */
    CHECK_EQ(sim_cmd("$H", 30000), 0);
    sim_mark();
    CHECK_EQ(sim_cmd("$SR", 100), 0);
    CHECK(strstr(sim_since_mark(), "Nothing recorded yet") != NULL);
    CHECK_EQ(sim_cmd("$SR=600,10", 100), 0);
    CHECK_EQ(sim_cmd("G01X20.000F3000", 100), 0);
    sim_mark();
    CHECK_EQ(sim_cmd("$SR", 3000), 0);
    const char *o = sim_since_mark();
    const char *h = strstr(o, "[SR:n=");
    CHECK(h != NULL);
    if (!h) return;
    int n = atoi(h + 6);
    CHECK(n >= 55 && n <= 62);
    static uint16_t w[2000];
    int nw = 0;
    unsigned sum = 0, want = 0x10000;
    for (const char *q = strstr(h, "[SRD:"); q; q = strstr(q, "[SRD:")) {
        q += 5;
        while (*q != ']' && nw < 2000) { unsigned v; if (sscanf(q, "%4x", &v) != 1) break; w[nw++] = (uint16_t)v; sum = (sum + v) & 0xFFFF; q += 4; }
    }
    const char *e = strstr(h, "[SR:end,sum=");
    CHECK(e != NULL);
    if (e) sscanf(e + 12, "%4x", &want);
    CHECK_EQ(nw, n * 8);
    CHECK_EQ(sum, want);
    CHECK(strstr(h, ",misses=0]") != NULL);
    int32_t x_last = -1, x_first = 0;
    for (int i = 0; i < n; i++) {
        uint16_t *s = &w[8 * i];
        CHECK_EQ(s[5], 0x1110);
        CHECK_EQ(s[6], 0x1312);
        CHECK_EQ(s[7], 0x1514);
        int32_t x = (int32_t)((uint32_t)s[1] | ((uint32_t)s[2] << 16));
        if (i == 0) x_first = x;
        if (i) CHECK(x >= x_last - 5);                          /* the carriage only goes one way */
        x_last = x;
        if (i) CHECK(s[0] >= w[8 * (i - 1)] + 9);
    }
    CHECK(x_first < 2000);
    CHECK(x_last > 15000);                                       /* 20 mm at 50 mm/s, in 600 ms */
    /* USB refusing every third write loses nothing: what was refused goes on the next try. */
    g_h.tx_refuse = 3;
    sim_mark();
    CHECK_EQ(sim_cmd("$SR", 5000), 0);
    char end[48];
    snprintf(end, sizeof end, "[SR:end,sum=%04X,misses=0]", want);
    CHECK(strstr(sim_since_mark(), end) != NULL);
    g_h.tx_refuse = 0;
}

/* Switching motors off is never held up: not by a move, not by a motor that hasn't settled. */
static void proto_motors_off_always_taken(void)
{
    sim_setup(NULL);
    CHECK_EQ(sim_cmd("$H", 30000), 0);
    CHECK_EQ(sim_cmd("G01X200.000F1500", 100), 0);
    sim_run_ms(300);
    CHECK(mach_state() == MS_RUN);
    CHECK_EQ(sim_cmd("$300=0", 50), 0);
    int32_t u[N_MOTORS];
    sim_run_ms(5);
    mach_outputs(u);
    for (int m = 0; m < N_MOTORS; m++) CHECK_EQ(u[m], 0);
}

void test_protocol_all(void)
{
    RUN(proto_status_parses_as_the_app_expects);
    RUN(proto_lines_and_replies);
    RUN(proto_app_job_runs);
    RUN(proto_planner_count_is_true);
    RUN(proto_never_stops_answering);
    RUN(proto_hold_and_resume);
    RUN(proto_hold_lifts_the_pen);
    RUN(proto_reset_recovers_without_power_cycle);
    RUN(proto_blocked_axis_alarms);
    RUN(proto_homing_without_a_stop_fails);
    RUN(proto_homing_by_stall_is_repeatable);
    RUN(proto_tool_select);
    RUN(proto_pen_presses_without_alarm);
    RUN(proto_pen_down_does_not_dwell);
    RUN(proto_dwell_waits);
    RUN(proto_mat_load_and_unload);
    RUN(proto_mat_button_works_before_settling);
    RUN(proto_motors_off_dry_run);
    RUN(proto_openloop_polarity);
    RUN(proto_settings_persist);
    RUN(proto_missed_edges_are_reported);
    RUN(proto_encoder_fault_alarm);
    RUN(proto_robust_to_plant_mismatch);
    RUN(proto_stuck_at_rest_lets_go);
    RUN(proto_motors_off_always_taken);
    RUN(proto_pen_on_spring_holds_steady);
    RUN(proto_trace_records_and_sends);
    RUN(proto_holder_hover_drops_leftover_push);
    RUN(proto_i2c_finds_and_reads_a_device);
    RUN(proto_sensor_recording);
    RUN(proto_pin_survey_and_drive);
    sim_free();
}
