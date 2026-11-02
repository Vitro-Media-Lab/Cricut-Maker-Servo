#include "test.h"
#include "../core/gcode.h"

static gc_state_t fresh(void)
{
    gc_state_t s;
    memset(&s, 0, sizeof s);
    s.motion = 1;
    return s;
}

/* Parse and prepare one raw line against s; on success commit it. Returns the error code. */
static int run(gc_state_t *s, const char *raw, gc_action_t *act)
{
    char clean[LINE_MAX];
    gc_clean(raw, clean, sizeof clean);
    gc_line_t ln;
    int e = gc_parse(clean, &ln);
    if (e) return e;
    gc_state_t next;
    e = gc_prepare(&ln, s, &next, act);
    if (!e) *s = next;
    return e;
}

static void gcode_clean(void)
{
    char out[64];
    gc_clean("g01 x1.5 (move) y2 ; comment", out, sizeof out);
    CHECK_STR(out, "G01X1.5Y2");
    gc_clean("T0 ; home tool A", out, sizeof out);
    CHECK_STR(out, "T0");
    gc_clean("  \t\r\n", out, sizeof out);
    CHECK_STR(out, "");
    gc_clean("(only a comment)", out, sizeof out);
    CHECK_STR(out, "");
    gc_clean("G1X1234567890123", out, 8);
    CHECK_EQ(strlen(out), 7);
}

/* Exactly what Vitro Studio's Cricut writer and link send (cricut.ts, cricutLink.ts, live.ts, testPage.ts). */
static void gcode_app_lines(void)
{
    gc_state_t s = fresh();
    gc_action_t a;
    CHECK_EQ(run(&s, "G21", &a), 0); CHECK_EQ(a.kind, ACT_NONE); CHECK(!s.inches);
    CHECK_EQ(run(&s, "G90", &a), 0); CHECK(!s.relative);
    CHECK_EQ(run(&s, "T1", &a), 0); CHECK_EQ(a.kind, ACT_TOOL); CHECK_EQ(a.holder, 1); CHECK_EQ(s.holder, 1);
    CHECK_EQ(run(&s, "T0", &a), 0); CHECK_EQ(a.holder, 0);

    CHECK_EQ(run(&s, "G01X12.345F1500", &a), 0);
    CHECK_EQ(a.kind, ACT_MOVE);
    CHECK_EQ(a.target_um[0], 12345); CHECK_EQ(a.target_um[1], 0); CHECK_EQ(a.target_um[2], 0);
    CHECK_EQ(a.feed_ums, 25000);

    CHECK_EQ(run(&s, "G01Y67.890F2552", &a), 0);
    CHECK_EQ(a.target_um[0], 12345); CHECK_EQ(a.target_um[1], 67890);
    CHECK_EQ(a.feed_ums, 42533);              /* 2552 mm/min */

    CHECK_EQ(run(&s, "G01Z-8.500F1500", &a), 0);
    CHECK_EQ(a.target_um[2], -8500);
    CHECK_EQ(run(&s, "G01Z0F1500", &a), 0);
    CHECK_EQ(a.target_um[2], 0);

    CHECK_EQ(run(&s, "G01X1.000Y2.000Z-6.500F5000", &a), 0);
    CHECK_EQ(a.target_um[0], 1000); CHECK_EQ(a.target_um[1], 2000); CHECK_EQ(a.target_um[2], -6500);
    CHECK_EQ(a.feed_ums, 83333);

    /* jog: G91, a relative move, G90 */
    CHECK_EQ(run(&s, "G91", &a), 0); CHECK(s.relative);
    CHECK_EQ(run(&s, "G01X-1.000Y0.500F1500", &a), 0);
    CHECK_EQ(a.target_um[0], 0); CHECK_EQ(a.target_um[1], 2500);
    CHECK_EQ(run(&s, "G90", &a), 0);
    CHECK_EQ(run(&s, "G1Y0", &a), 0);           /* G1 without the zero, feed kept */
    CHECK_EQ(a.target_um[1], 0); CHECK_EQ(a.feed_ums, 25000);
}

/* What InkCut's CutcutGo profile sends, with 4 decimals and F10. */
static void gcode_inkcut_lines(void)
{
    gc_state_t s = fresh();
    gc_action_t a;
    CHECK_EQ(run(&s, "G01X0Y0F10", &a), 0);
    CHECK_EQ(a.feed_ums, 167);                 /* 10 mm/min, taken as written */
    CHECK_EQ(run(&s, "G01X10.12345Y0.00004", &a), 0);
    CHECK_EQ(a.target_um[0], 10123);           /* 10.12345 mm rounds to 10.123 */
    CHECK_EQ(a.target_um[1], 0);
    CHECK_EQ(run(&s, "G01Z-10F10", &a), 0);
    CHECK_EQ(a.target_um[2], -10000);
}

static void gcode_inches_and_rapids(void)
{
    gc_state_t s = fresh();
    gc_action_t a;
    CHECK_EQ(run(&s, "G20G0X1Y-0.5", &a), 0);
    CHECK(s.inches);
    CHECK_EQ(a.kind, ACT_MOVE);
    CHECK_EQ(a.feed_ums, 0);                   /* rapid */
    CHECK_EQ(a.target_um[0], 25400); CHECK_EQ(a.target_um[1], -12700);
    CHECK_EQ(run(&s, "G1X2F60", &a), 0);       /* 60 in/min = 25.4 mm/s */
    CHECK_EQ(a.feed_ums, 25400);
    CHECK_EQ(run(&s, "G21G4P0.25", &a), 0);
    CHECK_EQ(a.kind, ACT_DWELL); CHECK_EQ(a.dwell_ms, 250);
}

static void gcode_errors(void)
{
    gc_state_t s = fresh();
    gc_action_t a;
    CHECK_EQ(run(&s, "G1X5", &a), 22);          /* no feed yet */
    CHECK_EQ(s.pos_um[0], 0);                    /* nothing committed */
    CHECK_EQ(run(&s, "G2X1Y1I1", &a), 20);       /* arcs are not supported yet */
    CHECK_EQ(run(&s, "G92X0", &a), 20);
    CHECK_EQ(run(&s, "G0G1X1", &a), 21);
    CHECK_EQ(run(&s, "G1X1X2F100", &a), 25);
    CHECK_EQ(run(&s, "X", &a), 2);
    CHECK_EQ(run(&s, "G1X1.2.3F100", &a), 1);    /* ".3" is not a letter */
    CHECK_EQ(run(&s, "1", &a), 1);
    CHECK_EQ(run(&s, "T2", &a), 38);
    CHECK_EQ(run(&s, "T0.5", &a), 23);
    CHECK_EQ(run(&s, "T0X1", &a), 24);
    CHECK_EQ(run(&s, "G4", &a), 28);
    CHECK_EQ(run(&s, "G1F-5", &a), 4);
    CHECK_EQ(run(&s, "M0", &a), 20);
    CHECK_EQ(run(&s, "Q1", &a), 20);
    CHECK_EQ(run(&s, "M5M9M2", &a), 0);
    CHECK_EQ(run(&s, "N10G21", &a), 0);
}

static void gcode_state_report(void)
{
    gc_state_t s = fresh();
    gc_action_t a;
    run(&s, "G1F1500", &a);
    run(&s, "T1", &a);
    char buf[80];
    gc_format_state(buf, sizeof buf, &s);
    CHECK_STR(buf, "[GC:G1 G54 G17 G21 G90 G94 M5 M9 T1 F1500 S0]");
}

void test_gcode_all(void)
{
    RUN(gcode_clean);
    RUN(gcode_app_lines);
    RUN(gcode_inkcut_lines);
    RUN(gcode_inches_and_rapids);
    RUN(gcode_errors);
    RUN(gcode_state_report);
}
