#include "test.h"
#include "../core/planner.h"
#include "../core/settings.h"
#include "../core/fixed.h"
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static void setup(void)
{
    settings_defaults();
    g_rate_hz = 1000;
    for (int m = 0; m < N_MOTORS; m++) g_origin_cq8[m] = 0;
    plan_init();
}

static int32_t P[3];
static int line(double x, double y, double z, double feed_mm_min)
{
    P[0] = (int32_t)lround(x * 1000); P[1] = (int32_t)lround(y * 1000); P[2] = (int32_t)lround(z * 1000);
    return plan_line(P, (int32_t)lround(feed_mm_min * 1000 / 60), 0);
}

/* Blocks between tail and head, in order. */
static int blocks(plan_block_t **out)
{
    int n = 0;
    while (plan_peek(n)) { out[n] = plan_peek(n); n++; }
    return n;
}

static double vt_to_mms(uint32_t vt) { return vt / 65536.0 * g_rate_hz / 1000.0; }

static void planner_counts_and_conversions(void)
{
    setup();
    CHECK_EQ(plan_count(), 0);
    CHECK_EQ(plan_free(), 127);
    CHECK_EQ(line(10, 0, 0, 1500), 1);
    CHECK_EQ(plan_count(), 1);
    CHECK_EQ(plan_free(), 126);
    plan_block_t *b = plan_current();
    CHECK(b != NULL);
    CHECK_EQ(b->len_um, 10000);
    CHECK_EQ(b->entry_vt, 0);
    /* 10 mm at 94.080 counts/mm is 940.8 counts, Q8 */
    CHECK_EQ(b->end_cq8[0], 240845);
    CHECK_EQ(b->delta_cq8[0], 240845);
    CHECK_EQ(b->delta_cq8[1], 0);
    /* 1500 mm/min = 25 mm/s = 25 um per tick */
    CHECK_NEAR(vt_to_mms(b->nominal_vt), 25.0, 0.001);
    /* 800 mm/s^2 = 0.8 um per tick^2 */
    CHECK_NEAR(b->accel_at / 65536.0, 0.8, 0.0001);
    CHECK_EQ(line(10, 0, 0, 1500), 0);          /* zero length: dropped */
    CHECK_EQ(plan_count(), 1);
    CHECK_EQ(um_to_cq8(M_Y, 1000), 59679);       /* 233.12 counts/mm */
    CHECK_EQ(cq8_to_um(M_Y, 59679), 1000);
    CHECK_EQ(um_rel_to_cq8(M_ZB, -8500), -753070);
}

static void planner_axis_limits(void)
{
    setup();
    /* Y alone, asked for 60 m/min: held to $111 and $121 */
    double ry = g_set[S_RATE_Y] / 60.0, ay = g_set[S_ACC_Y] / 1000.0;
    double rx = g_set[S_RATE_X] / 60.0, ax = g_set[S_ACC_X] / 1000.0;
    line(0, 200, 0, 60000);
    plan_block_t *b = plan_current();
    CHECK_NEAR(vt_to_mms(b->nominal_vt), ry, 0.01);
    CHECK_NEAR(b->accel_at / 65536.0, ay, 0.001);
    /* Holder B's Z is limited by $113 and $123 */
    setup();
    P[0] = 0; P[1] = 0; P[2] = -8500;
    plan_line(P, 0, 1);
    b = plan_current();
    CHECK_EQ(b->zmotor, M_ZB);
    CHECK_NEAR(vt_to_mms(b->nominal_vt), 25.0, 0.01);
    CHECK(b->flags & BLK_ZONLY);
    /* a 45 degree move: each axis gets its own limit, the path gets the tighter */
    setup();
    line(100, 100, 0, 60000);
    b = plan_current();
    CHECK_NEAR(vt_to_mms(b->nominal_vt), (rx < ry ? rx : ry) * sqrt(2.0), 0.05);
    CHECK_NEAR(b->accel_at / 65536.0, (ax < ay ? ax : ay) * sqrt(2.0), 0.001);
}

static void planner_junctions(void)
{
    setup();
    line(50, 0, 0, 3000);
    line(100, 0, 0, 3000);      /* straight on */
    line(100, 50, 0, 3000);     /* 90 degree corner */
    line(100, 0, 0, 3000);      /* full reversal */
    line(100, 0, -5, 1500);     /* Z alone */
    line(150, 0, -5, 3000);
    plan_block_t *bl[PLANNER_SIZE];
    int n = blocks(bl);
    CHECK_EQ(n, 6);
    double nominal = 50.0;
    CHECK_NEAR(vt_to_mms(bl[1]->entry_vt), nominal, 0.05);         /* full speed through */
    /* corner: v^2 = a * d * sin(45)/(1 - sin(45)), a the tighter of the two blocks (Y), d = $11 */
    double a = g_set[S_ACC_Y] < g_set[S_ACC_X] ? g_set[S_ACC_Y] : g_set[S_ACC_X];
    double d = g_set[S_JUNCTION_DEV] / 1000.0, s = sin(M_PI / 4);
    double vj = sqrt(a * d * s / (1 - s));
    CHECK_NEAR(vt_to_mms(bl[2]->entry_vt), vj, 0.05);
    CHECK(vj > 4 && vj < 6);
    CHECK_EQ(bl[3]->entry_vt, 0);                                  /* reversal stops */
    CHECK_EQ(bl[4]->entry_vt, 0);                                  /* into a Z-only block */
    CHECK_EQ(bl[5]->entry_vt, 0);                                  /* and out of it */
}

/* Feasibility and the only-ever-rises property, over random paths. */
static void planner_random_properties(void)
{
    setup();
    unsigned seed = 7;
    double x = 0, y = 0, z = 0;
    uint32_t prev_entry[PLANNER_SIZE];
    for (int round = 0; round < 3000; round++) {
        seed = seed * 1103515245u + 12345u;
        int kind = (seed >> 16) % 10;
        if (kind == 0) z = z < 0 ? 0 : -8.5;
        else {
            double step = 0.05 + ((seed >> 8) % 1000) / 50.0;
            double ang = ((seed >> 4) % 360) * M_PI / 180;
            x += step * cos(ang); y += step * sin(ang);
            if (x < 0) x = -x;
            if (y < 0) y = -y;
        }
        double feed = 1500 + ((seed >> 3) % 4) * 1200;
        plan_block_t *bl[PLANNER_SIZE];
        int n = blocks(bl);
        for (int i = 0; i < n; i++) prev_entry[i] = bl[i]->entry_vt;
        int r = line(x, y, z, feed);
        if (r < 0) {
            /* full: let the "interrupt" retire a few blocks */
            for (int k = 0; k < 20; k++) plan_discard_current();
            continue;
        }
        n = blocks(bl);
        /* entries never fall when a block is added (old n - 1 blocks are the same blocks) */
        for (int i = 0; i < n - 1; i++) {
            if (bl[i]->entry_vt < prev_entry[i]) { CHECK(bl[i]->entry_vt >= prev_entry[i]); break; }
        }
        /* feasibility between neighbours, with a little slack for integer square roots */
        for (int i = 0; i + 1 < n; i++) {
            double e0 = (double)bl[i]->entry_vt, e1 = (double)bl[i + 1]->entry_vt;
            double g = 2.0 * bl[i]->accel_at * bl[i]->len_um * 65536.0;
            if (!(e1 * e1 <= e0 * e0 + g + 4 * e1 + 4)) { CHECK(e1 * e1 <= e0 * e0 + g + 4 * e1 + 4); break; }
            if (!(e0 * e0 <= e1 * e1 + g + 4 * e0 + 4 || i == 0)) { CHECK(0); break; }
            CHECK((uint64_t)bl[i + 1]->entry_vt * bl[i + 1]->entry_vt <= bl[i + 1]->max_entry_sq + 2u * bl[i + 1]->entry_vt + 1u);
            CHECK(bl[i + 1]->entry_vt <= bl[i + 1]->nominal_vt);
        }
        /* the newest block can always stop */
        double el = bl[n - 1]->entry_vt;
        CHECK(el * el <= 2.0 * bl[n - 1]->accel_at * bl[n - 1]->len_um * 65536.0 + 2 * el + 1);
    }
}

static void planner_full_and_clear(void)
{
    setup();
    for (int i = 1; i <= 127; i++) CHECK_EQ(line(i, 0, 0, 1500), 1);
    CHECK(plan_full());
    CHECK_EQ(plan_free(), 0);
    CHECK_EQ(line(200, 0, 0, 1500), -1);
    plan_discard_current();
    CHECK_EQ(plan_free(), 1);
    CHECK_EQ(line(200, 0, 0, 1500), 1);
    plan_clear();
    CHECK_EQ(plan_count(), 0);
    CHECK(plan_current() == NULL);
}

/* The counts chain: block ends are exact conversions, deltas add up, nothing drifts. */
static void planner_counts_chain(void)
{
    setup();
    int64_t sum[3] = {0, 0, 0};
    double x = 0, y = 0;
    for (int i = 0; i < 100; i++) {
        x += 0.0371 * (i % 7) + 0.013;
        y += 0.0293 * (i % 5) + 0.007;
        CHECK_EQ(line(x, y, 0, 3000), 1);
        plan_block_t *bl[PLANNER_SIZE];
        int n = blocks(bl);
        for (int k = 0; k < 3; k++) sum[k] += bl[n - 1]->delta_cq8[k];
    }
    plan_block_t *bl[PLANNER_SIZE];
    int n = blocks(bl);
    CHECK_EQ(sum[0], bl[n - 1]->end_cq8[0]);
    CHECK_EQ(sum[1], bl[n - 1]->end_cq8[1]);
    CHECK_EQ(bl[n - 1]->end_cq8[0], um_to_cq8(M_X, bl[n - 1]->target_um[0]));
}

void test_planner_all(void)
{
    RUN(planner_counts_and_conversions);
    RUN(planner_axis_limits);
    RUN(planner_junctions);
    RUN(planner_random_properties);
    RUN(planner_full_and_clear);
    RUN(planner_counts_chain);
}
