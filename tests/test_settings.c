#include "test.h"
#include "../core/numfmt.h"
#include "../core/settings.h"
#include "../core/nvstore.h"
#include "../sim/simhal.h"

static void num_parse(void)
{
    const char *p;
    int32_t v;
    p = "12.345"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, 12345); CHECK_EQ(*p, 0);
    p = "-0.5X"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, -500); CHECK_EQ(*p, 'X');
    p = "7"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, 7000);
    p = ".25"; CHECK(parse_fixed(&p, 2, &v)); CHECK_EQ(v, 25);
    p = "1.23456"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, 1235);   /* rounded */
    p = "-1.23449"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, -1234);
    p = "-1.2345"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, -1235);  /* half away from zero */
    p = "+3"; CHECK(parse_fixed(&p, 0, &v)); CHECK_EQ(v, 3);
    p = "-"; CHECK(!parse_fixed(&p, 3, &v));
    p = "."; CHECK(!parse_fixed(&p, 3, &v));
    p = "X"; CHECK(!parse_fixed(&p, 3, &v));
    p = "3000000"; CHECK(!parse_fixed(&p, 3, &v));      /* 3e9 does not fit */
    p = "2147483.647"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, 2147483647);
    p = "1.0000000000000000001"; CHECK(parse_fixed(&p, 3, &v)); CHECK_EQ(v, 1000);
}

static void num_format(void)
{
    char b[16];
    fmt_fixed(b, 12345, 3); CHECK_STR(b, "12.345");
    fmt_fixed(b, -5, 3); CHECK_STR(b, "-0.005");
    fmt_fixed(b, 0, 3); CHECK_STR(b, "0.000");
    fmt_fixed(b, 42, 0); CHECK_STR(b, "42");
    fmt_fixed(b, -42, 0); CHECK_STR(b, "-42");
    fmt_fixed(b, INT32_MIN, 0); CHECK_STR(b, "-2147483648");
    fmt_fixed(b, 7, 1); CHECK_STR(b, "0.7");
}

static void settings_basics(void)
{
    settings_defaults();
    /* Every default is inside its own range and every id is unique. */
    for (int i = 0; i < S_COUNT; i++) {
        CHECK(g_setting_info[i].def >= g_setting_info[i].min);
        CHECK(g_setting_info[i].def <= g_setting_info[i].max);
        for (int j = i + 1; j < S_COUNT; j++) CHECK(g_setting_info[i].id != g_setting_info[j].id);
    }
    CHECK_EQ(g_set[S_CPM_X], 94080);
    CHECK_EQ(settings_set_text(10, "3"), 0);
    CHECK_EQ(g_set[S_STATUS_MASK], 3);
    CHECK_EQ(settings_set_text(100, "95.5"), 0);
    CHECK_EQ(g_set[S_CPM_X], 95500);
    CHECK_EQ(settings_set_text(999, "1"), 3);
    CHECK_EQ(settings_set_text(10, "abc"), 2);
    CHECK_EQ(settings_set_text(10, "3x"), 2);
    CHECK_EQ(settings_set_text(10, "300"), 33);
    char buf[40];
    settings_format(buf, S_CPM_X); CHECK_STR(buf, "$100=95.500");
    settings_format(buf, S_STATUS_MASK); CHECK_STR(buf, "$10=3");
    uint32_t v = g_settings_version;
    CHECK_EQ(settings_set_text(10, "3"), 0);
    CHECK_EQ(g_settings_version, v);        /* unchanged value: no new version, no flash write */
}

static void nv_roundtrip_and_journal(void)
{
    simhal_reset();
    CHECK(!nv_load());                        /* blank flash: defaults */
    CHECK_EQ(g_set[S_STATUS_MASK], 1);

    for (int k = 1; k <= 40; k++) {
        char t[8];
        t[0] = (char)('0' + k % 10); t[1] = 0;
        settings_set_text(300, k % 2 ? "15" : "0");
        settings_set_text(10, t);
        CHECK(nv_save());
        int want = k % 10;
        settings_defaults();
        CHECK(nv_load());
        CHECK_EQ(g_set[S_STATUS_MASK], want);
        CHECK_EQ(g_set[S_ENABLE], k % 2 ? 15 : 0);
        CHECK_EQ(nv_sequence(), (uint32_t)k);
    }
    CHECK_EQ(g_sim.program_violations, 0);
    /* 40 saves in 8 slots: each page erased about 40 / 8 times, never more. */
    CHECK(g_sim.erases[0] + g_sim.erases[1] <= 40 / 4 + 1);
    CHECK(g_sim.erases[0] >= 4 && g_sim.erases[1] >= 4);
}

static void nv_power_cut_keeps_previous(void)
{
    simhal_reset();
    settings_defaults();
    settings_set_text(10, "2");
    CHECK(nv_save());
    settings_set_text(10, "3");
    g_sim.fail_next_program = true;          /* the cut comes halfway through */
    CHECK(!nv_save());
    CHECK(nv_load());
    CHECK_EQ(g_set[S_STATUS_MASK], 2);       /* the half-written record is ignored */
    settings_set_text(10, "3");
    CHECK(nv_save());                        /* and the next save skips the damaged slot */
    CHECK(nv_load());
    CHECK_EQ(g_set[S_STATUS_MASK], 3);
    CHECK_EQ(g_sim.program_violations, 0);
}

static void nv_unknown_and_out_of_range_ignored(void)
{
    simhal_reset();
    settings_defaults();
    settings_set_text(10, "2");
    CHECK(nv_save());
    /* Corrupt the stored value of $10 to something out of range, with a valid CRC: it is ignored. */
    uint32_t *r = (uint32_t *)(void *)g_sim.flash[0];
    for (uint32_t i = 0; i < r[2]; i++) if (r[4 + 2 * i] == 10) r[4 + 2 * i + 1] = 9999;
    r[3] = crc32_words(r, 3, 0);
    r[3] = crc32_words(r + 4, r[2] * 2, r[3]);
    CHECK(nv_load());
    CHECK_EQ(g_set[S_STATUS_MASK], 1);
}

void test_settings_all(void)
{
    RUN(num_parse);
    RUN(num_format);
    RUN(settings_basics);
    RUN(nv_roundtrip_and_journal);
    RUN(nv_power_cut_keeps_previous);
    RUN(nv_unknown_and_out_of_range_ignored);
}
