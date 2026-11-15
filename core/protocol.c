#include "protocol.h"
#include "config.h"
#include "gcode.h"
#include "planner.h"
#include "interp.h"
#include "machine.h"
#include "settings.h"
#include "nvstore.h"
#include "numfmt.h"
#include "encoder.h"
#include "fixed.h"
#include "hal.h"
#include "scope.h"
#include "i2c.h"
#include "sensrec.h"
#include <string.h>

/* ------------------------------------------------------------------ */
/* Byte rings                                                          */
/* ------------------------------------------------------------------ */

static uint8_t s_rx[RX_SIZE];
static uint16_t s_rx_head, s_rx_tail;
static bool s_rx_overflow;

static uint8_t s_tx[TX_SIZE];
static uint16_t s_tx_head, s_tx_tail;
static uint32_t s_tx_drop;

static void out_putc(char c)
{
    uint16_t n = (uint16_t)((s_tx_head + 1) % TX_SIZE);
    if (n == s_tx_tail) { s_tx_drop++; return; }
    s_tx[s_tx_head] = (uint8_t)c;
    s_tx_head = n;
}

void out_str(const char *s) { while (*s) out_putc(*s++); }
void out_line(const char *s) { out_str(s); out_str("\r\n"); }
uint32_t proto_tx_dropped(void) { return s_tx_drop; }

size_t proto_tx_pending(void) { return (size_t)((s_tx_head + TX_SIZE - s_tx_tail) % TX_SIZE); }

/* Copy up to max bytes without taking them: a USB write can be refused, and then they must
   still be there for the next try (taking them first lost 64 bytes at a time). */
size_t proto_tx_peek(uint8_t *buf, size_t max)
{
    size_t n = 0;
    uint16_t t = s_tx_tail;
    while (n < max && t != s_tx_head) {
        buf[n++] = s_tx[t];
        t = (uint16_t)((t + 1) % TX_SIZE);
    }
    return n;
}

void proto_tx_drop(size_t n)
{
    while (n-- && s_tx_tail != s_tx_head) s_tx_tail = (uint16_t)((s_tx_tail + 1) % TX_SIZE);
}

size_t proto_tx_take(uint8_t *buf, size_t max)
{
    size_t n = 0;
    while (n < max && s_tx_tail != s_tx_head) {
        buf[n++] = s_tx[s_tx_tail];
        s_tx_tail = (uint16_t)((s_tx_tail + 1) % TX_SIZE);
    }
    return n;
}

static int rx_used(void) { return (s_rx_head + RX_SIZE - s_rx_tail) % RX_SIZE; }

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

static char s_line[LINE_MAX];
static int s_len;
static bool s_line_long, s_in_paren, s_in_semi, s_last_cr;

static char s_pending[LINE_MAX];
static bool s_has_pending;
static int s_phase;               /* progress of a pending line that runs in steps */
static uint32_t s_t0;

static gc_state_t s_gc;
static bool s_status_req;
static bool s_resetting;          /* a Ctrl-X is being carried out: lines wait */
static uint32_t s_saved_version, s_dirty_since;
static uint8_t s_btn_stable, s_btn_raw, s_leds = 0xFF;
static uint32_t s_btn_change, s_power_since;
static bool s_power_fired;

#define R_OK 0
#define R_WAIT (-1)

/* ------------------------------------------------------------------ */
/* Formatting                                                          */
/* ------------------------------------------------------------------ */

static char *app(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }
static char *app_fix(char *p, int32_t v, int dec) { return p + fmt_fixed(p, v, dec); }

static void say(const char *a, const char *b)
{
    char buf[160], *p = buf;
    p = app(p, "[MSG:");
    p = app(p, a);
    if (b) p = app(p, b);
    app(p, "]");
    out_line(buf);
}

static const char *motor_name(int m)
{
    static const char *n[] = {"X", "Y", "Z (holder A)", "Z (holder B)", "accessory"};
    return m >= 0 && m <= 4 ? n[m] : "?";
}

static void greet(void)
{
    out_line("");
    out_line("Grbl 1.1h ['$' for help]");
    say(FW_NAME " " FW_VERSION " for Cricut Maker 1", 0);
    if (g_set[S_ENABLE] == 0) say("Motors are off ($300=0). $300=15 turns them on", 0);
}

static void status_report(void)
{
    char buf[256], *p = buf;
    int32_t pos[N_AXES];
    mach_position_um(pos);
    p = app(p, "<");
    p = app(p, mach_state_name());
    p = app(p, (g_set[S_STATUS_MASK] & 1) ? "|MPos:" : "|WPos:");
    for (int a = 0; a < N_AXES; a++) {
        if (a) p = app(p, ",");
        p = app_fix(p, pos[a], 3);
    }
    if (g_set[S_STATUS_MASK] & 2) {
        p = app(p, "|Bf:");
        p = app_fix(p, plan_free(), 0);
        p = app(p, ",");
        p = app_fix(p, RX_SIZE - 1 - rx_used(), 0);
    }
    p = app(p, "|FS:");
    p = app_fix(p, (int32_t)((uint64_t)mach_speed_ums() * 60 / 1000), 0);
    p = app(p, ",0");
    uint8_t b = s_btn_stable;
    if (b) {
        p = app(p, "|Pn:");
        if (b & VC_BTN_PAUSE) p = app(p, "H");
        if (b & VC_BTN_LOGO) p = app(p, "S");
        if (b & VC_BTN_LOAD) p = app(p, "U");
        if (b & VC_BTN_POWER) p = app(p, "O");
    }
    /* Missed encoder edges, per motor: never hidden. */
    uint32_t bad = 0;
    for (int m = 0; m < N_MOTORS; m++) bad |= g_enc[SETM(S_ENC_X, m)].invalid;
    if (bad) {
        p = app(p, "|Ec:");
        for (int m = 0; m < N_MOTORS; m++) {
            if (m) p = app(p, ",");
            p = app_fix(p, (int32_t)g_enc[SETM(S_ENC_X, m)].invalid, 0);
        }
    }
    if (g_set[S_STATUS_MASK] & 4) {
        int32_t e[N_MOTORS], u[N_MOTORS];
        mach_errors_um(e);
        mach_outputs(u);
        p = app(p, "|Fe:");
        for (int m = 0; m < N_MOTORS; m++) { if (m) p = app(p, ","); p = app_fix(p, e[m], 3); }
        p = app(p, "|Pw:");
        for (int m = 0; m < N_MOTORS; m++) {
            if (m) p = app(p, ",");
            p = app_fix(p, (int32_t)((int64_t)u[m] * 1000 / DUTY_FULL), 1);
        }
    }
    app(p, ">");
    out_line(buf);
}

static void report_settings(void)
{
    char buf[40];
    for (int i = 0; i < S_COUNT; i++) {
        settings_format(buf, i);
        out_line(buf);
    }
}

static void report_encoders(void)
{
    char buf[200], *p = buf;
    p = app(p, "[ENC:");
    for (int c = 0; c < N_ENC; c++) {
        if (c) p = app(p, "|");
        p = app_fix(p, c, 0);
        p = app(p, "=");
        p = app_fix(p, g_enc[c].count, 0);
        p = app(p, ",");
        p = app_fix(p, (int32_t)g_enc[c].invalid, 0);
        p = app(p, ",");
        p = app_fix(p, (int32_t)g_enc[c].guessed, 0);
    }
    app(p, "]");
    out_line(buf);
}

static void report_servos(void)
{
    int32_t e[N_MOTORS], u[N_MOTORS];
    mach_errors_um(e);
    mach_outputs(u);
    for (int m = 0; m < N_MOTORS; m++) {
        char buf[200], *p = buf;
        p = app(p, "[SRV:");
        p = app(p, motor_name(m));
        p = app(p, ":on=");
        p = app_fix(p, (g_set[S_ENABLE] >> m) & 1, 0);
        p = app(p, ",homed=");
        p = app_fix(p, mach_homed(m), 0);
        p = app(p, ",path=");
        p = app_fix(p, cq8_to_um(m, g_path_cq8[m]), 3);
        p = app(p, ",act=");
        p = app_fix(p, cq8_to_um(m, g_act_cq8[m]), 3);
        p = app(p, ",err=");
        p = app_fix(p, e[m], 3);
        p = app(p, ",pwm=");
        p = app_fix(p, (int32_t)((int64_t)u[m] * 1000 / DUTY_FULL), 1);
        p = app(p, "%]");
        out_line(buf);
    }
    char buf[80], *p = buf;
    p = app(p, "[SRV:z-wait timeouts=");
    p = app_fix(p, (int32_t)interp_z_timeouts(), 0);
    p = app(p, ",tx dropped=");
    p = app_fix(p, (int32_t)s_tx_drop, 0);
    app(p, "]");
    out_line(buf);
    /* How much of each control tick the loop uses: last tick, and the peak since the last $D. */
    uint32_t last, peak;
    hal_tick_load(&last, &peak);
    p = buf;
    p = app(p, "[LOAD:tick=");
    p = app_fix(p, (int32_t)last, 1);
    p = app(p, "%,peak=");
    p = app_fix(p, (int32_t)peak, 1);
    app(p, "%]");
    out_line(buf);
}

static void reply(int r)
{
    if (r == R_OK) { out_line("ok"); return; }
    char buf[16], *p = buf;
    p = app(p, "error:");
    app_fix(p, r, 0);
    out_line(buf);
}

/* ------------------------------------------------------------------ */
/* Commands                                                            */
/* ------------------------------------------------------------------ */

static void take_sync(void)
{
    if (plan_count() != 0 || interp_busy()) return;
    int32_t path[N_MOTORS], pos[N_AXES];
    if (!mach_take_sync(path, pos)) return;
    plan_sync(pos, path);
    memcpy(s_gc.pos_um, pos, sizeof pos);
}

/* Wait for the machine to be still and empty (the GRBL "sync" of T, G4, $H). */
static bool synced(void) { return mach_idle() && !s_resetting; }

/* ------------------------------------------------------------------ */
/* Recordings of the control loop (scope.h)                            */
/* ------------------------------------------------------------------ */

/* $TR=mask,ms[,every]: starts at once, alongside whatever is running. */
static int trace_start(const char *p)
{
    int32_t mask, ms, every = 1;
    if (!parse_fixed(&p, 0, &mask) || *p++ != ',' || !parse_fixed(&p, 0, &ms)) return 2;
    if (*p == ',') { p++; if (!parse_fixed(&p, 0, &every)) return 2; }
    if (*p) return 2;
    if (mask < 1 || mask > 15 || ms < 1 || every < 1 || every > 1000) return 33;
    uint32_t n = (uint32_t)(((uint64_t)ms * g_rate_hz / 1000u + (uint32_t)every - 1) / (uint32_t)every);
    if (n == 0) n = 1;
    uint32_t cap = scope_capacity((uint8_t)mask);
    if (n > cap) {
        /* Not refused: recorded as long as it fits, and said so. */
        char buf[64], *q = buf;
        q = app(q, "Recording ");
        q = app_fix(q, (int32_t)((uint64_t)cap * (uint32_t)every * 1000u / g_rate_hz), 0);
        app(q, " ms, all that fits for these motors");
        say(buf, 0);
        n = cap;
    }
    scope_start((uint8_t)mask, n, (uint16_t)every);
    return R_OK;
}

static char *app_hex4(char *p, uint16_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    for (int i = 3; i >= 0; i--) *p++ = hx[(v >> (4 * i)) & 15];
    *p = 0;
    return p;
}

#define TRACE_LINE_WORDS 64

/* $TR: waits for the recording to finish, then sends it a line at a time, as USB takes it. */
static int trace_send(void)
{
    static uint32_t pos;
    static uint16_t sum;
    if (scope_running()) return R_WAIT;
    uint32_t words = scope_words();
    const uint16_t *d = scope_data();
    if (s_phase == 0) {
        if (words == 0) { say("Nothing recorded yet: $TR=mask,ms[,every] records", 0); return R_OK; }
        uint8_t mask = scope_mask();
        char buf[160], *p = buf;
        p = app(p, "[TR:mask=");
        p = app_fix(p, mask, 0);
        p = app(p, ",every=");
        p = app_fix(p, scope_every(), 0);
        p = app(p, ",hz=");
        p = app_fix(p, (int32_t)g_rate_hz, 0);
        p = app(p, ",n=");
        p = app_fix(p, (int32_t)scope_samples(), 0);
        p = app(p, ",words=");
        p = app_fix(p, (int32_t)words, 0);
        p = app(p, ",cpm=");
        bool first = true;
        for (int m = 0; m < N_MOTORS; m++) {
            if (!((mask >> m) & 1)) continue;
            if (!first) p = app(p, "/");
            p = app_fix(p, SETM(S_CPM_X, m), 3);
            first = false;
        }
        app(p, "]");
        out_line(buf);
        pos = 0;
        sum = 0;
        s_phase = 1;
    }
    char buf[8 + 4 * TRACE_LINE_WORDS], *p;
    while (pos < words && TX_SIZE - 1 - proto_tx_pending() >= sizeof buf + 2) {
        p = app(buf, "[TRD:");
        for (int i = 0; i < TRACE_LINE_WORDS && pos < words; i++, pos++) {
            p = app_hex4(p, d[pos]);
            sum = (uint16_t)(sum + d[pos]);
        }
        app(p, "]");
        out_line(buf);
    }
    if (pos < words) return R_WAIT;
    p = app(buf, "[TR:end,sum=");
    p = app_hex4(p, sum);
    app(p, "]");
    out_line(buf);
    return R_OK;
}

/* ------------------------------------------------------------------ */
/* The head's two-wire bus (i2c.h), to find the carriage's sensor      */
/* ------------------------------------------------------------------ */

static bool s_pullups;

static char *app_hex2(char *p, uint8_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    *p++ = hx[v >> 4];
    *p++ = hx[v & 15];
    *p = 0;
    return p;
}

/* A number in hex (0x optional), up to 0xFF; false if there is none. */
static bool parse_hex8(const char **pp, uint8_t *out)
{
    const char *p = *pp;
    if (p[0] == '0' && p[1] == 'X') p += 2;
    uint32_t v = 0;
    int n = 0;
    for (;; p++, n++) {
        char c = *p;
        int d = c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
        if (d < 0) break;
        v = v * 16 + (uint32_t)d;
        if (v > 0xFF) return false;
    }
    if (n == 0) return false;
    *out = (uint8_t)v;
    *pp = p;
    return true;
}

static char *bus_lines(char *p)
{
    uint8_t r = hal_i2c_read();
    p = app(p, "SCL ");
    p = app_fix(p, r & 1, 0);
    p = app(p, ", SDA ");
    p = app_fix(p, (r >> 1) & 1, 0);
    return app(p, s_pullups ? ", MCU pull-ups on" : ", MCU pull-ups off");
}

/* Both lines released and high; if not, try the MCU's own pull-ups and say so. */
static bool bus_ready(void)
{
    if (i2c_idle()) return true;
    if (!s_pullups) {
        s_pullups = true;
        hal_i2c_pullups(true);
        hal_delay_us(50);
        if (i2c_idle()) { say("The bus had no pull-ups: the MCU's own are on now", 0); return true; }
    }
    char buf[96], *p = buf;
    p = app(p, "[I2C:bus stuck low: ");
    app(bus_lines(p), "]");
    out_line(buf);
    return false;
}

/* $I2C: every 7-bit address that answers. */
static int bus_scan(void)
{
    char buf[200], *p = buf;
    p = app(p, "[I2C:idle ");
    app(bus_lines(p), "]");
    out_line(buf);
    if (!bus_ready()) return R_OK;
    p = app(buf, "[I2C:found");
    int n = 0;
    for (int a = 0x08; a <= 0x77; a++) {
        if (!i2c_probe((uint8_t)a)) continue;
        p = app(p, n ? "," : " ");
        p = app_hex2(p, (uint8_t)a);
        if (++n >= 30) break;
    }
    if (!n) p = app(p, " none");
    app(p, "]");
    out_line(buf);
    return R_OK;
}

/* $I2C=addr,reg,n (hex): n bytes from register reg; $I2C=addr,,n reads with no register first. */
static int bus_read(const char *p)
{
    uint8_t addr, reg = 0, n;
    bool has_reg;
    if (!parse_hex8(&p, &addr) || *p++ != ',') return 2;
    has_reg = *p != ',';
    if (has_reg && !parse_hex8(&p, &reg)) return 2;
    if (*p++ != ',' || !parse_hex8(&p, &n) || *p) return 2;
    if (addr > 0x7F || n < 1 || n > 32) return 33;
    if (!bus_ready()) return R_OK;
    uint8_t b[32];
    bool ok = has_reg ? i2c_read_reg(addr, reg, b, n) : i2c_read(addr, b, n);
    char buf[160], *q = buf;
    q = app(q, "[I2C:");
    q = app_hex2(q, addr);
    if (has_reg) { q = app(q, " "); q = app_hex2(q, reg); }
    if (!ok) { app(q, " no answer]"); out_line(buf); return R_OK; }
    q = app(q, ":");
    for (int i = 0; i < n; i++) { q = app(q, " "); q = app_hex2(q, b[i]); }
    app(q, "]");
    out_line(buf);
    return R_OK;
}

/* $I2CW=addr,reg,b1,b2,... (hex): write bytes from register reg on. */
static int bus_write(const char *p)
{
    uint8_t addr, reg, b[16];
    int n = 0;
    if (!parse_hex8(&p, &addr) || *p++ != ',' || !parse_hex8(&p, &reg)) return 2;
    while (*p == ',') {
        p++;
        if (n >= 16 || !parse_hex8(&p, &b[n])) return 2;
        n++;
    }
    if (*p) return 2;
    if (addr > 0x7F) return 33;
    if (!bus_ready()) return R_OK;
    bool ok = i2c_write_reg(addr, reg, b, n);
    char buf[48], *q = buf;
    q = app(q, "[I2C:");
    q = app_hex2(q, addr);
    q = app(q, " ");
    q = app_hex2(q, reg);
    app(q, ok ? " written]" : " no answer]");
    out_line(buf);
    return R_OK;
}

/* $PINS: the head connector's unidentified lines, as they read. */
static int unknown_pins(void)
{
    uint32_t v = hal_unknown_pins();
    char buf[64], *p = buf;
    p = app(p, "[PINS:RB14 ");
    p = app_fix(p, (int32_t)(v & 1), 0);
    p = app(p, ", RD8 ");
    p = app_fix(p, (int32_t)((v >> 1) & 1), 0);
    p = app(p, ", RD9 ");
    p = app_fix(p, (int32_t)((v >> 2) & 1), 0);
    app(p, "]");
    out_line(buf);
    return R_OK;
}

/*
 * $PINS=low[,high[,ms]]: pull the unidentified lines in `low` (bit 0 RB14, 1 RD8, 2 RD9) low
 * and drive those in `high` high, the rest left as inputs; with ms, all are let go again that
 * many ms later (at most 5000). To find which line switches the carriage's light on.
 */
static uint32_t s_pins_until;
static bool s_pins_timed;

static int unknown_drive(const char *p)
{
    int32_t low, high = 0, ms = 0;
    if (!parse_fixed(&p, 0, &low)) return 2;
    if (*p == ',') { p++; if (!parse_fixed(&p, 0, &high)) return 2; }
    if (*p == ',') { p++; if (!parse_fixed(&p, 0, &ms)) return 2; }
    if (*p) return 2;
    if (low < 0 || low > 7 || high < 0 || high > 7 || (low & high) || ms < 0 || ms > 5000) return 33;
    hal_unknown_drive((uint32_t)low, (uint32_t)high);
    s_pins_timed = ms > 0 && (low | high);
    s_pins_until = hal_millis() + (uint32_t)ms;
    return unknown_pins();
}

static void unknown_timeout(void)
{
    if (s_pins_timed && (int32_t)(hal_millis() - s_pins_until) >= 0) {
        s_pins_timed = false;
        hal_unknown_drive(0, 0);
        out_line("[PINS:let go]");
    }
}

/* $SURVEY: each spare pin (hal_pin_survey), as it reads, and what holds it there. */
static int pin_survey(void)
{
    /* one pin a line, as the output has room (all at once overflowed it) */
    while (s_phase < hal_pin_count()) {
        if (TX_SIZE - 1 - proto_tx_pending() < 100) return R_WAIT;
        int i = s_phase++;
        uint8_t v = hal_pin_survey(i);
        char buf[96], *p = buf;
        p = app(p, "[PIN:");
        p = app(p, hal_pin_name(i));
        p = app(p, (v & 0x10) ? (v & 0x20 ? " out high" : " out low") : " in");
        p = app(p, ", reads ");
        p = app_fix(p, v & 1, 0);
        p = app(p, ", pull-down ");
        p = app_fix(p, (v >> 1) & 1, 0);
        p = app(p, ", pull-up ");
        p = app_fix(p, (v >> 2) & 1, 0);
        uint8_t r = v & 7;
        p = app(p, r == 7 ? ": held high]" : r == 0 ? ": held low]" : r == 4 ? ": floats]" : r == 5 ? ": floats high]" : ": odd]");
        out_line(buf);
    }
    return R_OK;
}

/* $PIN=name,level[,ms]: drive a spare pin low (0) or high (1), or let it go (-1); with ms, let go
   again after that long (up to 5000). */
static int s_pin_timed = -1;
static uint32_t s_pin_until;

static int pin_drive(const char *p)
{
    char name[8];
    int n = 0;
    while (*p && *p != ',' && n < 7) name[n++] = *p++;
    name[n] = 0;
    int32_t level, ms = 0;
    if (*p++ != ',' || !parse_fixed(&p, 0, &level)) return 2;
    if (*p == ',') { p++; if (!parse_fixed(&p, 0, &ms)) return 2; }
    if (*p) return 2;
    int i;
    for (i = 0; i < hal_pin_count(); i++) if (!strcmp(name, hal_pin_name(i))) break;
    if (i == hal_pin_count()) { say("Not a spare pin: ", name); return 3; }
    if (level < -1 || level > 1 || ms < 0 || ms > 5000) return 33;
    if (s_pin_timed >= 0 && s_pin_timed != i) hal_pin_drive(s_pin_timed, -1);
    hal_pin_drive(i, (int)level);
    s_pin_timed = level >= 0 && ms > 0 ? i : -1;
    s_pin_until = hal_millis() + (uint32_t)ms;
    char buf[48], *q = buf;
    q = app(q, "[PIN:");
    q = app(q, name);
    app(q, level < 0 ? " let go]" : level ? " high]" : " low]");
    out_line(buf);
    return R_OK;
}

static void pin_timeout(void)
{
    if (s_pin_timed >= 0 && (int32_t)(hal_millis() - s_pin_until) >= 0) {
        char buf[48], *q = buf;
        q = app(q, "[PIN:");
        q = app(q, hal_pin_name(s_pin_timed));
        app(q, " let go]");
        hal_pin_drive(s_pin_timed, -1);
        s_pin_timed = -1;
        out_line(buf);
    }
}

/* $SR=ms[,every[,addr[,reg]]]: ms, every decimal; addr, reg hex. */
static int sensor_start(const char *p)
{
    int32_t ms, every = 7;
    uint8_t addr = 0x44, reg = 0x09;
    if (!parse_fixed(&p, 0, &ms)) return 2;
    if (*p == ',') { p++; if (!parse_fixed(&p, 0, &every)) return 2; }
    if (*p == ',') { p++; if (!parse_hex8(&p, &addr)) return 2; }
    if (*p == ',') { p++; if (!parse_hex8(&p, &reg)) return 2; }
    if (*p) return 2;
    if (ms < 1 || ms > 600000 || every < 1 || every > 10000 || addr > 0x7F) return 33;
    uint32_t n = (uint32_t)ms / (uint32_t)every + 1;
    if (n > sr_capacity()) {
        char buf[64], *q = buf;
        q = app(q, "Recording at most ");
        q = app_fix(q, (int32_t)(sr_capacity() * (uint32_t)every), 0);
        app(q, " ms at this rate (1024 samples)");
        say(buf, 0);
    }
    if (!bus_ready()) return R_OK;
    sr_start((uint32_t)ms, (uint32_t)every, addr, reg);
    return R_OK;
}

/* $SR: waits for the recording to finish, then sends it a line at a time, as USB takes it. */
static int sensor_send(void)
{
    static uint32_t pos;
    static uint16_t sum;
    if (sr_running()) return R_WAIT;
    uint32_t words = sr_words();
    const uint16_t *d = sr_data();
    char buf[8 + 4 * TRACE_LINE_WORDS], *p;
    if (s_phase == 0) {
        if (words == 0) { say("Nothing recorded yet: $SR=ms[,every[,addr[,reg]]] records", 0); return R_OK; }
        p = app(buf, "[SR:n=");
        p = app_fix(p, (int32_t)(words / SR_PER), 0);
        p = app(p, ",every=");
        p = app_fix(p, (int32_t)sr_every(), 0);
        p = app(p, ",words=");
        p = app_fix(p, (int32_t)words, 0);
        app(p, "]");
        out_line(buf);
        pos = 0;
        sum = 0;
        s_phase = 1;
    }
    while (pos < words && TX_SIZE - 1 - proto_tx_pending() >= sizeof buf + 2) {
        p = app(buf, "[SRD:");
        for (int i = 0; i < TRACE_LINE_WORDS && pos < words; i++, pos++) {
            p = app_hex4(p, d[pos]);
            sum = (uint16_t)(sum + d[pos]);
        }
        app(p, "]");
        out_line(buf);
    }
    if (pos < words) return R_WAIT;
    p = app(buf, "[SR:end,sum=");
    p = app_hex4(p, sum);
    p = app(p, ",misses=");
    p = app_fix(p, (int32_t)sr_misses(), 0);
    app(p, "]");
    out_line(buf);
    return R_OK;
}

static int exec_system(const char *l)
{
    mstate_t st = mach_state();
    if (!strcmp(l, "$")) {
        out_line("[HLP:$$ $# $G $I $X $H $MAT $E $D $OL=motor,duty,ms $TR=mask,ms[,every] $TR $I2C $I2C=addr,reg,n $I2CW=addr,reg,bytes $PINS $PINS=low[,high[,ms]] $SURVEY $PIN=name,level[,ms] $LIGHT=0|1 $SR=ms[,every[,addr[,reg]]] $SR $N=value $RST=$ $SLP ? ! ~ ctrl-x]");
        return R_OK;
    }
    if (!strcmp(l, "$$")) { report_settings(); return R_OK; }
    if (!strcmp(l, "$G")) {
        char buf[80];
        gc_format_state(buf, sizeof buf, &s_gc);
        out_line(buf);
        return R_OK;
    }
    if (!strcmp(l, "$I")) {
        out_line("[VER:1.1h." FW_NAME "-" FW_VERSION ":]");
        char buf[40], *p = buf;
        p = app(p, "[OPT:,");
        p = app_fix(p, PLANNER_USABLE, 0);
        p = app(p, ",");
        p = app_fix(p, RX_SIZE - 1, 0);
        app(p, "]");
        out_line(buf);
        return R_OK;
    }
    if (!strcmp(l, "$#")) {
        out_line("[G54:0.000,0.000,0.000]");
        out_line("[G92:0.000,0.000,0.000]");
        out_line("[TLO:0.000]");
        return R_OK;
    }
    if (!strcmp(l, "$E")) { report_encoders(); return R_OK; }
    if (!strcmp(l, "$D")) { report_servos(); return R_OK; }
    if (!strcmp(l, "$X")) {
        if (s_phase == 0) {
            if (st != MS_ALARM) return R_OK;
            mach_unlock();
            s_phase = 1;
            return R_WAIT;
        }
        if (mach_request_pending() || mach_state() == MS_ALARM) return R_WAIT;
        say("Caution: Unlocked", 0);
        return R_OK;
    }
    if (!strcmp(l, "$H")) {
        if (s_phase == 0) {
            if (st != MS_ALARM && !synced()) return R_WAIT;
            if (!mach_home()) return R_WAIT;
            s_phase = 1;
            return R_WAIT;
        }
        if (mach_request_pending() || mach_state() == MS_HOME) return R_WAIT;
        if (mach_state() == MS_ALARM) return 9;
        return mach_idle() ? R_OK : R_WAIT;     /* answered once it has settled */
    }
    if (!strcmp(l, "$MAT")) {
        if (st == MS_ALARM) return 9;
        if (s_phase == 0) {
            if (!synced()) return R_WAIT;
            if (!mach_mat()) return 9;
            s_phase = 1;
            return R_WAIT;
        }
        if (mach_request_pending() || mach_state() == MS_LOAD) return R_WAIT;
        return mach_idle() ? R_OK : R_WAIT;
    }
    if (!strncmp(l, "$OL=", 4)) {
        const char *p = l + 4;
        int32_t m, duty, ms;
        if (!parse_fixed(&p, 0, &m) || *p++ != ',' || !parse_fixed(&p, 3, &duty) || *p++ != ',' ||
            !parse_fixed(&p, 0, &ms) || *p) return 2;
        if (m < 0 || m > 4 || duty < -30000 || duty > 30000 || ms < 1 || ms > 500) return 33;
        if (st == MS_ALARM) return 9;
        if (s_phase == 0) {
            if (!synced()) return R_WAIT;
            if (!mach_openloop((int)m, duty, (uint32_t)ms)) return R_WAIT;
            s_phase = 1;
            return R_WAIT;
        }
        if (mach_request_pending() || mach_state() == MS_OPENLOOP) return R_WAIT;
        return R_OK;
    }
    if (!strcmp(l, "$SLP")) {
        mach_reset(true);
        s_resetting = true;
        return R_OK;
    }
    if (!strncmp(l, "$RST=", 5)) {
        if (strcmp(l + 5, "$") && strcmp(l + 5, "*") && strcmp(l + 5, "#")) return 3;
        if (st != MS_ALARM && !synced()) return R_WAIT;
        settings_defaults();
        mach_apply_settings();
        say("Settings restored to defaults", 0);
        return R_OK;
    }
    if (!strcmp(l, "$I2C")) return bus_scan();
    if (!strncmp(l, "$I2C=", 5)) return bus_read(l + 5);
    if (!strncmp(l, "$I2CW=", 6)) return bus_write(l + 6);
    if (!strcmp(l, "$PINS")) return unknown_pins();
    if (!strncmp(l, "$PINS=", 6)) return unknown_drive(l + 6);
    if (!strcmp(l, "$SURVEY")) return pin_survey();
    if (!strcmp(l, "$LIGHT=1") || !strcmp(l, "$LIGHT=0")) {
        hal_light(l[7] == '1');
        out_line(l[7] == '1' ? "[LIGHT:on]" : "[LIGHT:off]");
        return R_OK;
    }
    if (!strncmp(l, "$PIN=", 5)) return pin_drive(l + 5);
    if (!strncmp(l, "$SR=", 4)) return sensor_start(l + 4);
    if (!strcmp(l, "$SR")) return sensor_send();
    if (!strncmp(l, "$TR=", 4)) return trace_start(l + 4);
    if (!strcmp(l, "$TR")) return trace_send();
    /* $N=value */
    const char *p = l + 1;
    int32_t id;
    if (!parse_fixed(&p, 0, &id) || *p != '=') return 3;
    if (settings_find((int)id) < 0) return 3;
    /*
     * $10 only shapes reports and $300 switches motors on or off: both are taken at once
     * (switching a motor off must always work). Anything else waits until nothing is
     * queued or running; a motor still settling doesn't hold it up.
     */
    if (id != 10 && id != 300 && st != MS_ALARM && (!mach_quiet() || s_resetting)) return R_WAIT;
    int e = settings_set_text((int)id, p + 1);
    if (e == 33) {
        int i = settings_find((int)id);
        char buf[64], *q = buf;
        q = app(q, "Allowed range ");
        q = app_fix(q, g_setting_info[i].min, g_setting_info[i].dec);
        q = app(q, " to ");
        app_fix(q, g_setting_info[i].max, g_setting_info[i].dec);
        say(buf, 0);
    }
    if (e) return e;
    if (g_setting_info[settings_find((int)id)].flags & SET_FLAG_REBOOT) say("Takes effect after a restart", 0);
    mach_apply_settings();
    return R_OK;
}

static int exec_gcode(const char *l)
{
    if (mach_state() == MS_ALARM) return 9;
    gc_line_t ln;
    int e = gc_parse(l, &ln);
    if (e) return e;
    gc_state_t next;
    gc_action_t act;
    e = gc_prepare(&ln, &s_gc, &next, &act);
    if (e) return e;

    switch (act.kind) {
    case ACT_NONE:
        break;
    case ACT_MOVE:
        if (!mach_motion_allowed() || s_resetting) return R_WAIT;
        if (g_set[S_SOFT_LIMITS]) {
            int zm = next.holder ? M_ZB : M_ZA;
            if (mach_homed(M_X) && (act.target_um[AX_X] < -500 || act.target_um[AX_X] > g_set[S_TRAVEL_X] * 1000)) return 15;
            if (mach_homed(zm) && (act.target_um[AX_Z] < -g_set[S_DEPTH_Z] || act.target_um[AX_Z] > g_set[S_HOME_PULLOFF])) return 15;
        }
        if (plan_full()) return R_WAIT;
        plan_line(act.target_um, act.feed_ums, next.holder);
        break;
    case ACT_DWELL:
        if (s_phase == 0) {
            if (!synced()) return R_WAIT;
            s_t0 = hal_millis();
            s_phase = 1;
        }
        if ((uint32_t)(hal_millis() - s_t0) < (uint32_t)act.dwell_ms) return R_WAIT;
        break;
    case ACT_TOOL:
        if (!synced()) return R_WAIT;
        mach_set_holder(act.holder);
        break;
    }
    s_gc = next;
    if (act.kind == ACT_TOOL) take_sync();
    return R_OK;
}

static int exec_line(const char *l)
{
    if (s_rx_overflow) { s_rx_overflow = false; say("Input overflow: bytes were lost", 0); return 11; }
    if (l[0] == 0) return R_OK;
    if (l[0] == '$') return exec_system(l);
    return exec_gcode(l);
}

/* Take the next complete line from the input ring into s_pending. */
static bool next_line(void)
{
    while (s_rx_tail != s_rx_head) {
        char c = (char)s_rx[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1) % RX_SIZE);
        if (c == '\n' && s_last_cr) { s_last_cr = false; continue; }
        s_last_cr = (c == '\r');
        if (c == '\n' || c == '\r') {
            bool too_long = s_line_long;
            s_line[s_len] = 0;
            memcpy(s_pending, s_line, (size_t)s_len + 1);
            s_len = 0;
            s_line_long = s_in_paren = s_in_semi = false;
            s_has_pending = true;
            s_phase = 0;
            if (too_long) { reply(11); s_has_pending = false; continue; }
            return true;
        }
        if (s_in_semi) continue;
        if (s_in_paren) { if (c == ')') s_in_paren = false; continue; }
        if (c == '(') { s_in_paren = true; continue; }
        if (c == ';') { s_in_semi = true; continue; }
        if ((unsigned char)c <= ' ') continue;
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        if (s_len < LINE_MAX - 1) s_line[s_len++] = c;
        else s_line_long = true;
    }
    return false;
}

/* ------------------------------------------------------------------ */
/* Realtime input, events, buttons                                     */
/* ------------------------------------------------------------------ */

static void ctrl_x(void)
{
    mach_reset(false);
    s_resetting = true;
    s_rx_head = s_rx_tail = 0;
    s_len = 0;
    s_line_long = s_in_paren = s_in_semi = false;
    s_has_pending = false;
    s_phase = 0;
}

void proto_rx(const uint8_t *data, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        uint8_t c = data[i];
        switch (c) {
        case '?': s_status_req = true; continue;
        case '!': mach_hold(); continue;
        case '~': mach_resume(); continue;
        case 0x18: ctrl_x(); continue;
        default: break;
        }
        if (c >= 0x80) continue;     /* GRBL's extended realtime bytes: none supported yet */
        uint16_t nx = (uint16_t)((s_rx_head + 1) % RX_SIZE);
        if (nx == s_rx_tail) { s_rx_overflow = true; continue; }
        s_rx[s_rx_head] = c;
        s_rx_head = nx;
    }
}

static void handle_events(void)
{
    mev_t ev;
    char num[16];
    while (mach_poll_event(&ev)) {
        switch (ev.code) {
        case EV_FLUSH:
            plan_clear();
            mach_flush_done();
            break;
        case EV_ALARM_FOLLOWING: {
            char buf[80], *p = buf;
            p = app(p, "Following error on ");
            p = app(p, motor_name(ev.motor));
            p = app(p, " (");
            p = app_fix(p, ev.value, 3);
            app(p, " mm): stalled or blocked");
            say(buf, 0);
            out_line("ALARM:1");
            break;
        }
        case EV_ALARM_ENCODER: {
            char buf[96], *p = buf;
            p = app(p, "Encoder on ");
            p = app(p, motor_name(ev.motor));
            p = app(p, " is missing edges (");
            p = app_fix(p, ev.value, 0);
            app(p, " in 100 ms): check its wiring and the interrupt");
            say(buf, 0);
            out_line("ALARM:1");
            break;
        }
        case EV_ALARM_HOMING:
            say("Homing found no stop on ", motor_name(ev.motor));
            out_line("ALARM:9");
            break;
        case EV_STOPPED:
            if (s_resetting) { s_resetting = false; greet(); }
            break;
        case EV_LOADED:
            say(ev.value ? "Mat loaded" : "Mat unloaded", 0);
            break;
        case EV_OPENLOOP: {
            char buf[64], *p = buf;
            p = app(p, "[OL:");
            p = app(p, motor_name(ev.motor));
            p = app(p, ",");
            fmt_fixed(num, ev.value, 0);
            p = app(p, num);
            app(p, "]");
            out_line(buf);
            break;
        }
        case EV_POWER_OFF:
            say("Switching off", 0);
            hal_power_off();
            break;
        default:
            break;
        }
    }
    /* A reset during an alarm stays an alarm, but it is done. */
    if (s_resetting && mach_state() == MS_ALARM && !mach_request_pending()) {
        s_resetting = false;
        greet();
        say("Reset to continue: $X to unlock, $H to home", 0);
    }
}

static void buttons(void)
{
    uint32_t now = hal_millis();
    uint8_t raw = (uint8_t)((hal_buttons() ^ (uint8_t)g_set[S_BTN_INVERT]) & 0x0F);
    if (raw != s_btn_raw) { s_btn_raw = raw; s_btn_change = now; return; }
    if ((uint32_t)(now - s_btn_change) < 20 || raw == s_btn_stable) {
        /* power: a long press while the machine is still */
        if ((s_btn_stable & VC_BTN_POWER) && (g_set[S_BTN_ENABLE] & VC_BTN_POWER) && !s_power_fired &&
            (uint32_t)(now - s_power_since) >= (uint32_t)g_set[S_POWER_MS] && mach_idle()) {
            s_power_fired = true;
            say("Power button: lifting tools, then switching off", 0);
            mach_reset(true);
            s_resetting = true;
        }
        return;
    }
    uint8_t pressed = (uint8_t)(raw & ~s_btn_stable & g_set[S_BTN_ENABLE]);
    s_btn_stable = raw;
    if (raw & VC_BTN_POWER) { if (pressed & VC_BTN_POWER) { s_power_since = now; s_power_fired = false; } }
    if (pressed & VC_BTN_LOAD) {
        /* As soon as nothing is queued or running: not only once every motor has settled, which a
           motor still closing its last counts (or hunting at rest) could put off, and the press was lost. */
        if (mach_state() == MS_IDLE && mach_quiet() && !s_has_pending) mach_mat();
    }
    if (pressed & VC_BTN_PAUSE) {
        mstate_t st = mach_state();
        if (st == MS_RUN) mach_hold();
        else if (st == MS_HOLD) mach_resume();
    }
    if (pressed & VC_BTN_LOGO) {
        if (mach_state() == MS_HOLD) mach_resume();
    }
}

static void leds(void)
{
    mstate_t st = mach_state();
    uint8_t l = 0;
    if (st != MS_OFF) l |= VC_LED_POWER_WHITE;
    if (st == MS_ALARM) l = (uint8_t)((l & ~VC_LED_POWER_WHITE) | VC_LED_POWER_RED);
    if (st == MS_HOLD) l |= VC_LED_PAUSE;
    if (mach_mat_loaded()) l |= VC_LED_LOAD;
    if (l != s_leds) { s_leds = l; hal_leds(l); }
}

static bool s_freezing;

static void save_settings(void)
{
    if (g_settings_version == s_saved_version) { s_dirty_since = 0; return; }
    uint32_t now = hal_millis();
    if (!s_dirty_since) { s_dirty_since = now | 1u; return; }
    if (!s_freezing) {
        if ((uint32_t)(now - s_dirty_since) < 200 || !mach_idle() || s_has_pending) return;
        s_freezing = true;
    }
    /* Motors braked first: a page erase stops the CPU, the control loop included. */
    if (!mach_freeze()) return;
    bool ok = nv_save();
    mach_thaw();
    s_freezing = false;
    s_saved_version = g_settings_version;
    s_dirty_since = 0;
    if (!ok) say("Settings could not be saved to flash", 0);
}

/* ------------------------------------------------------------------ */

void proto_init(void)
{
    s_rx_head = s_rx_tail = 0;
    s_tx_head = s_tx_tail = 0;
    s_tx_drop = 0;
    s_rx_overflow = false;
    s_len = 0;
    s_line_long = s_in_paren = s_in_semi = s_last_cr = false;
    s_has_pending = false;
    s_phase = 0;
    memset(&s_gc, 0, sizeof s_gc);
    s_gc.motion = 1;
    s_status_req = false;
    s_resetting = false;
    s_pullups = false;
    s_pins_timed = false;
    s_pin_timed = -1;
    s_saved_version = g_settings_version;
    s_dirty_since = 0;
    s_freezing = false;
    s_btn_stable = s_btn_raw = 0;
    s_leds = 0xFF;
    s_power_fired = false;
}

void proto_host_open(void) { greet(); }

void proto_poll(void)
{
    handle_events();
    sr_poll();
    unknown_timeout();
    pin_timeout();
    if (s_status_req) { s_status_req = false; status_report(); }
    buttons();
    leds();
    take_sync();

    for (int guard = 0; guard < 64; guard++) {
        if (s_resetting) break;
        if (!s_has_pending && !next_line()) break;
        take_sync();
        int r = exec_line(s_pending);
        if (r == R_WAIT) break;
        s_has_pending = false;
        s_phase = 0;
        reply(r);
    }
    save_settings();
}
