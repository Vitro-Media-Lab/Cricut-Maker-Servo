#include "harness.h"
#include "simhal.h"
#include "../core/vc.h"
#include "../core/settings.h"
#include "../core/machine.h"
#include "../core/encoder.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

sim_t g_h;

static void out_append(const uint8_t *b, size_t n)
{
    if (g_h.out_len + n + 1 > g_h.out_cap) {
        size_t cap = g_h.out_cap ? g_h.out_cap * 2 : 1 << 16;
        while (cap < g_h.out_len + n + 1) cap *= 2;
        g_h.out = realloc(g_h.out, cap);
        g_h.out_cap = cap;
    }
    memcpy(g_h.out + g_h.out_len, b, n);
    g_h.out_len += n;
    g_h.out[g_h.out_len] = 0;
}

/* As the PIC32's USB does: a packet at a time, peeked, and taken only once a write is accepted.
   With tx_refuse set, every that-many-th write is refused (the stack busy), as on the machine. */
static void drain(void)
{
    uint8_t buf[64];
    size_t n;
    int packets = 0;
    while (packets++ < 64 && (n = vc_tx_peek(buf, sizeof buf)) > 0) {
        if (g_h.tx_refuse && ++g_h.tx_writes % g_h.tx_refuse == 0) break;
        out_append(buf, n);
        vc_tx_drop(n);
    }
}

void sim_free(void)
{
    free(g_h.out);
    memset(&g_h, 0, sizeof g_h);
}

void sim_setup(const plant_t *p)
{
    sim_free();
    simhal_reset();
    if (p) g_h.plant = *p;
    else plant_default(&g_h.plant);
    g_h.polls_per_tick = 1;
    for (int c = 0; c < N_ENC; c++) enc_init(&g_enc[c], 0);
    plant_attach(&g_h.plant);
    vc_init();
    g_set[S_ENABLE] = 15;
    mach_apply_settings();
    out_append((const uint8_t *)"", 0);
}

void sim_run_ms(double ms)
{
    uint64_t end = g_h.us + (uint64_t)(ms * 1000.0 + 0.5);
    uint32_t tick_us = 1000000u / vc_rate_hz();
    uint32_t sub_us = (uint32_t)(g_h.plant.dt * 1e6 + 0.5);
    while (g_h.us < end) {
        for (uint32_t t = 0; t < tick_us; t += sub_us) plant_step(&g_h.plant, g_sim.duty, g_sim.enabled);
        g_h.us += tick_us;
        g_sim.ms = (uint32_t)(g_h.us / 1000);
        vc_tick();
        if (g_h.on_tick) g_h.on_tick(g_h.ctx);
        for (uint32_t k = 0; k < g_h.polls_per_tick; k++) vc_poll();
        drain();
    }
}

void sim_send(const char *s)
{
    vc_rx((const uint8_t *)s, strlen(s));
}

void sim_mark(void) { g_h.out_mark = g_h.out_len; }

const char *sim_since_mark(void)
{
    const char *s = g_h.out ? g_h.out + g_h.out_mark : "";
    sim_mark();
    return s;
}

bool sim_wait_for(const char *needle, double timeout_ms)
{
    size_t from = g_h.out_mark;
    for (double t = 0; t < timeout_ms; t += 1) {
        if (g_h.out && strstr(g_h.out + from, needle)) return true;
        sim_run_ms(1);
    }
    return g_h.out && strstr(g_h.out + from, needle);
}

int sim_cmd(const char *line, double timeout_ms)
{
    size_t from = g_h.out_len;
    sim_send(line);
    sim_send("\n");
    for (double t = 0; t <= timeout_ms; t += 1) {
        sim_run_ms(1);
        const char *o = g_h.out ? g_h.out + from : "";
        /* answers are whole lines: look for ok / error:N / ALARM:N at line starts */
        const char *p = o;
        while (p && *p) {
            if (!strncmp(p, "ok\r\n", 4)) return 0;
            if (!strncmp(p, "error:", 6)) return atoi(p + 6);
            if (!strncmp(p, "ALARM:", 6)) {
                /* an alarm is not an answer; the line still gets one (error:9) */
            }
            p = strchr(p, '\n');
            if (p) p++;
        }
    }
    return -1;
}

bool sim_wait_idle(double timeout_ms)
{
    for (double t = 0; t < timeout_ms; t += 1) {
        if (mach_idle()) return true;
        sim_run_ms(1);
    }
    return mach_idle();
}

const char *sim_status(void)
{
    static char line[512];
    size_t from = g_h.out_len;
    sim_send("?");
    for (int i = 0; i < 50; i++) {
        sim_run_ms(1);
        const char *s = strchr(g_h.out + from, '<');
        if (s) {
            const char *e = strchr(s, '>');
            if (e) {
                size_t n = (size_t)(e - s + 1);
                if (n >= sizeof line) n = sizeof line - 1;
                memcpy(line, s, n);
                line[n] = 0;
                return line;
            }
        }
    }
    return "";
}

double sim_load(int m) { return g_h.plant.ax[m].xl; }
double sim_motor(int m) { return g_h.plant.ax[m].xm; }
