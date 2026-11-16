/*
 * The firmware core and the plant, as a serial device on stdin/stdout, in
 * real time: what a host writes to stdin arrives as USB bytes, what the
 * firmware sends comes out on stdout. tools/app-bridge drives Vitro Studio's
 * own CricutLink against it.
 *
 *   build/simport [--fast N]     N simulated ms per real ms (default 1)
 *
 * Diagnostics go to stderr. Exits when stdin closes.
 */
#define _POSIX_C_SOURCE 200809L
#include "harness.h"
#include "simhal.h"
#include "../core/vc.h"
#include "../core/settings.h"
#include "../core/machine.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/select.h>

/* Pen-down waits: the pen on the paper, Z still, XY not moving: the machine is out of moves. */
static double s_px, s_py, s_pz;
static int s_still_ticks, s_waits, s_wait_ms_total, s_wait_ms_max;

static bool s_sensor = true;
static void sensor(void);

static void watch(void *ctx)
{
    (void)ctx;
    if (s_sensor) sensor();
    double x = g_h.plant.ax[0].xl, y = g_h.plant.ax[1].xl, z = g_h.plant.ax[2].xl;
    bool down = z < g_h.plant.ax[2].c.stop_lo + 0.01;
    bool xy = (x - s_px) * (x - s_px) + (y - s_py) * (y - s_py) > 1e-8;
    bool zmove = (z - s_pz) * (z - s_pz) > 1e-8;
    s_px = x; s_py = y; s_pz = z;
    if (down && !xy && !zmove) { s_still_ticks++; return; }
    if (s_still_ticks >= 20) {
        if (getenv("SIMPORT_WAITS")) fprintf(stderr, "simport: pen-down wait of %d ms ending at %.2f s\n", s_still_ticks, g_h.us / 1e6);
        s_waits++;
        s_wait_ms_total += s_still_ticks;
        if (s_still_ticks > s_wait_ms_max) s_wait_ms_max = s_still_ticks;
    }
    s_still_ticks = 0;
}

/*
 * The carriage's sensor, over a Letter page with the registration test's four 6 mm squares
 * (centres 6.325 mm in from each edge). The page's top-left corner is at blade X -3.4, Y -3.6
 * (where it sat on the author's mat), and the sensor sees what the blade would at X - 24.8, Y - 0.6:
 * readings 1200 on paper, 260 on the squares, edges blurred over 1.2 mm, about 1 with the light
 * off. Off with SIMPORT_NO_SENSOR.
 */
#include <math.h>
#define SENS_DX 24.8
#define SENS_DY 0.6
#define PAGE_X0 (-3.4)
#define PAGE_Y0 (-3.6)
static double cover1(double u) { double v = (3.0 + 0.6 - fabs(u)) / 1.2; return v < 0 ? 0 : v > 1 ? 1 : v; }
static void sensor(void)
{
    static const double c[4][2] = {{6.325, 6.325}, {209.575, 6.325}, {209.575, 273.075}, {6.325, 273.075}};
    int32_t pos[N_AXES];
    mach_position_um(pos);
    double px = pos[AX_X] / 1000.0 - SENS_DX - PAGE_X0, py = pos[AX_Y] / 1000.0 - SENS_DY - PAGE_Y0;
    double cov = 0;
    for (int i = 0; i < 4; i++) cov += cover1(px - c[i][0]) * cover1(py - c[i][1]);
    bool paper = px > 0 && px < 215.9 && py > 0 && py < 279.4;
    double v = g_sim.light ? (paper ? 1200 - 940 * cov : 520) : 1;
    uint16_t g = (uint16_t)(v + 0.5);
    g_sim.i2c_regs[0x09] = (uint8_t)(g & 0xFF);
    g_sim.i2c_regs[0x0A] = (uint8_t)(g >> 8);
}

static double now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

int main(int argc, char **argv)
{
    double fast = 1.0;
    for (int i = 1; i + 1 < argc; i++) if (!strcmp(argv[i], "--fast")) fast = atof(argv[i + 1]);

    plant_t p;
    plant_default(&p);
    sim_setup(&p);
    g_h.on_tick = watch;
    if (getenv("SIMPORT_NO_SENSOR")) s_sensor = false;
    else { g_sim.i2c_addr = 0x44; g_sim.i2c_regs[0x00] = 0x7D; }
    /* The machine as it would be after bring-up: motors on, settings saved. */
    fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
    setvbuf(stdout, NULL, _IONBF, 0);

    size_t sent = 0;
    double t0 = now_ms(), simulated = 0;
    vc_host_open();
    for (;;) {
        /* bytes from the host */
        fd_set rd;
        FD_ZERO(&rd);
        FD_SET(0, &rd);
        struct timeval tv = { 0, 500 };
        if (select(1, &rd, NULL, NULL, &tv) > 0) {
            char buf[512];
            ssize_t n = read(0, buf, sizeof buf);
            if (n == 0) break;
            if (n > 0) vc_rx((const uint8_t *)buf, (size_t)n);
        }
        /* keep simulated time with real time, a tick at a time (never ahead) */
        double due_us = (now_ms() - t0) * fast * 1000.0;
        uint64_t start_us = g_h.us;
        int ticks = 0;
        while ((double)(g_h.us - start_us) + 1000.0 <= due_us - simulated * 1000.0 && ticks < 50) {
            sim_run_ms(1);
            ticks++;
        }
        simulated += (double)(g_h.us - start_us) / 1000.0;
        if (g_h.out_len > sent) {
            ssize_t w = write(1, g_h.out + sent, g_h.out_len - sent);
            if (w > 0) sent += (size_t)w;
        }
        if (g_sim.powered_off) break;
    }
    fprintf(stderr, "simport: %.1f s simulated, state %s; pen-down waits of 20 ms or more: %d (total %d ms, longest %d ms)\n",
            simulated / 1000, mach_state_name(), s_waits, s_wait_ms_total, s_wait_ms_max);
    sim_free();
    return 0;
}
