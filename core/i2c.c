#include "i2c.h"
#include "hal.h"

#define HALF_US 10u          /* half a clock period: 50 kHz, slow enough for a long ribbon cable */
#define STRETCH_US 2000u     /* how long a device may hold the clock low */

static bool s_scl = true, s_sda = true;

static void lines(bool scl, bool sda) { s_scl = scl; s_sda = sda; hal_i2c_lines(scl, sda); }
static void wait(void) { hal_delay_us(HALF_US); }

/* Release the clock and wait for it to go high (a device may stretch it). */
static bool scl_high(void)
{
    lines(true, s_sda);
    for (uint32_t t = 0; t < STRETCH_US; t += 5) {
        if (hal_i2c_read() & 1) return true;
        hal_delay_us(5);
    }
    return false;
}

bool i2c_idle(void)
{
    lines(true, true);
    wait();
    if ((hal_i2c_read() & 3) == 3) return true;
    /* A device left mid-byte holds SDA low: nine clocks let it finish, then a stop. */
    for (int i = 0; i < 9 && !(hal_i2c_read() & 2); i++) {
        lines(false, true); wait();
        if (!scl_high()) return false;
        wait();
    }
    lines(false, false); wait();
    if (!scl_high()) return false;
    wait();
    lines(true, true); wait();
    return (hal_i2c_read() & 3) == 3;
}

static bool start(void)
{
    if (!i2c_idle()) return false;
    lines(true, false); wait();          /* SDA falls while SCL is high */
    lines(false, false); wait();
    return true;
}

static bool restart(void)
{
    lines(false, true); wait();
    if (!scl_high()) return false;
    wait();
    lines(true, false); wait();
    lines(false, false); wait();
    return true;
}

static void stop(void)
{
    lines(false, false); wait();
    scl_high(); wait();
    lines(true, true); wait();           /* SDA rises while SCL is high */
}

/* One byte out, most significant bit first; true if the device pulled SDA low for the ninth bit. */
static bool put(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        lines(false, (b >> i) & 1); wait();
        if (!scl_high()) return false;
        wait();
        lines(false, s_sda);
    }
    lines(false, true); wait();          /* let the device answer */
    if (!scl_high()) return false;
    bool ack = !(hal_i2c_read() & 2);
    wait();
    lines(false, true);
    return ack;
}

static uint8_t get(bool ack)
{
    uint8_t b = 0;
    lines(false, true);
    for (int i = 0; i < 8; i++) {
        wait();
        scl_high();
        b = (uint8_t)((b << 1) | ((hal_i2c_read() >> 1) & 1));
        wait();
        lines(false, true);
    }
    lines(false, !ack); wait();          /* low: more please; high: that's all */
    scl_high(); wait();
    lines(false, true);
    return b;
}

bool i2c_probe(uint8_t addr)
{
    if (!start()) return false;
    bool ok = put((uint8_t)(addr << 1));
    stop();
    return ok;
}

bool i2c_read(uint8_t addr, uint8_t *buf, int n)
{
    if (!start()) return false;
    bool ok = put((uint8_t)((addr << 1) | 1));
    for (int i = 0; ok && i < n; i++) buf[i] = get(i < n - 1);
    stop();
    return ok;
}

bool i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *buf, int n)
{
    if (!start()) return false;
    bool ok = put((uint8_t)(addr << 1)) && put(reg) && restart() && put((uint8_t)((addr << 1) | 1));
    for (int i = 0; ok && i < n; i++) buf[i] = get(i < n - 1);
    stop();
    return ok;
}

bool i2c_write_reg(uint8_t addr, uint8_t reg, const uint8_t *buf, int n)
{
    if (!start()) return false;
    bool ok = put((uint8_t)(addr << 1)) && put(reg);
    for (int i = 0; ok && i < n; i++) ok = put(buf[i]);
    stop();
    return ok;
}
