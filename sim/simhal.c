#include "simhal.h"
#include "../core/hal.h"
#include <string.h>

simhal_t g_sim;

void simhal_reset(void)
{
    memset(&g_sim, 0, sizeof g_sim);
    memset(g_sim.flash, 0xFF, sizeof g_sim.flash);
    g_sim.i2c_scl = g_sim.i2c_sda = true;
    for (int i = 0; i < 4; i++) g_sim.pin_drive[i] = -1;
}

void hal_motor_output(int motor, int32_t duty, bool enabled)
{
    if (motor < 0 || motor > 4) return;
    g_sim.duty[motor] = enabled ? duty : 0;
    g_sim.enabled[motor] = enabled;
}

uint32_t hal_millis(void) { return g_sim.ms; }
uint8_t hal_buttons(void) { return g_sim.buttons; }
void hal_leds(uint8_t mask) { g_sim.leds = mask; }

uint32_t hal_nv_page_size(void) { return SIM_NV_PAGE; }

const uint8_t *hal_nv_page(int page) { return g_sim.flash[page & 1]; }

bool hal_nv_erase(int page)
{
    if (page < 0 || page > 1) return false;
    memset(g_sim.flash[page], 0xFF, SIM_NV_PAGE);
    g_sim.erases[page]++;
    return true;
}

bool hal_nv_program(int page, uint32_t offset, const uint32_t *words, uint32_t nwords)
{
    if (page < 0 || page > 1 || (offset & 3) || offset + nwords * 4 > SIM_NV_PAGE) return false;
    for (uint32_t i = 0; i < nwords; i++) {
        if (g_sim.fail_next_program && i == nwords / 2) { g_sim.fail_next_program = false; return false; }
        uint32_t cur;
        memcpy(&cur, &g_sim.flash[page][offset + 4 * i], 4);
        if (cur != 0xFFFFFFFFu) g_sim.program_violations++;
        uint32_t v = cur & words[i];   /* flash can only clear bits */
        memcpy(&g_sim.flash[page][offset + 4 * i], &v, 4);
    }
    return true;
}

uint32_t hal_irq_save(void) { return (uint32_t)g_sim.irq_depth++; }
void hal_irq_restore(uint32_t state) { g_sim.irq_depth = (int)state; }

void hal_power_off(void) { g_sim.powered_off = true; }

void hal_tick_load(uint32_t *last_permille, uint32_t *peak_permille) { *last_permille = 0; *peak_permille = 0; }

/* ------------------------------------------------------------------ */
/* The two-wire bus and a device on it, reacting to the master's edges */
/* ------------------------------------------------------------------ */

enum { DEV_IDLE, DEV_RX, DEV_TX };

static bool up(void) { return !g_sim.i2c_no_pullups || g_sim.i2c_pullups; }
static bool scl_level(void) { return g_sim.i2c_scl && up(); }
static bool sda_level(void) { return g_sim.i2c_sda && !g_sim.i2c_pull && up(); }

static void dev_scl_rise(void)
{
    if (g_sim.i2c_state == DEV_RX && g_sim.i2c_bit < 8) {
        g_sim.i2c_byte = (uint8_t)((g_sim.i2c_byte << 1) | (sda_level() ? 1 : 0));
        g_sim.i2c_bit++;
    } else if (g_sim.i2c_state == DEV_TX) {
        if (g_sim.i2c_bit < 8) g_sim.i2c_bit++;
        else if (g_sim.i2c_bit == 8) { g_sim.i2c_master_ack = !sda_level(); g_sim.i2c_bit = 9; }
    }
}

static void dev_scl_fall(void)
{
    if (g_sim.i2c_state == DEV_RX) {
        if (g_sim.i2c_bit == 8) {
            /* i2c_first: 1 the address byte, 2 the register, 0 values written from there on */
            if (g_sim.i2c_first == 1) {
                if (!g_sim.i2c_addr || (g_sim.i2c_byte >> 1) != g_sim.i2c_addr) { g_sim.i2c_state = DEV_IDLE; return; }
                g_sim.i2c_rw = g_sim.i2c_byte & 1;
            } else if (g_sim.i2c_first == 2) {
                g_sim.i2c_reg = g_sim.i2c_byte;
            } else {
                g_sim.i2c_regs[g_sim.i2c_reg++] = g_sim.i2c_byte;
            }
            g_sim.i2c_pull = true;               /* acknowledge */
            g_sim.i2c_bit = 9;
        } else if (g_sim.i2c_bit == 9) {
            g_sim.i2c_pull = false;
            if (g_sim.i2c_first == 1 && g_sim.i2c_rw) {
                g_sim.i2c_first = 0;
                g_sim.i2c_state = DEV_TX;
                g_sim.i2c_byte = g_sim.i2c_regs[g_sim.i2c_reg++];
                g_sim.i2c_bit = 0;
                g_sim.i2c_pull = !(g_sim.i2c_byte & 0x80);
            } else {
                g_sim.i2c_first = g_sim.i2c_first == 1 ? 2 : 0;
                g_sim.i2c_bit = 0;
                g_sim.i2c_byte = 0;
            }
        }
    } else if (g_sim.i2c_state == DEV_TX) {
        if (g_sim.i2c_bit >= 1 && g_sim.i2c_bit < 8) g_sim.i2c_pull = !((g_sim.i2c_byte >> (7 - g_sim.i2c_bit)) & 1);
        else if (g_sim.i2c_bit == 8) g_sim.i2c_pull = false;
        else if (g_sim.i2c_bit == 9) {
            if (g_sim.i2c_master_ack) {
                g_sim.i2c_byte = g_sim.i2c_regs[g_sim.i2c_reg++];
                g_sim.i2c_bit = 0;
                g_sim.i2c_pull = !(g_sim.i2c_byte & 0x80);
            } else {
                g_sim.i2c_pull = false;
                g_sim.i2c_state = DEV_IDLE;
            }
        }
    }
}

void hal_i2c_lines(bool scl_released, bool sda_released)
{
    bool scl0 = scl_level(), sda0 = sda_level();
    g_sim.i2c_scl = scl_released;
    bool scl1 = scl_level();
    if (scl1 && !scl0) dev_scl_rise();
    if (!scl1 && scl0) dev_scl_fall();
    sda0 = sda_level();
    g_sim.i2c_sda = sda_released;
    bool sda1 = sda_level();
    if (scl1 && sda0 && !sda1) {                 /* start (or a repeated one) */
        g_sim.i2c_state = DEV_RX; g_sim.i2c_bit = 0; g_sim.i2c_byte = 0; g_sim.i2c_first = 1; g_sim.i2c_pull = false;
    } else if (scl1 && !sda0 && sda1) {          /* stop */
        g_sim.i2c_state = DEV_IDLE; g_sim.i2c_pull = false;
    }
}

uint8_t hal_i2c_read(void) { return (uint8_t)((scl_level() ? 1 : 0) | (sda_level() ? 2 : 0)); }
void hal_i2c_pullups(bool on) { g_sim.i2c_pullups = on; }
void hal_delay_us(uint32_t us) { (void)us; }
uint32_t hal_unknown_pins(void) { return (g_sim.unknown_pins & ~g_sim.unknown_low) | g_sim.unknown_high; }
void hal_unknown_drive(uint32_t low, uint32_t high) { g_sim.unknown_low = low; g_sim.unknown_high = high; }

static const char *s_pin_names[4] = {"RX1", "RX2", "RX3", "RX4"};
int hal_pin_count(void) { return 4; }
const char *hal_pin_name(int i) { return i >= 0 && i < 4 ? s_pin_names[i] : "?"; }
uint8_t hal_pin_survey(int i)
{
    /* pulled high (a strong pull-up), pulled low, floating (follows the MCU's pulls), driven high */
    static const uint8_t r[4] = {0x07, 0x00, 0x04, 0x07};
    return r[i & 3];
}
void hal_pin_drive(int i, int level)
{
    if (i < 0 || i > 3) return;
    g_sim.pin_drive[i] = (int8_t)(level < 0 ? -1 : level);
    g_sim.light = g_sim.pin_drive[0] == 0;
}

void hal_light(bool on) { g_sim.light = on; }
