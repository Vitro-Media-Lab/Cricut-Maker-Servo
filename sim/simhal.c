#include "simhal.h"
#include "../core/hal.h"
#include <string.h>

simhal_t g_sim;

void simhal_reset(void)
{
    memset(&g_sim, 0, sizeof g_sim);
    memset(g_sim.flash, 0xFF, sizeof g_sim.flash);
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
