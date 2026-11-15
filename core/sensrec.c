#include "sensrec.h"
#include "i2c.h"
#include "hal.h"
#include "machine.h"
#include "config.h"

static uint16_t s_buf[SR_WORDS];
static uint32_t s_t0, s_next, s_end, s_every, s_w, s_misses;
static uint8_t s_addr, s_reg;
static bool s_run;

uint32_t sr_capacity(void) { return SR_WORDS / SR_PER; }

void sr_start(uint32_t ms, uint32_t every_ms, uint8_t addr, uint8_t reg)
{
    s_every = every_ms ? every_ms : 1;
    s_addr = addr;
    s_reg = reg;
    s_t0 = s_next = hal_millis();
    s_end = s_t0 + ms;
    s_w = 0;
    s_misses = 0;
    s_run = true;
}

void sr_poll(void)
{
    if (!s_run) return;
    uint32_t now = hal_millis();
    if ((int32_t)(now - s_end) > 0 || s_w + SR_PER > SR_WORDS) { s_run = false; return; }
    if ((int32_t)(now - s_next) < 0) return;
    s_next += s_every;
    if ((int32_t)(now - s_next) > 0) s_next = now + s_every;     /* fell behind: from now on */
    int32_t pos[N_AXES];
    mach_position_um(pos);
    uint8_t b[6];
    bool ok = i2c_read_reg(s_addr, s_reg, b, 6);
    uint16_t *w = &s_buf[s_w];
    w[0] = (uint16_t)(now - s_t0);
    w[1] = (uint16_t)((uint32_t)pos[AX_X] & 0xFFFF);
    w[2] = (uint16_t)((uint32_t)pos[AX_X] >> 16);
    w[3] = (uint16_t)((uint32_t)pos[AX_Y] & 0xFFFF);
    w[4] = (uint16_t)((uint32_t)pos[AX_Y] >> 16);
    for (int i = 0; i < 3; i++) w[5 + i] = ok ? (uint16_t)(b[2 * i] | (b[2 * i + 1] << 8)) : 0xFFFF;
    if (!ok) s_misses++;
    s_w += SR_PER;
}

bool sr_running(void) { return s_run; }
uint32_t sr_words(void) { return s_run ? 0 : s_w; }
uint32_t sr_misses(void) { return s_misses; }
uint32_t sr_every(void) { return s_every; }
const uint16_t *sr_data(void) { return s_buf; }
