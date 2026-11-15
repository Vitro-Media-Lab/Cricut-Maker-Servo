#include "vc.h"
#include "settings.h"
#include "nvstore.h"
#include "planner.h"
#include "machine.h"
#include "protocol.h"

static bool s_loaded;

void vc_init(void)
{
    s_loaded = nv_load();
    plan_init();
    mach_init();
    proto_init();
}

void vc_tick(void) { mach_tick(); }
void vc_poll(void) { proto_poll(); }
void vc_rx(const uint8_t *data, size_t n) { proto_rx(data, n); }
size_t vc_tx_take(uint8_t *buf, size_t max) { return proto_tx_take(buf, max); }
size_t vc_tx_peek(uint8_t *buf, size_t max) { return proto_tx_peek(buf, max); }
void vc_tx_drop(size_t n) { proto_tx_drop(n); }
void vc_host_open(void) { proto_host_open(); }
uint32_t vc_rate_hz(void) { return g_rate_hz; }
bool vc_settings_loaded(void) { return s_loaded; }
