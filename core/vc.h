/*
 * The whole core, as a platform sees it.
 *
 *   hal: enc_init() every channel from its pins, then vc_init()
 *   control timer interrupt:  vc_tick()
 *   encoder pin interrupt:    enc_update(&g_enc[ch], ab)
 *   main loop:                vc_poll(); USB in -> vc_rx(); vc_tx_take() -> USB out
 */
#ifndef VC_VC_H
#define VC_VC_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void vc_init(void);
void vc_tick(void);
void vc_poll(void);
void vc_rx(const uint8_t *data, size_t n);
size_t vc_tx_take(uint8_t *buf, size_t max);
/* What vc_tx_take would take, left in place; vc_tx_drop takes it once it has gone out. */
size_t vc_tx_peek(uint8_t *buf, size_t max);
void vc_tx_drop(size_t n);
void vc_host_open(void);
/* The control rate the hardware layer should run vc_tick() at ($301, read at init). */
uint32_t vc_rate_hz(void);
/* True if settings came from flash, false if they are the defaults. */
bool vc_settings_loaded(void);

#endif
