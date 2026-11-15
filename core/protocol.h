/*
 * The host link: GRBL 1.1's line protocol as Vitro Studio and GRBL senders
 * use it, over any byte stream (USB CDC on the Cricut, a buffer in tests).
 *
 *   realtime   ? status, ! hold, ~ resume, Ctrl-X (0x18) reset; acted on as
 *              the bytes arrive, even while a line is waiting
 *   lines      G-code and $ commands, each answered with "ok" or "error:N"
 *              when it has been done (a move: queued in the planner)
 *
 * Nothing in here waits. A line that cannot run yet (the planner is full, a
 * T or G4 or $H needs the machine still, homing is in progress) is kept and
 * retried on every poll, while bytes keep being read and realtime commands
 * keep working. So the host can always write, and '?' is always answered.
 */
#ifndef VC_PROTOCOL_H
#define VC_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void proto_init(void);
/* Bytes from the host. Main loop context. */
void proto_rx(const uint8_t *data, size_t n);
/* Do whatever can be done now. Call as often as possible. */
void proto_poll(void);
/* Bytes for the host: copy out up to max, returns how many. */
size_t proto_tx_take(uint8_t *buf, size_t max);
size_t proto_tx_peek(uint8_t *buf, size_t max);
void proto_tx_drop(size_t n);
size_t proto_tx_pending(void);
/* The host opened the port (DTR rose): greet it. */
void proto_host_open(void);

/* Output helpers, also used by the buttons and events. */
void out_str(const char *s);
void out_line(const char *s);    /* s then "\r\n" */
uint32_t proto_tx_dropped(void);

#endif
