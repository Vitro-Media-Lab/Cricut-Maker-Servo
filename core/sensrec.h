/*
 * A recording of the carriage's sensor against where the carriage is, for scanning a mark:
 * every `every` ms (or as soon after as the main loop gets to it) the sensor's six data
 * bytes are read over the two-wire bus (i2c.h) and stored with the time and the encoders' X
 * and Y. The sensor is set up beforehand with $I2CW (an ISL29125 at 0x44 on the author's
 * machine: register 0x01 picks the colours, range and resolution).
 *
 *   $SR=ms[,every[,addr[,reg]]]   start now: ms long, a sample every `every` ms (default 7),
 *                                  from device addr (hex, default 44), registers from reg
 *                                  (hex, default 09: green, red, blue, low byte first)
 *   $SR                            wait for it to finish, then send it
 *
 * Sent as
 *   [SR:n=...,every=...,words=...]
 *   [SRD:<hex, four digits a word>]
 *   [SR:end,sum=...,misses=...]
 * Each sample is 8 words: ms since the start, X um (two words, low first, signed), Y um
 * (likewise), then the three 16-bit values read. A read that failed stores FFFF in all three.
 */
#ifndef VC_SENSREC_H
#define VC_SENSREC_H

#include <stdint.h>
#include <stdbool.h>

#define SR_WORDS 8192u          /* 16 KB: 1024 samples */
#define SR_PER 8u

uint32_t sr_capacity(void);
void sr_start(uint32_t ms, uint32_t every_ms, uint8_t addr, uint8_t reg);
/* From the main loop, every pass. */
void sr_poll(void);
bool sr_running(void);
uint32_t sr_words(void);
uint32_t sr_misses(void);
uint32_t sr_every(void);
const uint16_t *sr_data(void);

#endif
