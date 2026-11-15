/*
 * A two-wire (I2C) master, driven by hand through hal_i2c_lines at about 50 kHz, for finding
 * and talking to the sensor in the Cricut's carriage. Nothing about that sensor is known yet,
 * so this is the general bus: scan for whoever answers, read and write their registers.
 * Every call runs to the end in the main loop (a few milliseconds at most); the control tick
 * keeps running under it, and the bus doesn't mind being paused.
 */
#ifndef VC_I2C_H
#define VC_I2C_H

#include <stdint.h>
#include <stdbool.h>

/* Release both lines; false if either stays low (held by something, or no pull-up). */
bool i2c_idle(void);
/* Whether a device answers at this 7-bit address. */
bool i2c_probe(uint8_t addr);
/* Write reg, then read n bytes (a repeated start between). False if anything wasn't acknowledged. */
bool i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *buf, int n);
/* Read n bytes with no register first. */
bool i2c_read(uint8_t addr, uint8_t *buf, int n);
/* Write reg, then n bytes. */
bool i2c_write_reg(uint8_t addr, uint8_t reg, const uint8_t *buf, int n);

#endif
