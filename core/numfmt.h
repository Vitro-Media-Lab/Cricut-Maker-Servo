/*
 * Decimal numbers in and out, as scaled integers. G-code coordinates are read
 * straight into micrometres, settings into their own fixed decimals, so no
 * float is ever parsed or printed.
 */
#ifndef VC_NUMFMT_H
#define VC_NUMFMT_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Read [+-]digits[.digits] at *p, scaled by 10^dec and rounded half away
 * from zero. Advances *p past what it read. False if there are no digits or
 * the value does not fit in int32.
 */
bool parse_fixed(const char **p, int dec, int32_t *out);

/* Write v / 10^dec with exactly dec decimals. Returns the length; buf needs 16 bytes. */
int fmt_fixed(char *buf, int32_t v, int dec);

#endif
