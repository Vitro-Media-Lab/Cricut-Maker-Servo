/*
 * Integer helpers for the hot path. The PIC32MX470's M4K core has no FPU, so
 * nothing in the control interrupt or the planner uses float or double.
 */
#ifndef VC_FIXED_H
#define VC_FIXED_H

#include <stdint.h>
#include <stdbool.h>

static inline int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int64_t clamp_i64(int64_t v, int64_t lo, int64_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int32_t abs_i32(int32_t v) { return v < 0 ? -v : v; }
static inline int64_t abs_i64(int64_t v) { return v < 0 ? -v : v; }
static inline int32_t sign_i32(int32_t v) { return (v > 0) - (v < 0); }
static inline int32_t min_i32(int32_t a, int32_t b) { return a < b ? a : b; }
static inline int32_t max_i32(int32_t a, int32_t b) { return a > b ? a : b; }
static inline uint32_t min_u32(uint32_t a, uint32_t b) { return a < b ? a : b; }
static inline uint64_t min_u64(uint64_t a, uint64_t b) { return a < b ? a : b; }

/* Saturate a 64-bit value into int32. */
static inline int32_t sat_i32(int64_t v)
{
    if (v > INT32_MAX) return INT32_MAX;
    if (v < INT32_MIN) return INT32_MIN;
    return (int32_t)v;
}

/* floor(sqrt(x)) for any 64-bit value. Bit by bit, no division. */
uint32_t isqrt64(uint64_t x);

/* round(num / den) for den > 0, rounding halves away from zero. */
int64_t div_round_i64(int64_t num, int64_t den);

/* (a * b) >> shift with rounding, computed in 64 bits. */
static inline int64_t mul_shr_round(int64_t a, int64_t b, unsigned shift)
{
    int64_t p = a * b;
    int64_t half = (int64_t)1 << (shift - 1);
    return p >= 0 ? (p + half) >> shift : -((-p + half) >> shift);
}

#endif
