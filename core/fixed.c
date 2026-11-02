#include "fixed.h"

uint32_t isqrt64(uint64_t x)
{
    uint64_t res = 0;
    uint64_t bit = (uint64_t)1 << 62;

    while (bit > x) bit >>= 2;
    while (bit != 0) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)res;
}

int64_t div_round_i64(int64_t num, int64_t den)
{
    if (num >= 0) return (num + den / 2) / den;
    return -((-num + den / 2) / den);
}
