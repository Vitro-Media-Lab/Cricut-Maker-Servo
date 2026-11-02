#include "numfmt.h"

bool parse_fixed(const char **p, int dec, int32_t *out)
{
    const char *s = *p;
    bool neg = false;
    if (*s == '+' || *s == '-') { neg = (*s == '-'); s++; }

    int64_t v = 0;
    int digits = 0, frac = 0;
    bool round_up = false, seen_round_digit = false;

    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s - '0');
        if (v > 4000000000LL) return false;
        s++; digits++;
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            if (frac < dec) {
                v = v * 10 + (*s - '0');
                if (v > 4000000000LL) return false;
                frac++;
            } else if (!seen_round_digit) {
                round_up = (*s >= '5');
                seen_round_digit = true;
            }
            s++; digits++;
        }
    }
    if (digits == 0) return false;
    while (frac < dec) {
        v *= 10;
        if (v > 4000000000LL) return false;
        frac++;
    }
    if (round_up) v++;
    if (neg) v = -v;
    if (v > INT32_MAX || v < -(int64_t)INT32_MAX) return false;
    *out = (int32_t)v;
    *p = s;
    return true;
}

int fmt_fixed(char *buf, int32_t v, int dec)
{
    char tmp[16];
    int n = 0, len = 0;
    uint32_t u = v < 0 ? (uint32_t)(-(int64_t)v) : (uint32_t)v;

    /* digits, least significant first, at least dec + 1 of them */
    do { tmp[n++] = (char)('0' + u % 10); u /= 10; } while (u || n <= dec);
    if (v < 0) buf[len++] = '-';
    while (n > 0) {
        if (n == dec && dec > 0) buf[len++] = '.';
        buf[len++] = tmp[--n];
    }
    buf[len] = 0;
    return len;
}
