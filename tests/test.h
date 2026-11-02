/*
 * A tiny test harness: no dependencies, prints failures with file and line.
 */
#ifndef VC_TEST_H
#define VC_TEST_H

#include <stdio.h>
#include <stdint.h>
#include <string.h>

extern int t_checks, t_failures;
extern const char *t_current;

#define CHECK(cond) do { t_checks++; if (!(cond)) { t_failures++; \
    printf("  FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, t_current, #cond); } } while (0)

#define CHECK_EQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); t_checks++; \
    if (_a != _b) { t_failures++; printf("  FAIL %s:%d [%s] %s == %s (%lld vs %lld)\n", \
    __FILE__, __LINE__, t_current, #a, #b, _a, _b); } } while (0)

#define CHECK_NEAR(a, b, tol) do { double _a = (double)(a), _b = (double)(b); t_checks++; \
    if (!(_a - _b <= (tol) && _b - _a <= (tol))) { t_failures++; \
    printf("  FAIL %s:%d [%s] %s ~ %s (%g vs %g, tol %g)\n", __FILE__, __LINE__, t_current, \
    #a, #b, _a, _b, (double)(tol)); } } while (0)

#define CHECK_STR(a, b) do { const char *_a = (a), *_b = (b); t_checks++; \
    if (strcmp(_a, _b) != 0) { t_failures++; printf("  FAIL %s:%d [%s] \"%s\" == \"%s\"\n", \
    __FILE__, __LINE__, t_current, _a, _b); } } while (0)

#define CHECK_CONTAINS(hay, needle) do { const char *_h = (hay), *_n = (needle); t_checks++; \
    if (!strstr(_h, _n)) { t_failures++; printf("  FAIL %s:%d [%s] expected \"%s\" in output:\n%s\n", \
    __FILE__, __LINE__, t_current, _n, _h); } } while (0)

#define RUN(fn) do { t_current = #fn; int _f = t_failures; fn(); \
    printf("%s %s\n", t_failures == _f ? "ok  " : "FAIL", #fn); } while (0)

#endif
