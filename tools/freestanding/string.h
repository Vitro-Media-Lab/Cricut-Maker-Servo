/*
 * The four <string.h> functions the core uses, declared for compile-only
 * checks against a freestanding 32-bit target (make check32, make checkmips),
 * where no target libc headers are installed. Not used by any real build.
 */
#ifndef VC_FREESTANDING_STRING_H
#define VC_FREESTANDING_STRING_H
#include <stddef.h>
void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
int strcmp(const char *a, const char *b);
int strncmp(const char *a, const char *b, size_t n);
#endif
