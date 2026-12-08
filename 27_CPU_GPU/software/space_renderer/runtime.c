/* Tiny stand-ins for the few library functions the compiler calls on its own.
 *
 * Even if your code never calls memcpy, the compiler does when you copy a
 * big struct or zero an array (Triangle a = b; ScreenTri list[600] = {};).
 * With no standard library these have to exist somewhere: here.
 * You shouldn't need to touch this file.
 */
#include <stddef.h>
#include <stdint.h>

void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = dst;
    const uint8_t *s = src;
    while (n--) *d++ = *s++;
    return dst;
}

void *memmove(void *dst, const void *src, size_t n)
{
    uint8_t *d = dst;
    const uint8_t *s = src;
    if (d < s) { while (n--) *d++ = *s++; }
    else       { d += n; s += n; while (n--) *--d = *--s; }
    return dst;
}

void *memset(void *dst, int c, size_t n)
{
    uint8_t *d = dst;
    while (n--) *d++ = (uint8_t)c;
    return dst;
}

int memcmp(const void *a, const void *b, size_t n)
{
    const uint8_t *x = a, *y = b;
    for (; n; n--, x++, y++)
        if (*x != *y) return *x - *y;
    return 0;
}

/* C++ support: globals with destructors register them here (never run,
 * the program never exits), and a pure virtual call parks the CPU. */
void *__dso_handle = 0;
int __cxa_atexit(void (*fn)(void *), void *arg, void *dso) { return 0; }
void __cxa_pure_virtual(void) { for (;;) {} }
