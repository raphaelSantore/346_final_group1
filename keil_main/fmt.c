#include "fmt.h"

char *fmt_u32(char *p, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do { tmp[n++] = (char)('0' + v % 10U); v /= 10U; } while (v != 0U);
    while (n > 0) *p++ = tmp[--n];
    return p;
}

char *fmt_i32(char *p, int32_t v)
{
    if (v < 0) { *p++ = '-'; return fmt_u32(p, (uint32_t)(-(v + 1)) + 1U); }
    return fmt_u32(p, (uint32_t)v);
}

char *fmt_str(char *p, const char *s)
{
    while (*s) *p++ = *s++;
    return p;
}

char *fmt_fix(char *p, float v, uint32_t decimals)
{
    uint32_t scale = 1U, i, whole, frac;
    char tmp[10];

    for (i = 0; i < decimals; i++) scale *= 10U;
    if (v < 0.0f) { *p++ = '-'; v = -v; }
    v = v * (float)scale + 0.5f;
    if (v > 4.0e9f) v = 4.0e9f;
    whole = (uint32_t)v / scale;
    frac  = (uint32_t)v % scale;
    p = fmt_u32(p, whole);
    if (decimals) {
        *p++ = '.';
        for (i = 0; i < decimals; i++) { tmp[i] = (char)('0' + frac % 10U); frac /= 10U; }
        while (i > 0) *p++ = tmp[--i];
    }
    return p;
}
