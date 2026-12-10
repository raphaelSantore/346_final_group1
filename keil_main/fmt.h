#ifndef FMT_H
#define FMT_H

#include <stdint.h>

/* small reentrant formatters, safe inside ISRs (no printf). Return the end pointer. */
char *fmt_u32(char *p, uint32_t v);
char *fmt_i32(char *p, int32_t v);
char *fmt_str(char *p, const char *s);
char *fmt_fix(char *p, float v, uint32_t decimals);   /* fixed point, e.g. -12.34 */

#endif
