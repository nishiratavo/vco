/*
 * debug.h - minimal blocking text output on USART1 TX (PA9).
 * No printf: newlib's printf needs malloc, which this linker script lacks.
 */
#ifndef DEBUG_H
#define DEBUG_H

#include <stdint.h>

void debug_init(void);
void debug_str(const char *s);
void debug_u32(uint32_t v);
void debug_i32(int32_t v);
/* value / 10^decimals printed with a decimal point, e.g. (44000, 2) -> 440.00 */
void debug_fixed(int32_t v, unsigned decimals);

#endif
