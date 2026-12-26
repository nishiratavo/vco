/*
 * debug.h - minimal blocking text output on USART1 TX (PA9), and
 * buffered input on USART1 RX (PA10).
 * No printf: newlib's printf needs malloc, which this linker script lacks.
 */
#ifndef DEBUG_H
#define DEBUG_H

#include <stdint.h>

void debug_init(void);
/* Called over and over while output waits for the UART (a status line takes
 * ~20 ms). Implemented by the application. */
void debug_waiting(void);
void debug_str(const char *s);
int debug_getc(void);   /* next received character, or -1 if none */
void debug_u32(uint32_t v);
void debug_i32(int32_t v);
/* value / 10^decimals printed with a decimal point, e.g. (44000, 2) -> 440.00 */
void debug_fixed(int32_t v, unsigned decimals);

#endif
