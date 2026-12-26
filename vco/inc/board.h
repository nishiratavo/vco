/*
 * board.h - clocks, LED, cycle counter, fatal error.
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

void board_init(void);           /* HAL, 72 MHz clock, LED, cycle counter */
void board_led(int on);
int board_sync_switch(void);     /* 1 = closed (PB13 at GND) */
void board_fatal(void) __attribute__((noreturn));

/* CPU cycle counter (72 per microsecond) */
static inline uint32_t board_cycles(void)
{
    return *(volatile uint32_t *)0xE0001004;   /* DWT->CYCCNT */
}

#endif
