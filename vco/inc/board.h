/*
 * board.h - clocks, LED, cycle counter, fatal error.
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

void board_init(void);           /* HAL, 72 MHz clock, LED, cycle counter */
void board_led(int on);
void board_mux_init(void);       /* PB3..PB5 -> 74HC4051 S0..S2 */
int board_sync_switch(void);     /* 1 = closed (PB13 at GND) */
void board_fatal(void) __attribute__((noreturn));

/* Select a 74HC4051 channel: PB3..PB5 all change in one write */
void board_mux_select(unsigned channel);

/* CPU cycle counter (72 per microsecond) */
static inline uint32_t board_cycles(void)
{
    return *(volatile uint32_t *)0xE0001004;   /* DWT->CYCCNT */
}

#endif
