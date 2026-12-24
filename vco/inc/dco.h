/*
 * dco.h - one oscillator = one timer with three outputs:
 *   reset : short pulse at the start of each period, discharges the ramp
 *   pulse : PWM, the pulse wave
 *   sub   : toggles once per period -> square one octave down
 */
#ifndef DCO_H
#define DCO_H

#include "dco_math.h"
#include "stm32f1xx.h"

typedef struct {
    TIM_TypeDef *tim;
    uint8_t ch_reset, ch_pulse, ch_sub;   /* timer channels 1..4 */
    uint8_t pulse_on_n;                   /* pulse on the CHxN pin (TIM1 only) */
    dco_regs_t regs;                      /* last values written */
} dco_t;

extern dco_t dco1;   /* TIM1 */
extern dco_t dco2;   /* TIM4 */

void dco_init(void);

/* Load new values; they take effect together at the next period start. */
void dco_apply(dco_t *d, const dco_regs_t *r);

/* Hard sync, done by the timers (no CPU, no jitter from interrupts):
 *   osc2: every OSC1 period start also restarts OSC2
 *   ext : a falling edge on PA15 restarts OSC1 (and OSC2, if osc2 is on) */
void dco_sync_osc2(int on);
void dco_sync_ext(int on);

#endif
