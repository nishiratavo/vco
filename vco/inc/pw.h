/*
 * pw.h - pulse width from knob + CV (pure C, host-testable).
 *
 * duty = knob (50..95 %) + CV (10 %/V), limited to 5..95 %.
 * The CV may pull the duty below 50 %, so an LFO is not cut off at a square.
 */
#ifndef PW_H
#define PW_H

#include <stdint.h>

#define PW_SMOOTH_FRAC 8   /* extra state bits, so tiny steps are not lost */

typedef struct {
    int32_t knob, cv;      /* filtered raw16 << PW_SMOOTH_FRAC */
    int primed;            /* 0: take the next reading as it is */
} pw_smooth_t;

/* Reading that means "0 V at the PW CV jack" */
uint16_t pw_cv_zero(void);

/* Knob and CV readings (raw16) -> Q16 duty for dco_compute() */
uint32_t pw_duty(uint16_t knob_raw, uint16_t cv_raw);

/* Same, with each reading low-passed first */
uint32_t pw_update(pw_smooth_t *s, uint16_t knob_raw, uint16_t cv_raw);

#endif
