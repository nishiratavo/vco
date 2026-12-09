/*
 * dco_math.h - turns a period (in 72 MHz counts) into timer register values.
 * Pure C, no HAL; also compiled on the host for tests.
 */
#ifndef DCO_MATH_H
#define DCO_MATH_H

#include <stdint.h>

typedef struct {
    uint16_t psc;        /* prescaler register (divider - 1) */
    uint16_t arr;        /* auto-reload register (ticks - 1) */
    uint16_t ccr_reset;  /* ramp reset pulse width, in ticks */
    uint16_t ccr_pulse;  /* pulse output high time, in ticks */
} dco_regs_t;

/* Duty cycle in Q16: 32768 = 50 % */
#define DCO_DUTY_50 32768u

/*
 * period    : wanted period in 72 MHz counts (>= 2)
 * duty_q16  : pulse wave duty cycle
 * reset_ns  : width of the ramp reset pulse
 *
 * The prescaler is the smallest that keeps ARR within 16 bits, which keeps
 * at least 32768 ticks per period below ~2.2 kHz: < 0.03 cents of error.
 */
void dco_compute(uint32_t period, uint32_t duty_q16, uint32_t reset_ns,
                 dco_regs_t *out);

/* Actual period produced by a set of registers, in 72 MHz counts */
static inline uint32_t dco_regs_period(const dco_regs_t *r)
{
    return ((uint32_t)r->psc + 1) * ((uint32_t)r->arr + 1);
}

/*
 * Ramp charge voltage for a constant ramp amplitude: proportional to the
 * frequency, i.e. k / period. k sets the scale (k = full_scale * period at
 * which the DAC reaches full_scale). Clamped to max_code.
 */
static inline uint16_t dco_charge_code(uint32_t period, uint32_t k, uint16_t max_code)
{
    uint32_t code = (k + period / 2) / period;
    return code > max_code ? max_code : (uint16_t)code;
}

#endif
