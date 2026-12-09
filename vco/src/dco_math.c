/*
 * dco_math.c - period -> PSC/ARR/CCR values.
 */
#include "dco_math.h"
#include "pitch.h"

void dco_compute(uint32_t period, uint32_t duty_q16, uint32_t reset_ns,
                 dco_regs_t *out)
{
    if (period < 2)
        period = 2;

    /* smallest divider with period / div <= 65536 */
    uint32_t div = (period + 0xFFFF) >> 16;          /* 1 .. 65536 */
    uint32_t ticks = (period + div / 2) / div;       /* 2 .. 65536 */

    /* reset pulse: ceil(reset_ns at 72 MHz / div), at least 1 tick,
     * never more than a quarter of the period */
    uint32_t reset_counts = (reset_ns * (PITCH_TIMER_HZ / 1000000u) + 999u) / 1000u;
    uint32_t reset_ticks = (reset_counts + div - 1) / div;
    if (reset_ticks < 1)
        reset_ticks = 1;
    if (reset_ticks > ticks / 4)
        reset_ticks = ticks / 4 ? ticks / 4 : 1;

    /* pulse: keep at least one tick high and one tick low */
    uint32_t pulse = (uint32_t)(((uint64_t)ticks * duty_q16 + 32768) >> 16);
    if (pulse < 1)
        pulse = 1;
    if (pulse > ticks - 1)
        pulse = ticks - 1;

    out->psc = (uint16_t)(div - 1);
    out->arr = (uint16_t)(ticks - 1);
    out->ccr_reset = (uint16_t)reset_ticks;
    out->ccr_pulse = (uint16_t)pulse;
}
