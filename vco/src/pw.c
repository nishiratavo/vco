/*
 * pw.c - see pw.h. All floating point here is compile-time constants.
 */
#include "pw.h"
#include "config.h"

#define CV_ZERO ((int32_t)(PW_CV_ADC_V_AT_0V / CV_ADC_VREF * 65536.0 + 0.5))
/* Q16 duty per raw16 step, itself in Q16 */
#define CV_GAIN ((int32_t)(PW_CV_DUTY_PER_V * CV_ADC_VREF / PW_CV_ADC_V_PER_V * 65536.0))

uint16_t pw_cv_zero(void)
{
    return (uint16_t)CV_ZERO;
}

uint32_t pw_duty(uint16_t knob_raw, uint16_t cv_raw)
{
    int32_t duty = (int32_t)(PW_KNOB_MIN +
                   (((uint64_t)knob_raw * (PW_KNOB_MAX - PW_KNOB_MIN)) >> 16));
    duty += (int32_t)(((int64_t)((int32_t)cv_raw - CV_ZERO) * CV_GAIN) / 65536);

    if (duty < (int32_t)PW_LIMIT_MIN)
        duty = PW_LIMIT_MIN;
    if (duty > (int32_t)PW_LIMIT_MAX)
        duty = PW_LIMIT_MAX;
    return (uint32_t)duty;
}

static uint16_t one_pole(int32_t *acc, uint16_t in, unsigned shift)
{
    *acc += (((int32_t)in << PW_SMOOTH_FRAC) - *acc) / (1 << shift);
    return (uint16_t)(*acc >> PW_SMOOTH_FRAC);
}

uint32_t pw_update(pw_smooth_t *s, uint16_t knob_raw, uint16_t cv_raw)
{
    if (!s->primed) {
        s->knob = (int32_t)knob_raw << PW_SMOOTH_FRAC;
        s->cv = (int32_t)cv_raw << PW_SMOOTH_FRAC;
        s->primed = 1;
    }
    uint16_t k = one_pole(&s->knob, knob_raw, PW_KNOB_SMOOTH_SHIFT);
    uint16_t c = one_pole(&s->cv, cv_raw, PW_CV_SMOOTH_SHIFT);
    return pw_duty(k, c);
}
