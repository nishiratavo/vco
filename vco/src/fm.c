/*
 * fm.c - see fm.h. All floating point here is compile-time constants.
 */
#include "fm.h"
#include "config.h"

#define ZERO       ((int32_t)(FM_ADC_V_AT_0V / CV_ADC_VREF * 65536.0 + 0.5))
#define ZERO_TOL   ((int32_t)(FM_ZERO_TOLERANCE_V / CV_ADC_VREF * 65536.0))
#define VOLT_PER_V (CV_ADC_VREF / FM_ADC_V_PER_V)      /* input volts per full ADC scale */
/* full amount: Q16 octaves per raw16 step, in Q8 */
#define GAIN_Q8    ((int32_t)(VOLT_PER_V * FM_MAX_OCT_PER_V * 256.0 - 0.5))
/* knob: 0 below the dead zone, 65535 a little before the end stop */
#define KNOB_LOW   655
#define KNOB_HIGH  64880

uint16_t fm_nominal_zero(void)
{
    return (uint16_t)ZERO;
}

int fm_zero_plausible(int32_t raw16)
{
    return raw16 >= ZERO - ZERO_TOL && raw16 <= ZERO + ZERO_TOL;
}

uint32_t fm_amount(uint16_t knob_raw)
{
    if (knob_raw <= KNOB_LOW)
        return 0;
    if (knob_raw >= KNOB_HIGH)
        return 65536;
    uint32_t x = ((uint32_t)(knob_raw - KNOB_LOW) << 16) / (KNOB_HIGH - KNOB_LOW);
    return (uint32_t)(((uint64_t)x * x) >> 16);
}

pitch_q16_t fm_pitch(uint16_t cv_raw, int32_t zero, uint16_t knob_raw)
{
    int64_t full = (int64_t)((int32_t)cv_raw - zero) * GAIN_Q8;   /* Q24 octaves */
    return (pitch_q16_t)(full * fm_amount(knob_raw) / (1 << 24));
}

int32_t fm_millivolts(uint16_t cv_raw, int32_t zero)
{
    return ((int32_t)cv_raw - zero) * (int32_t)(VOLT_PER_V * 1000.0 - 0.5) / 65536;
}
