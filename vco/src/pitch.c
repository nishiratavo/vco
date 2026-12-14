/*
 * pitch.c - fixed-point pitch -> period conversion (no FPU needed).
 */
#include "pitch.h"

uint32_t pitch_exp2_neg_q31(uint32_t frac)
{
    const uint32_t shift = 16 - PITCH_EXP2_BITS;
    uint32_t i = (frac & 0xFFFF) >> shift;
    uint32_t f = frac & ((1u << shift) - 1);
    uint32_t a = pitch_exp2_neg_table[i];
    uint32_t d = a - pitch_exp2_neg_table[i + 1];
    /* linear interpolation; d < 2^23 and f < 2^8 so d * f fits in 32 bits */
    return a - ((d * f + (1u << (shift - 1))) >> shift);
}

uint32_t pitch_to_period(pitch_q16_t pitch)
{
    if (pitch < PITCH_MIN)
        pitch = PITCH_MIN;
    if (pitch > PITCH_MAX)
        pitch = PITCH_MAX;

    uint32_t octave = (uint32_t)pitch >> 16;
    uint32_t frac = (uint32_t)pitch & 0xFFFF;

    /* period = ref_period * 2^-(octave + frac)
     * ref_period_q8 (Q8) * exp2 (Q31) -> Q39, then shift down by the octave too */
    uint64_t x = (uint64_t)pitch_ref_period_q8 * pitch_exp2_neg_q31(frac);
    uint32_t shift = 39 + octave;
    return (uint32_t)((x + (1ull << (shift - 1))) >> shift);
}

pitch_q16_t pitch_from_cv(uint16_t raw16, const pitch_cal_t *cal)
{
    int64_t x = (int64_t)((int32_t)raw16 - cal->offset) * cal->gain;
    /* arithmetic shift with rounding */
    return (pitch_q16_t)((x + 32768) >> 16);
}

int pitch_cal_from_two_points(uint16_t raw_1v, uint16_t raw_3v,
                              uint16_t min_span, uint16_t max_span,
                              pitch_cal_t *cal)
{
    int32_t span = (int32_t)raw_3v - (int32_t)raw_1v;   /* raw16 counts per 2 V */
    int32_t mag = span < 0 ? -span : span;
    if (mag < min_span || mag > max_span)
        return 0;

    /* gain: 2 octaves per span, Q16 octaves per count in Q16 */
    int64_t gain = ((int64_t)2 * PITCH_OCTAVE * 65536 + mag / 2) / mag;
    if (span < 0)
        gain = -gain;     /* inverting front-end */
    /* offset: raw16 reading at 0 V = raw_1v - span / 2 */
    cal->offset = (int32_t)raw_1v - span / 2;
    cal->gain = (int32_t)gain;
    return 1;
}

static pitch_q16_t median3(pitch_q16_t a, pitch_q16_t b, pitch_q16_t c)
{
    if (a > b) { pitch_q16_t t = a; a = b; b = t; }
    if (b > c) b = c;
    return a > b ? a : b;
}

void pitch_smooth_init(pitch_smooth_t *s, pitch_q16_t initial)
{
    s->in[0] = s->in[1] = initial;
    s->acc = initial * (1 << PITCH_SMOOTH_FRAC);
}

pitch_q16_t pitch_smooth(pitch_smooth_t *s, pitch_q16_t target,
                         pitch_q16_t jump_threshold, unsigned shift)
{
    /* median of the last 3 inputs: a single bad frame never gets through */
    pitch_q16_t m = median3(s->in[0], s->in[1], target);
    s->in[0] = s->in[1];
    s->in[1] = target;

    int32_t x = m * (1 << PITCH_SMOOTH_FRAC);
    int32_t diff = x - s->acc;
    int32_t thr = jump_threshold * (1 << PITCH_SMOOTH_FRAC);
    if (diff > thr || diff < -thr)
        s->acc = x;                     /* new note: no glide */
    else
        s->acc += diff >> shift;        /* extra fraction bits: no dead band */
    return (s->acc + (1 << (PITCH_SMOOTH_FRAC - 1))) >> PITCH_SMOOTH_FRAC;
}
