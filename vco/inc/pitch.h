/*
 * pitch.h - pitch math (pure C, no HAL; also compiled on the host for tests).
 *
 * Pitch is a signed Q16 number of octaves: 65536 = 1 octave = 1 V at a
 * 1 V/oct input. Pitch 0 is C0 (16.3516 Hz).
 */
#ifndef PITCH_H
#define PITCH_H

#include <stdint.h>

typedef int32_t pitch_q16_t;

#define PITCH_TIMER_HZ    72000000u
#define PITCH_REF_HZ      16.351597831287414   /* C0, for tests/printing only */
#define PITCH_OCTAVE      65536
#define PITCH_SEMITONES(n) ((pitch_q16_t)(((int64_t)(n) * PITCH_OCTAVE) / 12))
#define PITCH_CENTS(n)     ((pitch_q16_t)(((int64_t)(n) * PITCH_OCTAVE) / 1200))

/* Allowed pitch range: C0 (16.35 Hz) .. ~19.9 kHz */
#define PITCH_MIN 0
#define PITCH_MAX (10 * PITCH_OCTAVE + PITCH_OCTAVE / 4)

#define PITCH_EXP2_BITS 8   /* table has 2^BITS + 1 entries */

extern const uint32_t pitch_ref_period_q8;
extern const uint32_t pitch_exp2_neg_table[(1 << PITCH_EXP2_BITS) + 1];

/* Calibration of a 1 V/oct input.
 * raw16 is the oversampled ADC value scaled to 0..65535.
 * octaves = (raw16 - offset) * gain / 65536   (gain is Q16 octaves per raw16 step, Q16)
 * Use a negative gain for an inverting front-end. */
typedef struct {
    int32_t offset;
    int32_t gain;
} pitch_cal_t;

/* 2^(-frac/65536) in Q31, frac = 0..65535 (result in (2^30, 2^31]) */
uint32_t pitch_exp2_neg_q31(uint32_t frac);

/* Period in timer counts (72 MHz, no prescaler) for a pitch, rounded.
 * The pitch is clamped to [PITCH_MIN, PITCH_MAX]. */
uint32_t pitch_to_period(pitch_q16_t pitch);

/* 1 V/oct ADC reading -> pitch offset in Q16 octaves */
pitch_q16_t pitch_from_cv(uint16_t raw16, const pitch_cal_t *cal);

/* Two-point calibration (like Braids/Plaits): raw16 readings with exactly
 * 1 V and 3 V at the input. Returns 0 and leaves *cal untouched if the
 * readings are implausible (expected span of 2 V given as a window of
 * |raw_3v - raw_1v| in raw16 counts). */
int pitch_cal_from_two_points(uint16_t raw_1v, uint16_t raw_3v,
                              uint16_t min_span, uint16_t max_span,
                              pitch_cal_t *cal);

/* Adaptive smoothing (like Elements/Plaits): jumps straight to the new pitch
 * when it moves by more than jump_threshold (a new note), otherwise a
 * one-pole low-pass with coefficient 2^-shift to remove ADC jitter. */
pitch_q16_t pitch_smooth(pitch_q16_t *state, pitch_q16_t target,
                         pitch_q16_t jump_threshold, unsigned shift);

#endif
