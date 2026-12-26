/*
 * fm.h - FM input and amount knob -> pitch offset (pure C, host-testable).
 *
 * Exponential FM: octaves = volts * amount, amount 0..FM_MAX_OCT_PER_V. The
 * knob is squared, so vibrato depths are easy to set. The result is added
 * after the pitch smoothing and follows the input at CONTROL_HZ.
 */
#ifndef FM_H
#define FM_H

#include <stdint.h>
#include "pitch.h"

/* Reading for 0 V at the jack with ideal parts */
uint16_t fm_nominal_zero(void);

/* 1 if a measured zero is close enough to be one (nothing plugged in) */
int fm_zero_plausible(int32_t raw16);

/* Knob reading -> amount, Q16 of the maximum. Exactly 0 at the bottom. */
uint32_t fm_amount(uint16_t knob_raw);

pitch_q16_t fm_pitch(uint16_t cv_raw, int32_t zero, uint16_t knob_raw);

/* Voltage at the jack in mV, for the status line */
int32_t fm_millivolts(uint16_t cv_raw, int32_t zero);

#endif
