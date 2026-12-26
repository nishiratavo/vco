/*
 * knobs.h - the eight panel pots, read one after the other through a
 * 74HC4051 (pure C, host-testable).
 *
 * Every control frame brings one averaged reading of the multiplexer output.
 * Each channel stays selected for two frames and only the second one counts:
 * by then the charge left over from the previous pot has drained into the
 * new pot's 100 nF. All eight take 16 frames, 125 rounds a second.
 */
#ifndef KNOBS_H
#define KNOBS_H

#include <stdint.h>

/* Index = 74HC4051 channel (A0..A7, U302 in hardware/vco) */
enum {
    KNOB_PW2 = 0,
    KNOB_FM2,
    KNOB_FM1,
    KNOB_PW1,
    KNOB_TUNE2,
    KNOB_FINE2,
    KNOB_FINE1,
    KNOB_TUNE1,
    KNOB_COUNT
};

#define KNOBS_SMOOTH_FRAC 8

typedef struct {
    int32_t acc[KNOB_COUNT];              /* filtered raw16 << KNOBS_SMOOTH_FRAC */
    volatile uint16_t value[KNOB_COUNT];  /* the same, raw16 */
    uint8_t seen;                         /* bit per channel: has had a reading */
    uint8_t channel;                      /* selected now */
    uint8_t settled;                      /* 0: next frame is the one to ignore */
} knobs_t;

/* Until the first reading: TUNE and FINE centred, PW and FM at zero.
 * Select channel 0 before the first frame. */
void knobs_init(knobs_t *k);

/* One reading of the selected channel; returns the channel to select now. */
unsigned knobs_feed(knobs_t *k, uint16_t raw16);

/* FINE knob -> pitch offset, +-FINE_RANGE_SEMITONES */
int32_t knobs_fine_pitch(uint16_t raw16);

#endif
