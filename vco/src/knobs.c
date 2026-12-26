/*
 * knobs.c - see knobs.h.
 */
#include "knobs.h"
#include "config.h"
#include "pitch.h"

void knobs_init(knobs_t *k)
{
    for (int i = 0; i < KNOB_COUNT; i++) {
        k->acc[i] = 0;
        k->value[i] = 0;
    }
    k->value[KNOB_TUNE1] = k->value[KNOB_TUNE2] = 32768;
    k->value[KNOB_FINE1] = k->value[KNOB_FINE2] = 32768;
    k->seen = 0;
    k->channel = 0;
    k->settled = 0;
}

unsigned knobs_feed(knobs_t *k, uint16_t raw16)
{
    if (!k->settled) {
        k->settled = 1;
        return k->channel;
    }

    unsigned c = k->channel;
    int32_t in = (int32_t)raw16 << KNOBS_SMOOTH_FRAC;
    if (k->seen & (1u << c)) {
        k->acc[c] += (in - k->acc[c]) / (1 << KNOB_SMOOTH_SHIFT);
    } else {
        k->acc[c] = in;
        k->seen |= (uint8_t)(1u << c);
    }
    k->value[c] = (uint16_t)(k->acc[c] >> KNOBS_SMOOTH_FRAC);

    k->channel = (uint8_t)((c + 1) % KNOB_COUNT);
    k->settled = 0;
    return k->channel;
}

int32_t knobs_fine_pitch(uint16_t raw16)
{
    return ((int32_t)raw16 - 32768) * PITCH_SEMITONES(FINE_RANGE_SEMITONES) / 32768;
}
