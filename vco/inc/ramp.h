/*
 * ramp.h - constant ramp height: correction table and its calibration.
 * Pure C, no HAL; also compiled on the host for tests.
 *
 * Ideally the charge code is proportional to the frequency (the "nominal"
 * code). Real parts add a scale error (C, R, DAC) and an offset (op-amps,
 * DAC); the offset dominates in the low octaves, where the code is tiny.
 * The table holds the code that gave the wanted height at C2..C10. In
 * between, the code is interpolated linearly against the nominal code, which
 * is exact for any scale + offset error.
 *
 * Codes are Q4 (1/16 DAC step). ramp_dither() turns them into whole codes
 * whose average is right: at C2 one DAC step alone would be 7 % of height.
 */
#ifndef RAMP_H
#define RAMP_H

#include <stdint.h>
#include "pitch.h"

#define RAMP_FIRST_OCT 2
#define RAMP_POINTS    9                      /* C2 .. C10 */
#define RAMP_CODE_MAX  (4095 * 16)            /* Q4 */

typedef struct {
    uint16_t code[RAMP_POINTS];   /* Q4 DAC code at each octave */
    uint16_t valid;               /* 0 = not calibrated, use the nominal code */
} ramp_table_t;

void ramp_init(void);                         /* call once before the rest */

/* Q4 DAC code for a pitch */
uint16_t ramp_code(const ramp_table_t *t, pitch_q16_t pitch);
uint16_t ramp_nominal(pitch_q16_t pitch);

/* Q4 code -> whole DAC code; call once per control update */
uint16_t ramp_dither(uint16_t *acc, uint16_t code_q4);

/* ---- Height meter: 12-bit ADC maxima, one per control update ------------ */
/* The samples are not synchronous with the ramp, so the highest of many is
 * the height. Several blocks are measured; the highest and lowest are dropped. */
#define RAMP_SETTLE_FRAMES 128u               /* 64 ms after a change */
#define RAMP_BLOCK_FRAMES  128u               /* 64 ms = 1024 samples */
#define RAMP_BLOCKS        6u

typedef struct {
    uint16_t frame;
    uint16_t max;
    uint8_t blocks;
    uint16_t lo, hi;
    uint32_t sum;
} ramp_meter_t;

void ramp_meter_start(ramp_meter_t *m);
/* 1 when done; *height is then in 1/16 ADC counts */
int ramp_meter_feed(ramp_meter_t *m, uint16_t adc_max, uint16_t *height);

/* ---- Calibration of one oscillator -------------------------------------- */
typedef enum { RAMP_CAL_IDLE, RAMP_CAL_RUN, RAMP_CAL_DONE, RAMP_CAL_FAILED } ramp_cal_state_t;
typedef enum {
    RAMP_OK,
    RAMP_NO_SIGNAL,      /* nothing on the feedback pin */
    RAMP_STUCK_HIGH,     /* too tall and the DAC does not change it */
    RAMP_TOO_SMALL,      /* DAC at full scale is not enough */
    RAMP_NOT_FOLLOWING,  /* a reading, but the DAC does not change it */
    RAMP_UNSTABLE        /* did not settle on the target */
} ramp_cal_error_t;

typedef struct {
    ramp_cal_state_t state;
    ramp_cal_error_t error;
    int8_t point;                    /* index being measured, counts down */
    uint8_t tries;
    uint8_t have_last;
    int32_t code;                    /* Q4 code to play now */
    int32_t last_code, last_height;
    int32_t below, above;            /* codes known to be too low / too high */
    ramp_meter_t meter;
    uint16_t height[RAMP_POINTS];    /* last height measured at each point */
    uint16_t limited;                /* bit n: point n too tall even at code 0 */
    ramp_table_t table;              /* result */
} ramp_cal_t;

void ramp_cal_start(ramp_cal_t *c);
/* Feed one maximum per control update while state is RAMP_CAL_RUN. Play
 * ramp_cal_pitch() with DAC code c->code; both may change on every call. */
void ramp_cal_feed(ramp_cal_t *c, uint16_t adc_max);
pitch_q16_t ramp_cal_pitch(const ramp_cal_t *c);

#endif
