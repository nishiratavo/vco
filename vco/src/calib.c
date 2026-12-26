/*
 * calib.c - two-point pitch CV calibration, see calib.h.
 */
#include "calib.h"
#include "config.h"
#include "debug.h"
#include "fm.h"
#include "stm32f1xx_hal.h"

/* raw16 counts per input volt and at 0 V, from the default front-end */
#define RAW16_PER_V   (CV_ADC_V_PER_V / CV_ADC_VREF * 65536.0)
#define RAW16_AT_0V   (CV_ADC_V_AT_0V / CV_ADC_VREF * 65536.0)

/* Expected 1 V -> 3 V span and the accepted window */
#define SPAN_EXPECTED ((int32_t)(2.0 * RAW16_PER_V))
#define SPAN_ABS      (SPAN_EXPECTED < 0 ? -SPAN_EXPECTED : SPAN_EXPECTED)
#define SPAN_MIN      ((uint16_t)(SPAN_ABS * (1.0 - CAL_SPAN_TOLERANCE)))
#define SPAN_MAX      ((uint16_t)(SPAN_ABS * (1.0 + CAL_SPAN_TOLERANCE)))

/* ADC pin voltage for 1 V and 3 V at the input, in mV (for the prompts) */
#define PIN_MV(v)     ((int32_t)((CV_ADC_V_AT_0V + CV_ADC_V_PER_V * (v)) * 1000.0 + 0.5))

#define NUM_INPUTS    (HW_HAS_PITCH2_CV ? 2 : 1)
static const uint8_t pitch_channel[2] = {CV_PITCH1, CV_PITCH2};
static const uint8_t fm_channel[2] = {CV_FM1, CV_FM2};

typedef enum { IDLE, WAIT_1V, READ_1V, WAIT_3V, READ_3V, WAIT_FM, READ_FM } state_t;
static state_t state;

/* capture, shared with the interrupt */
static const uint8_t *cap_channel = pitch_channel;
static volatile uint32_t cap_remaining;
static volatile uint32_t cap_sum[2];
static volatile uint16_t cap_min[2], cap_max[2];
static uint16_t reading_1v[2];

void calib_defaults(settings_t *s)
{
    for (int i = 0; i < SETTINGS_NUM_OSC; i++) {
        s->cal[i].offset = (int32_t)RAW16_AT_0V;
        s->cal[i].gain = (int32_t)(65536.0 * 65536.0 / RAW16_PER_V);
    }
    settings_seal(s);
}

/* stored values must still fit the front-end in config.h */
static int plausible(const pitch_cal_t *c)
{
    if (c->gain == 0)
        return 0;
    int32_t span = (int32_t)(((int64_t)2 << 32) / c->gain);   /* raw16 per 2 V */
    int32_t mag = span < 0 ? -span : span;
    return (span > 0) == (SPAN_EXPECTED > 0) && mag >= SPAN_MIN && mag <= SPAN_MAX;
}

void calib_load(settings_t *s)
{
    int ok = settings_load(s);     /* all zero if there is none */
    for (int i = 0; ok && i < SETTINGS_NUM_OSC; i++)
        ok = plausible(&s->cal[i]);
    if (ok) {
        debug_str("calibration loaded from flash\n");
    } else {
        calib_defaults(s);
        debug_str("no stored calibration, using defaults (press c to calibrate)\n");
    }
}

void calib_feed(const uint16_t raw16[CV_COUNT])
{
    if (!cap_remaining)
        return;
    for (int i = 0; i < 2; i++) {
        uint16_t v = raw16[cap_channel[i]];
        cap_sum[i] += v;
        if (v < cap_min[i]) cap_min[i] = v;
        if (v > cap_max[i]) cap_max[i] = v;
    }
    cap_remaining--;
}

static void capture_start(const uint8_t *channel)
{
    __disable_irq();
    cap_channel = channel;
    for (int i = 0; i < 2; i++) {
        cap_sum[i] = 0;
        cap_min[i] = 0xFFFF;
        cap_max[i] = 0;
    }
    cap_remaining = CAL_AVERAGE_FRAMES;
    __enable_irq();
}

/* average of the capture for input i, and print it */
static uint16_t capture_result(int i)
{
    uint16_t avg = (uint16_t)((cap_sum[i] + CAL_AVERAGE_FRAMES / 2) / CAL_AVERAGE_FRAMES);
    debug_str(cap_channel == fm_channel ? "  fm" : "  cv");
    debug_u32(i + 1);
    debug_str(" raw ");
    debug_u32(avg);
    debug_str(" (spread ");
    debug_u32(cap_max[i] - cap_min[i]);
    debug_str(")\n");
    return avg;
}

static void prompt(int volts)
{
    debug_str("Apply ");
    debug_u32(volts);
    debug_str(".000 V to the pitch input");
    if (NUM_INPUTS > 1)
        debug_str("s (CV1 and CV2)");
    debug_str(" -- with the default front-end that is ");
    debug_fixed(PIN_MV(volts), 3);
    debug_str(" V at PA0 -- then press Enter (x = cancel)\n");
}

void calib_start(void)
{
    debug_str("\n-- pitch calibration --\n");
    prompt(1);
    state = WAIT_1V;
}

void calib_start_fm_zero(void)
{
    debug_str("\n-- FM zero --\nUnplug FM 1 and FM 2, then press Enter (x = cancel)\n");
    state = WAIT_FM;
}

int calib_active(void)
{
    return state != IDLE;
}

void calib_print(const settings_t *s)
{
    for (int i = 0; i < SETTINGS_NUM_OSC; i++) {
        /* raw16 per volt = 2^32 / gain (gain is Q16 octaves per count, in Q16) */
        int32_t per_v = (int32_t)(((int64_t)1 << 32) / s->cal[i].gain);
        debug_str("osc");
        debug_u32(i + 1);
        debug_str(" cal: raw at 0 V ");
        debug_i32(s->cal[i].offset);
        debug_str(", raw per V ");
        debug_i32(per_v);
        debug_str(" (default ");
        debug_i32((int32_t)RAW16_PER_V);
        debug_str(")");
        if (HW_HAS_MUX) {
            debug_str(", fm zero ");
            debug_i32(s->fm_zero[i]);
            debug_str(s->fm_zero[i] ? "" : " (not measured, press z)");
        }
        debug_str("\n");
    }
}

static void apply_and_save(settings_t *s, settings_t *next)
{
    settings_seal(next);
    __disable_irq();
    *s = *next;
    __enable_irq();
    calib_print(s);
    debug_str(settings_save(s) ? "saved to flash\n" : "FLASH WRITE FAILED (calibration active until reset)\n");
}

static void finish_fm(settings_t *s)
{
    settings_t next = *s;
    int ok = 1;
    for (int i = 0; i < 2; i++) {
        next.fm_zero[i] = capture_result(i);
        if (!fm_zero_plausible(next.fm_zero[i])) {
            debug_str("fm");
            debug_u32(i + 1);
            debug_str(" is not at 0 V (expected about ");
            debug_u32(fm_nominal_zero());
            debug_str(")\n");
            ok = 0;
        }
    }
    if (ok)
        apply_and_save(s, &next);
    else
        debug_str("FM zero NOT changed.\n");
    state = IDLE;
}

static void finish(settings_t *s)
{
    uint16_t reading_3v[2];
    settings_t next = *s;

    for (int i = 0; i < NUM_INPUTS; i++) {
        reading_3v[i] = capture_result(i);
        int32_t span = (int32_t)reading_3v[i] - reading_1v[i];
        if ((span > 0) != (SPAN_EXPECTED > 0) ||
            !pitch_cal_from_two_points(reading_1v[i], reading_3v[i], SPAN_MIN, SPAN_MAX,
                                       &next.cal[i])) {
            debug_str("cv");
            debug_u32(i + 1);
            debug_str(": span ");
            debug_i32(span);
            debug_str(" is not plausible (expected ");
            debug_i32(SPAN_EXPECTED);
            debug_str(" +-");
            debug_u32((uint32_t)(CAL_SPAN_TOLERANCE * 100.0));
            debug_str("%). Calibration NOT changed.\n");
            state = IDLE;
            return;
        }
    }
    if (NUM_INPUTS == 1)
        next.cal[1] = next.cal[0];   /* OSC2 follows CV1 */
    apply_and_save(s, &next);
    state = IDLE;
}

void calib_poll(int c, settings_t *s)
{
    int enter = c == '\r' || c == '\n';
    if ((state == WAIT_1V || state == WAIT_3V || state == WAIT_FM) && (c == 'x' || c == 27)) {
        debug_str("calibration cancelled\n");
        state = IDLE;
        return;
    }

    switch (state) {
    case IDLE:
        break;
    case WAIT_1V:
        if (enter) {
            capture_start(pitch_channel);
            state = READ_1V;
        }
        break;
    case READ_1V:
        if (!cap_remaining) {
            for (int i = 0; i < NUM_INPUTS; i++)
                reading_1v[i] = capture_result(i);
            prompt(3);
            state = WAIT_3V;
        }
        break;
    case WAIT_3V:
        if (enter) {
            capture_start(pitch_channel);
            state = READ_3V;
        }
        break;
    case READ_3V:
        if (!cap_remaining)
            finish(s);
        break;
    case WAIT_FM:
        if (enter) {
            capture_start(fm_channel);
            state = READ_FM;
        }
        break;
    case READ_FM:
        if (!cap_remaining)
            finish_fm(s);
        break;
    }
}
