/*
 * ramp.c - see ramp.h.
 */
#include "ramp.h"
#include "config.h"
#include "dco_math.h"

#define TARGET     ((int32_t)(RAMP_TARGET_V * RAMP_FB_RATIO / CV_ADC_VREF * 65536.0 + 0.5))
#define TOLERANCE  (TARGET / 250)         /* 0.4 %: good enough, next point */
#define ACCEPT     (TARGET / 50)          /* 2 %: still fine if it gets no better */
#define CLIPPED    (4050 * 16)            /* the feedback buffer is at its rail */
#define NO_SIGNAL  (40 * 16)              /* about 0.05 V of ramp */
#define MAX_TRIES  14
#define RAMP_MAX_LIMITED_POINT 2         /* C4 */

static uint32_t charge_k;                 /* nominal Q4 code * period */
static uint16_t nominal[RAMP_POINTS];

void ramp_init(void)
{
    charge_k = DAC_MAX_CODE * pitch_to_period(PITCH_MAX);
    for (int i = 0; i < RAMP_POINTS; i++)
        nominal[i] = ramp_nominal((RAMP_FIRST_OCT + i) * PITCH_OCTAVE);
}

uint16_t ramp_nominal(pitch_q16_t pitch)
{
    uint32_t period = pitch_to_period(pitch);
    uint32_t code = (charge_k * 16u + period / 2) / period;
    return code > RAMP_CODE_MAX ? RAMP_CODE_MAX : (uint16_t)code;
}

static uint16_t clamp_code(int32_t c)
{
    return c < 0 ? 0 : c > RAMP_CODE_MAX ? RAMP_CODE_MAX : (uint16_t)c;
}

uint16_t ramp_code(const ramp_table_t *t, pitch_q16_t pitch)
{
    uint16_t n = ramp_nominal(pitch);
    if (!t->valid)
        return n;

    /* segment; the end segments are extended below C2 and above C10 */
    int i = (pitch >> 16) - RAMP_FIRST_OCT;
    if (i < 0)
        i = 0;
    if (i > RAMP_POINTS - 2)
        i = RAMP_POINTS - 2;
    int32_t rise = (int32_t)t->code[i + 1] - t->code[i];
    int32_t run = (int32_t)nominal[i + 1] - nominal[i];
    return clamp_code(t->code[i] + (int32_t)((int64_t)rise * ((int32_t)n - nominal[i]) / run));
}

uint16_t ramp_dither(uint16_t *acc, uint16_t code_q4)
{
    /* Only where a DAC step matters. Higher up there are too few updates per
     * period to average, and a step is under 1 % anyway. */
    if (code_q4 >= RAMP_DITHER_BELOW * 16u) {
        *acc = 0;
        return (uint16_t)((code_q4 + 8u) >> 4) > DAC_MAX_CODE ? DAC_MAX_CODE
                                                             : (uint16_t)((code_q4 + 8u) >> 4);
    }
    uint16_t x = (uint16_t)(*acc + code_q4);
    *acc = x & 15u;
    return x >> 4;
}

/* ---- meter --------------------------------------------------------------- */

void ramp_meter_start(ramp_meter_t *m)
{
    *m = (ramp_meter_t){.lo = 0xFFFF};
}

int ramp_meter_feed(ramp_meter_t *m, uint16_t adc_max, uint16_t *height)
{
    if (++m->frame <= RAMP_SETTLE_FRAMES)
        return 0;
    if (adc_max > m->max)
        m->max = adc_max;
    if (m->frame < RAMP_SETTLE_FRAMES + RAMP_BLOCK_FRAMES)
        return 0;

    m->sum += m->max;
    if (m->max < m->lo) m->lo = m->max;
    if (m->max > m->hi) m->hi = m->max;
    m->max = 0;
    m->frame = RAMP_SETTLE_FRAMES;
    if (++m->blocks < RAMP_BLOCKS)
        return 0;
    *height = (uint16_t)((m->sum - m->lo - m->hi) * 16u / (RAMP_BLOCKS - 2u));
    return 1;
}

/* ---- calibration ---------------------------------------------------------- */

pitch_q16_t ramp_cal_pitch(const ramp_cal_t *c)
{
    return (RAMP_FIRST_OCT + c->point) * PITCH_OCTAVE;
}

static void begin_point(ramp_cal_t *c, int point, int32_t guess)
{
    c->point = (int8_t)point;
    c->tries = 0;
    c->have_last = 0;
    c->below = -1;
    c->above = RAMP_CODE_MAX + 1;
    c->code = clamp_code(guess);
    ramp_meter_start(&c->meter);
}

void ramp_cal_start(ramp_cal_t *c)
{
    *c = (ramp_cal_t){.state = RAMP_CAL_RUN};
    /* top first: offsets hardly matter there, so the first guess is close */
    begin_point(c, RAMP_POINTS - 1, nominal[RAMP_POINTS - 1]);
}

static void fail(ramp_cal_t *c, ramp_cal_error_t e)
{
    c->state = RAMP_CAL_FAILED;
    c->error = e;
}

static void finish_point(ramp_cal_t *c)
{
    int i = c->point;
    c->table.code[i] = (uint16_t)c->code;
    if (i == 0) {
        c->table.valid = 1;
        c->state = RAMP_CAL_DONE;
        return;
    }
    /* next octave down: the nominal code halves, so continue the line through
     * the last two points (or just halve, after the first) */
    int32_t guess = c->code / 2;
    if (i < RAMP_POINTS - 1)
        guess = c->code - ((int32_t)c->table.code[i + 1] - c->code) / 2;
    begin_point(c, i - 1, guess);
}

void ramp_cal_feed(ramp_cal_t *c, uint16_t adc_max)
{
    uint16_t h16;
    if (c->state != RAMP_CAL_RUN || !ramp_meter_feed(&c->meter, adc_max, &h16))
        return;

    int32_t h = h16, err = h - TARGET;
    int top = c->point == RAMP_POINTS - 1;
    c->height[c->point] = h16;
    c->tries++;

    if (err <= TOLERANCE && err >= -TOLERANCE) {
        finish_point(c);
        return;
    }
    if (err > 0)
        c->above = c->code;
    else
        c->below = c->code;

    if (err > 0 && c->code == 0) {
        /* A positive offset alone is too much. Expected at worst in the lowest
         * octaves; anywhere else the feedback is not following the DAC. */
        if (c->point > RAMP_MAX_LIMITED_POINT) {
            fail(c, RAMP_STUCK_HIGH);
            return;
        }
        c->limited |= (uint16_t)(1u << c->point);
        finish_point(c);
        return;
    }
    if (err < 0 && c->code == RAMP_CODE_MAX) {
        /* An open pin floats at some voltage. A real ramp grows with the code:
         * expect at least half of the proportional rise. */
        int follows = 1;
        if (c->have_last)
            follows = (int64_t)(h - c->last_height) * c->code * 2 >=
                      (int64_t)(c->code - c->last_code) * h;
        fail(c, h < NO_SIGNAL ? RAMP_NO_SIGNAL : follows ? RAMP_TOO_SMALL : RAMP_NOT_FOLLOWING);
        return;
    }
    if (c->above - c->below <= 1 || c->tries >= MAX_TRIES) {
        if (err <= ACCEPT && err >= -ACCEPT)
            finish_point(c);
        else
            fail(c, RAMP_UNSTABLE);
        return;
    }

    int32_t next;
    if (h >= CLIPPED) {                              /* real height unknown */
        next = c->tries < 5 ? c->code / 2 : 0;       /* still clipped: try without DAC */
        c->have_last = 0;
    } else if (h < NO_SIGNAL) {
        if (top && c->tries >= 3) {                  /* full scale tried or near */
            fail(c, RAMP_NO_SIGNAL);
            return;
        }
        next = c->code * 2 + 64;
        c->have_last = 0;
    } else {
        int32_t dc = c->code - c->last_code, dh = h - c->last_height;
        if (c->have_last && dc != 0 && (dc > 0) == (dh > 0) && dh != 0)
            next = c->code - (int32_t)((int64_t)err * dc / dh);      /* secant */
        else
            next = (int32_t)((int64_t)c->code * TARGET / h);         /* scale */
        c->have_last = 1;
        c->last_code = c->code;
        c->last_height = h;
    }
    /* Always move, and in the right direction: in the lowest octaves a small
     * correction can round to nothing. */
    if (err < 0 && next <= c->below)
        next = c->below + 1;
    if (err > 0 && next >= c->above)
        next = c->above - 1;
    next = clamp_code(next);
    /* a code already known to be wrong: take the middle of what is left */
    if (next <= c->below || next >= c->above)
        next = (c->below + c->above) / 2;
    c->code = clamp_code(next);
    ramp_meter_start(&c->meter);
}
