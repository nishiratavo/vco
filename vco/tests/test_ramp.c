/*
 * Host tests for ramp.c: runs the real calibration against a simulated ramp
 * core and feedback buffer. Build and run with `make test`.
 */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "dco_math.h"
#include "ramp.h"
#include "settings.h"

static int failures;
#define CHECK(cond, ...)                                     \
    do {                                                     \
        if (!(cond)) {                                       \
            failures++;                                      \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);      \
            printf(__VA_ARGS__);                             \
            printf("\n");                                    \
        }                                                    \
    } while (0)

/* ---- the analog side ----------------------------------------------------- */
typedef struct {
    double scale;        /* C, R and DAC tolerance: 1 = nominal */
    double offset;       /* total offset in V at the integrator input */
    double noise;        /* ADC noise, sigma in counts */
    double floating;     /* open pin: its voltage */
    int connected;       /* 0: nothing on the feedback pin */
    int follows_dac;     /* 0: stuck at full slope */
    double t, start;     /* now, start of this ramp period */
    double v;            /* ramp voltage */
    double buf;          /* MCP6004 output */
    uint16_t dither;
} core_t;

static double gauss(void)
{
    double s = 0;
    for (int i = 0; i < 12; i++)
        s += rand() / (RAND_MAX + 1.0);
    return s - 6.0;
}

/* One control update (0.5 ms): plays pitch with a Q4 code, returns the
 * highest ADC sample, and the true peak height through *peak. */
static uint16_t core_frame(core_t *c, pitch_q16_t pitch, uint16_t code_q4, double *peak)
{
    dco_regs_t r;
    dco_compute(pitch_to_period(pitch), DCO_DUTY_50, RAMP_RESET_NS, &r);
    double period = dco_regs_period(&r) / 72e6, reset = r.ccr_reset * (r.psc + 1.0) / 72e6;
    double vdac = ramp_dither(&c->dither, code_q4) * 2.048 / 4096.0;
    double slope = (2.0 * vdac * c->scale + c->offset) / (18e3 * 2.2e-9);
    if (!c->follows_dac)
        slope = 1e6;
    uint16_t max = 0;
    const int sub = 25;                    /* 2.5 us steps, 8 samples per frame */
    for (int n = 0; n < 8; n++) {
        for (int k = 0; k < sub; k++) {
            double dt = 1.0 / CV_TRIGGER_HZ / sub, end = c->t + dt;
            if (end >= c->start + period) {
                double top = c->v + slope * (c->start + period - c->t);
                if (peak && top > *peak)
                    *peak = top;
                c->start += period;
                double on = end - c->start - reset;
                c->v = on > 0 ? slope * on : 0;
            } else {
                double on = end - fmax(c->t, c->start + reset);
                if (on > 0)
                    c->v += slope * on;
            }
            if (c->v > 10.5) c->v = 10.5;       /* TL074 rail */
            if (c->v < -10.5) c->v = -10.5;
            c->t = end;
            /* MCP6004: 0.6 V/us, clips at its rails */
            double want = fmin(fmax(c->v * RAMP_FB_RATIO, 0.0), 3.29), d = want - c->buf;
            double lim = 0.6e6 * dt;
            c->buf += d > lim ? lim : d < -lim ? -lim : d;
        }
        double counts = (c->connected ? c->buf : c->floating) / 3.3 * 4096.0 + c->noise * gauss();
        int s = (int)floor(counts);
        s = s < 0 ? 0 : s > 4095 ? 4095 : s;
        if (s > max)
            max = (uint16_t)s;
    }
    return max;
}

static core_t core(double scale, double offset)
{
    core_t c = {.scale = scale, .offset = offset, .noise = 1.5, .connected = 1, .follows_dac = 1};
    return c;
}

static int calibrate(core_t *c, ramp_cal_t *cal)
{
    int frames = 0;
    ramp_cal_start(cal);
    while (cal->state == RAMP_CAL_RUN && ++frames < 400000)
        ramp_cal_feed(cal, core_frame(c, ramp_cal_pitch(cal), (uint16_t)cal->code, NULL));
    CHECK(cal->state != RAMP_CAL_RUN, "calibration never ends");
    return frames;
}

/* mean peak height of the ramp with a table, over ~0.3 s */
static double height(core_t *c, const ramp_table_t *t, pitch_q16_t p)
{
    double sum = 0;
    int n = 0;
    uint16_t code = ramp_code(t, p);
    for (int i = 0; i < 100; i++)
        core_frame(c, p, code, NULL);
    for (int i = 0; i < 10; i++) {
        double pk = 0;
        for (int k = 0; k < 64; k++)
            core_frame(c, p, code, &pk);
        sum += pk;
        n++;
    }
    return sum / n;
}

/* ---- tests ---------------------------------------------------------------- */

static void test_nominal(void)
{
    ramp_table_t none = {.valid = 0};
    CHECK(ramp_code(&none, PITCH_MAX) == RAMP_CODE_MAX, "top %u", ramp_code(&none, PITCH_MAX));
    int down = ramp_code(&none, PITCH_MAX - PITCH_OCTAVE);
    CHECK(abs(down - RAMP_CODE_MAX / 2) <= 8, "octave down %d", down);
    CHECK(ramp_code(&none, PITCH_MAX + 9999) == RAMP_CODE_MAX, "clamped");
    CHECK(abs(ramp_nominal(6 * PITCH_OCTAVE) / 16 - 215) <= 1, "oct 6");
}

static void test_table(void)
{
    /* scale + offset errors are followed exactly between the points */
    ramp_table_t t = {.valid = 1};
    for (int i = 0; i < RAMP_POINTS; i++)
        t.code[i] = (uint16_t)(0.9 * ramp_nominal((RAMP_FIRST_OCT + i) * PITCH_OCTAVE) + 100);
    for (pitch_q16_t p = 0; p <= PITCH_MAX; p += 777) {
        double want = fmin(0.9 * ramp_nominal(p) + 100, RAMP_CODE_MAX);
        CHECK(fabs(ramp_code(&t, p) - want) < 3 + want * 1e-4, "pitch %d: %u, want %.1f", p,
              ramp_code(&t, p), want);
    }
}

static void test_dither(void)
{
    for (unsigned q = 0; q <= RAMP_CODE_MAX; q += q < 4096 ? 1 : 97) {
        uint16_t acc = 0;
        unsigned sum = 0, lo = 9999, hi = 0;
        for (int i = 0; i < 16; i++) {
            unsigned c = ramp_dither(&acc, (uint16_t)q);
            sum += c;
            if (c < lo) lo = c;
            if (c > hi) hi = c;
        }
        if (q < RAMP_DITHER_BELOW * 16u)
            CHECK(sum == q && hi - lo <= 1, "code %u/16: sum %u, %u..%u", q, sum, lo, hi);
        else
            CHECK(hi == lo && abs((int)(hi * 16) - (int)q) <= 8 && hi <= 4095, "code %u/16: %u", q, hi);
    }
}

static void test_calibration(void)
{
    static const double scales[] = {0.88, 1.0, 1.12}, offsets[] = {-0.009, 0.0, 0.009};
    double worst_before = 0, worst = 0;
    int longest = 0;
    for (int s = 0; s < 3; s++)
        for (int o = 0; o < 3; o++) {
            core_t c = core(scales[s], offsets[o]);
            ramp_cal_t cal;
            int frames = calibrate(&c, &cal);
            if (frames > longest)
                longest = frames;
            CHECK(cal.state == RAMP_CAL_DONE && !cal.limited, "scale %.2f offset %.3f: error %d at %d, limited %x",
                  scales[s], offsets[o], cal.error, cal.point, cal.limited);
            if (cal.state != RAMP_CAL_DONE)
                continue;
            ramp_table_t none = {.valid = 0};
            /* the nine points and in between (thirds of an octave) */
            for (pitch_q16_t p = 2 * PITCH_OCTAVE; p <= 10 * PITCH_OCTAVE; p += PITCH_OCTAVE / 3) {
                double e = height(&c, &cal.table, p) / RAMP_TARGET_V - 1;
                double b = height(&c, &none, p) / RAMP_TARGET_V - 1;
                if (fabs(e) > fabs(worst)) worst = e;
                if (fabs(b) > fabs(worst_before)) worst_before = b;
                CHECK(fabs(e) < 0.02, "scale %.2f offset %.3f oct %.2f: %+.1f %%", scales[s],
                      offsets[o], p / 65536.0, e * 100);
            }
        }
    printf("ramp height, C2..C10, parts +-12 %%, offset +-9 mV: worst error %+.1f %% before, "
           "%+.2f %% after; takes up to %.0f s\n",
           worst_before * 100, worst * 100, longest / (double)CONTROL_HZ);
}

/* C2 with offsets is the hardest case (few DAC steps): try many noise patterns */
static void test_repeatable(void)
{
    int longest = 0;
    for (int seed = 0; seed < 60; seed++) {
        srand((unsigned)seed);
        double off = (seed % 7 - 3) * 0.003;
        core_t c = core(0.9 + 0.05 * (seed % 5), off);
        ramp_cal_t cal;
        int frames = calibrate(&c, &cal);
        if (frames > longest)
            longest = frames;
        CHECK(cal.state == RAMP_CAL_DONE && !cal.limited, "seed %d offset %.3f: error %d at %d",
              seed, off, cal.error, cal.point);
        double e = height(&c, &cal.table, 2 * PITCH_OCTAVE) / RAMP_TARGET_V - 1;
        CHECK(fabs(e) < 0.02, "seed %d offset %.3f: C2 %+.1f %%", seed, off, e * 100);
    }
    printf("60 simulated modules calibrated, slowest %.0f s\n", longest / (double)CONTROL_HZ);
}

static void test_noise(void)
{
    core_t c = core(1.0, 0.004);
    c.noise = 6;                  /* a bad breadboard */
    ramp_cal_t cal;
    calibrate(&c, &cal);
    CHECK(cal.state == RAMP_CAL_DONE, "noisy: error %d at %d", cal.error, cal.point);
    for (int o = 2; o <= 10; o++) {
        double e = height(&c, &cal.table, o * PITCH_OCTAVE) / RAMP_TARGET_V - 1;
        CHECK(fabs(e) < 0.03, "noisy oct %d: %+.1f %%", o, e * 100);
    }
}

static void test_big_offset(void)
{
    /* more offset than C2 needs altogether: only the lowest notes suffer */
    core_t c = core(1.0, 0.020);
    ramp_cal_t cal;
    calibrate(&c, &cal);
    CHECK(cal.state == RAMP_CAL_DONE && cal.limited == 1, "error %d at %d, limited %x", cal.error,
          cal.point, cal.limited);
    for (int o = 3; o <= 10; o++) {
        double e = height(&c, &cal.table, o * PITCH_OCTAVE) / RAMP_TARGET_V - 1;
        CHECK(fabs(e) < 0.02, "oct %d: %+.1f %%", o, e * 100);
    }
}

static void test_faults(void)
{
    ramp_cal_t cal;
    core_t c = core(1.0, 0);
    c.connected = 0;
    calibrate(&c, &cal);
    CHECK(cal.state == RAMP_CAL_FAILED && cal.error == RAMP_NO_SIGNAL, "pin at 0 V: %d", cal.error);

    /* measured on the Blue Pill with PB0 and PB1 open: 3.18 and 3.37 V of "ramp" */
    c.floating = 3.18 * RAMP_FB_RATIO;
    calibrate(&c, &cal);
    CHECK(cal.state == RAMP_CAL_FAILED && cal.error == RAMP_NOT_FOLLOWING, "open pin: %d", cal.error);

    c = core(1.0, 0);
    c.follows_dac = 0;
    calibrate(&c, &cal);
    CHECK(cal.state == RAMP_CAL_FAILED && cal.error == RAMP_STUCK_HIGH, "stuck: %d", cal.error);

    c = core(0.6, 0);
    calibrate(&c, &cal);
    CHECK(cal.state == RAMP_CAL_FAILED && cal.error == RAMP_TOO_SMALL, "weak: %d", cal.error);
    CHECK(!cal.table.valid, "failed table is not marked valid");
}

static void test_upgrade(void)
{
    /* what version 1 stored on the Blue Pill (the page dumped on hardware) */
    static const uint8_t v1[] = {
        0x56, 0x43, 0x4f, 0x31, 0x01, 0, 0, 0, 0x6a, 0xff, 0xff, 0xff, 0xea, 0xf6, 0x07, 0,
        0x6a, 0xff, 0xff, 0xff, 0xea, 0xf6, 0x07, 0, 0x6d, 0xcc, 0x99, 0x41};
    settings_t s;
    CHECK(settings_from_old(v1, &s), "version 1 accepted");
    CHECK(s.cal[1].offset == -150 && s.cal[1].gain == 521962, "pitch calibration kept");
    CHECK(!s.ramp[0].valid && !s.ramp[1].valid && settings_valid(&s), "ramp empty, sealed");
    uint8_t bad[sizeof v1];
    memcpy(bad, v1, sizeof bad);
    bad[9] ^= 1;
    CHECK(!settings_from_old(bad, &s), "damaged version 1 rejected");

    /* version 2: everything up to the FM zero, then the crc */
    settings_t two;
    memset(&two, 0, sizeof two);
    memcpy(two.cal, s.cal, sizeof two.cal);
    two.ramp[1].valid = 1;
    two.magic = SETTINGS_MAGIC;
    two.version = 2;
    uint8_t v2[sizeof two];
    memset(v2, 0xFF, sizeof v2);
    memcpy(v2, &two, offsetof(settings_t, fm_zero));
    uint32_t crc = ~0u;
    for (size_t i = 0; i < offsetof(settings_t, fm_zero); i++) {
        crc ^= v2[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    crc = ~crc;
    memcpy(v2 + offsetof(settings_t, fm_zero), &crc, sizeof crc);
    memset(&s, 0xAA, sizeof s);
    CHECK(settings_from_old(v2, &s), "version 2 accepted");
    CHECK(s.cal[1].gain == 521962 && s.ramp[1].valid == 1 && s.fm_zero[0] == 0 && s.fm_zero[1] == 0 &&
          settings_valid(&s), "version 2 kept, FM zero not measured");
    v2[12] ^= 1;
    CHECK(!settings_from_old(v2, &s), "damaged version 2 rejected");
}

int main(void)
{
    ramp_init();
    test_nominal();
    test_table();
    test_dither();
    test_calibration();
    test_repeatable();
    test_noise();
    test_big_offset();
    test_faults();
    test_upgrade();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("all ramp tests passed\n");
    return 0;
}
