/*
 * Host tests for the multiplexed knobs and the FM inputs. Run with:  make test
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "fm.h"
#include "knobs.h"

static int failures;

#define CHECK(cond, ...)                                     \
    do {                                                     \
        if (!(cond)) {                                       \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);      \
            printf(__VA_ARGS__);                             \
            printf("\n");                                    \
            failures++;                                      \
        }                                                    \
    } while (0)

/* Eight 10k pots with 100 nF each; the common node of the multiplexer carries
 * the previous pot's voltage over into the next one. One call = one control
 * frame: the average of 8 samples, 62.5 us apart, the first 28 us after the switch. */
typedef struct { double pot[8], cap[8], node, stray; unsigned sel; } rig_t;

static uint16_t rig_frame(rig_t *r, unsigned sel)
{
    const double C = 100e-9;
    double q = r->cap[sel] * C + r->node * r->stray;
    r->sel = sel;
    r->cap[sel] = q / (C + r->stray);
    double sum = 0;
    for (int s = 0; s < 8; s++) {
        double dt = s ? 62.5e-6 : 28e-6;
        for (int i = 0; i < 8; i++) {
            double w = r->pot[i] / 3.3, res = 10e3 * w * (1 - w) + 1;
            r->cap[i] += (r->pot[i] - r->cap[i]) * (1 - exp(-dt / (res * C)));
        }
        sum += r->cap[sel];
    }
    r->node = r->cap[sel];
    return (uint16_t)(sum / 8 / 3.3 * 65520.0 + 0.5);
}

static void run(knobs_t *k, rig_t *r, unsigned *sel, int frames)
{
    while (frames--)
        *sel = knobs_feed(k, rig_frame(r, *sel));
}

static void test_scan(void)
{
    knobs_t k;
    knobs_init(&k);
    CHECK(k.value[KNOB_TUNE1] == 32768 && k.value[KNOB_FINE2] == 32768, "centred before the first reading");
    CHECK(k.value[KNOB_FM1] == 0 && k.value[KNOB_PW2] == 0, "FM and PW start at zero");
    CHECK(knobs_fine_pitch(k.value[KNOB_FINE1]) == 0, "FINE centred = no offset");

    rig_t r = {.stray = 100e-12};
    for (int i = 0; i < 8; i++)
        r.pot[i] = r.cap[i] = 0.2 + 0.4 * i;
    unsigned sel = 0;
    run(&k, &r, &sel, 16);
    for (int i = 0; i < 8; i++)
        CHECK(fabs(k.value[i] / 65520.0 * 3.3 - r.pot[i]) < 0.001,
              "channel %d reads its own pot: %.4f V for %.4f V", i, k.value[i] / 65520.0 * 3.3, r.pot[i]);

    /* neighbour of TUNE 1 (read just before it) from end to end */
    r.pot[KNOB_TUNE1] = 1.65;
    r.pot[KNOB_FINE1] = 0;
    run(&k, &r, &sel, 1600);
    int32_t before = k.value[KNOB_TUNE1];
    r.pot[KNOB_FINE1] = 3.3;
    run(&k, &r, &sel, 1600);
    double cents = (k.value[KNOB_TUNE1] - before) * (2.0 * TUNE_RANGE_OCT) / 65536.0 * 1200.0;
    printf("knobs: FINE 1 end to end moves TUNE 1 by %.2f cents (100 pF stray)\n", cents);
    CHECK(fabs(cents) < 0.5, "crosstalk %.2f cents", cents);

    /* how long a turned knob takes */
    r.pot[KNOB_TUNE1] = 2.65;
    int frames = 0;
    while (k.value[KNOB_TUNE1] / 65520.0 * 3.3 < 2.55 && frames < 10000) {
        run(&k, &r, &sel, 1);
        frames++;
    }
    printf("knobs: 90 %% of a sudden move after %d ms\n", frames * 1000 / CONTROL_HZ);
    CHECK(frames * 1000 / CONTROL_HZ <= 100, "too slow");
}

static void test_fine(void)
{
    CHECK(abs(knobs_fine_pitch(65520) - PITCH_SEMITONES(2)) <= 8, "fine up %d", knobs_fine_pitch(65520));
    CHECK(knobs_fine_pitch(0) == -PITCH_SEMITONES(2), "fine down %d", knobs_fine_pitch(0));
}

static uint16_t raw_for(double volts)
{
    double pin = FM_ADC_V_AT_0V + FM_ADC_V_PER_V * volts;
    return (uint16_t)fmin(fmax(pin / 3.3 * 65536.0, 0), 65520);
}

static void test_fm(void)
{
    int32_t zero = fm_nominal_zero();
    CHECK(fm_amount(0) == 0 && fm_amount(600) == 0, "bottom of the knob is exactly off");
    CHECK(fm_amount(65520) == 65536 && fm_amount(64880) == 65536, "top reaches the full amount");
    uint32_t prev = 0;
    for (uint32_t k = 0; k <= 65520; k++) {
        uint32_t a = fm_amount((uint16_t)k);
        CHECK(a >= prev && a <= 65536, "amount rises steadily at %u", k);
        prev = a;
    }
    for (int v = -4; v <= 4; v++) {
        double oct = fm_pitch(raw_for(v), zero, 65520) / 65536.0;
        CHECK(fabs(oct - v) < 0.001, "%d V at full FM: %.4f octaves", v, oct);
        CHECK(fm_pitch(raw_for(v), zero, 0) == 0, "knob down: no FM");
        CHECK(abs(fm_millivolts(raw_for(v), zero) - 1000 * v) <= 1, "%d V shown as %d mV", v,
              fm_millivolts(raw_for(v), zero));
    }
    double half = fm_pitch(raw_for(1), zero, 32768) / 65536.0;
    CHECK(fabs(half - 0.25) < 0.01, "knob at the middle: a quarter, %.3f", half);

    /* a reference 1 % off: why the zero is stored */
    int32_t real = zero + 330;
    printf("fm: 1 %% off at 0 V would detune by %.0f cents at full FM, 0 with a stored zero\n",
           fabs(fm_pitch((uint16_t)real, zero, 65520) / 65536.0 * 1200));
    CHECK(fm_pitch((uint16_t)real, real, 65520) == 0, "stored zero removes it");
    CHECK(fm_zero_plausible(real) && !fm_zero_plausible(raw_for(1)) && !fm_zero_plausible(0) &&
          !fm_zero_plausible(65520), "a plugged-in voltage is not taken as zero");
}

int main(void)
{
    test_scan();
    test_fine();
    test_fm();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("all tests passed\n");
    return 0;
}
