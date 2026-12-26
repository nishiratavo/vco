/*
 * Host tests for the pure pitch/timer math. Run with:  make test
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dco_math.h"
#include "config.h"
#include "debounce.h"
#include "pitch.h"
#include "pw.h"
#include "settings.h"

#define PITCH_SMOOTH_SHIFT_TEST 4   /* keep in sync with config.h */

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

static double cents(double a, double b) { return 1200.0 * log2(a / b); }

static double ideal_period(pitch_q16_t p)
{
    double hz = PITCH_REF_HZ * pow(2.0, p / 65536.0);
    return PITCH_TIMER_HZ / hz;
}

static void test_exp2(void)
{
    double worst = 0;
    for (uint32_t f = 0; f < 65536; f++) {
        double got = pitch_exp2_neg_q31(f) / 2147483648.0;
        double want = pow(2.0, -(double)f / 65536.0);
        double err = fabs(cents(got, want));
        if (err > worst)
            worst = err;
    }
    printf("exp2 interpolation: worst error %.5f cents\n", worst);
    CHECK(worst < 0.005, "exp2 error %.5f cents", worst);
}

static void test_period(void)
{
    double worst_rel = 0;
    uint32_t prev = UINT32_MAX;
    for (pitch_q16_t p = PITCH_MIN; p <= PITCH_MAX; p += 7) {
        uint32_t got = pitch_to_period(p);
        double want = ideal_period(p);
        /* rounding to a whole count is allowed on top of the math error */
        double excess = fabs(got - want) - 0.5;
        double rel = excess > 0 ? excess / want : 0;
        if (rel > worst_rel)
            worst_rel = rel;
        CHECK(got <= prev, "period not monotonic at pitch %d", p);
        prev = got;
    }
    printf("pitch_to_period: worst error beyond rounding %.6f cents\n",
           worst_rel * 1731.2);
    CHECK(worst_rel * 1731.2 < 0.005, "period error too large");

    CHECK(pitch_to_period(-100000) == pitch_to_period(PITCH_MIN), "low clamp");
    CHECK(pitch_to_period(PITCH_MAX + 100000) == pitch_to_period(PITCH_MAX), "high clamp");

    /* A4 = 440 Hz is 4 octaves + 9 semitones above C0 */
    pitch_q16_t a4 = 4 * PITCH_OCTAVE + PITCH_SEMITONES(9);
    double hz = (double)PITCH_TIMER_HZ / pitch_to_period(a4);
    printf("A4 -> %.4f Hz\n", hz);
    CHECK(fabs(cents(hz, 440.0)) < 0.01, "A4 is %.4f Hz", hz);
}

static void test_dco_regs(void)
{
    double worst = 0, worst_hz = 0;
    for (pitch_q16_t p = PITCH_MIN; p <= PITCH_MAX; p += 13) {
        uint32_t period = pitch_to_period(p);
        dco_regs_t r;
        dco_compute(period, DCO_DUTY_50, 1500, &r);
        uint32_t actual = dco_regs_period(&r);
        double err = fabs(cents((double)actual, ideal_period(p)));
        if (err > worst) {
            worst = err;
            worst_hz = PITCH_TIMER_HZ / ideal_period(p);
        }
        CHECK(r.ccr_reset >= 1 && r.ccr_reset <= (r.arr + 1u) / 4 + 1,
              "reset width %u for arr %u", r.ccr_reset, r.arr);
        CHECK(r.ccr_pulse >= 1 && r.ccr_pulse <= r.arr, "pulse %u arr %u",
              r.ccr_pulse, r.arr);
        /* reset pulse is about 1.5 us when the period allows it */
        double reset_us = (r.psc + 1.0) * r.ccr_reset / 72.0;
        if (period > 72 * 20)
            CHECK(reset_us >= 1.5 && reset_us < 1.5 + (r.psc + 1.0) / 72.0,
                  "reset %.3f us at period %u", reset_us, period);
    }
    printf("timer registers: worst total pitch error %.4f cents (at %.1f Hz)\n",
           worst, worst_hz);
    CHECK(worst < 0.3, "timer pitch error %.4f cents", worst);

    /* duty cycle */
    dco_regs_t r;
    dco_compute(72000, DCO_DUTY_50, 1500, &r);
    CHECK(r.psc == 1 && r.arr == 35999 && r.ccr_pulse == 18000,
          "1 kHz: psc %u arr %u pulse %u", r.psc, r.arr, r.ccr_pulse);
    dco_compute(72000, 0, 1500, &r);
    CHECK(r.ccr_pulse == 1, "duty 0 clamps to 1 tick");
    dco_compute(72000, 65535, 1500, &r);
    CHECK(r.ccr_pulse == r.arr, "duty max keeps one tick low");
}

static void test_cv(void)
{
    /* inverting front-end: 1 V -> 50000, 3 V -> 34000 (raw16) */
    pitch_cal_t cal;
    CHECK(pitch_cal_from_two_points(50000, 34000, 8000, 30000, &cal), "cal accepted");
    pitch_q16_t p1 = pitch_from_cv(50000, &cal);
    pitch_q16_t p3 = pitch_from_cv(34000, &cal);
    pitch_q16_t p0 = pitch_from_cv(58000, &cal);
    printf("cal: offset %d gain %d -> 0V %.4f, 1V %.4f, 3V %.4f oct\n", cal.offset,
           cal.gain, p0 / 65536.0, p1 / 65536.0, p3 / 65536.0);
    CHECK(abs(p1 - PITCH_OCTAVE) <= 2, "1 V -> %d", p1);
    CHECK(abs(p3 - 3 * PITCH_OCTAVE) <= 2, "3 V -> %d", p3);
    CHECK(abs(p0) <= 2, "0 V -> %d", p0);

    pitch_cal_t untouched = cal;
    CHECK(!pitch_cal_from_two_points(50000, 49000, 8000, 30000, &cal), "bad cal rejected");
    CHECK(cal.offset == untouched.offset && cal.gain == untouched.gain, "cal kept");

    /* smoothing: small moves are filtered, big moves jump, spikes rejected */
    pitch_smooth_t sm;
    pitch_smooth_init(&sm, 0);
    pitch_q16_t s = 0;
    for (int i = 0; i < 3; i++)
        s = pitch_smooth(&sm, PITCH_CENTS(10), PITCH_CENTS(50), 4);
    CHECK(s > 0 && s < PITCH_CENTS(10), "small move is smoothed (%d)", s);
    for (int i = 0; i < 400; i++)
        s = pitch_smooth(&sm, PITCH_CENTS(10), PITCH_CENTS(50), 4);
    CHECK(s == PITCH_CENTS(10), "settles exactly, no dead band (%d)", s);

    s = pitch_smooth(&sm, PITCH_OCTAVE, PITCH_CENTS(50), 4);
    CHECK(s < PITCH_CENTS(20), "single spike rejected (%d)", s);
    s = pitch_smooth(&sm, PITCH_CENTS(10), PITCH_CENTS(50), 4);
    CHECK(s < PITCH_CENTS(20), "still rejected after spike (%d)", s);

    pitch_smooth(&sm, PITCH_OCTAVE, PITCH_CENTS(50), 4);
    s = pitch_smooth(&sm, PITCH_OCTAVE, PITCH_CENTS(50), 4);
    CHECK(s == PITCH_OCTAVE, "real note change jumps after 2 frames (%d)", s);

    /* noise reduction: uniform +-5 cents (what the breadboard showed) */
    for (unsigned sh = 2; sh <= 5; sh++) {
        pitch_smooth_init(&sm, PITCH_OCTAVE);
        srand(1);
        double in_sq = 0, out_sq = 0;
        int n = 0;
        for (int i = 0; i < 20000; i++) {
            pitch_q16_t noise = (rand() % 11 - 5) * PITCH_CENTS(1);
            s = pitch_smooth(&sm, PITCH_OCTAVE + noise, PITCH_CENTS(50), sh);
            if (i > 200) {
                double o = s - PITCH_OCTAVE;
                in_sq += (double)noise * noise;
                out_sq += o * o;
                n++;
            }
        }
        double in_rms = sqrt(in_sq / n) * 1200 / 65536, out_rms = sqrt(out_sq / n) * 1200 / 65536;
        printf("smoothing shift %u: noise %.2f -> %.2f cents rms%s\n", sh, in_rms, out_rms,
               sh == PITCH_SMOOTH_SHIFT_TEST ? "  (config)" : "");
        if (sh == PITCH_SMOOTH_SHIFT_TEST)
            CHECK(out_rms < 0.25 * in_rms, "noise reduced 4x");
    }
}

static void test_settings(void)
{
    settings_t st;
    memset(&st, 0, sizeof st);
    st.cal[0].offset = 58000;
    st.cal[0].gain = -536871;
    st.cal[1] = st.cal[0];
    settings_seal(&st);
    CHECK(settings_valid(&st), "sealed settings are valid");

    settings_t bad = st;
    bad.cal[1].gain ^= 1;
    CHECK(!settings_valid(&bad), "one changed bit is detected");

    memset(&bad, 0xFF, sizeof bad);   /* erased flash */
    CHECK(!settings_valid(&bad), "erased flash is not valid");
}

static void test_charge(void)
{
    /* charge code proportional to frequency: one octave up doubles it */
    uint32_t pmax = pitch_to_period(PITCH_MAX);
    uint32_t k = 4095u * pmax;
    uint16_t top = dco_charge_code(pmax, k, 4095);
    uint16_t oct_down = dco_charge_code(pitch_to_period(PITCH_MAX - PITCH_OCTAVE), k, 4095);
    CHECK(top == 4095, "top %u", top);
    CHECK(abs(oct_down - 2048) <= 1, "octave down %u", oct_down);
    CHECK(dco_charge_code(pmax / 2, k, 4095) == 4095, "clamped");
}

static void test_pw(void)
{
    uint16_t zero = pw_cv_zero();
    CHECK(pw_duty(0, zero) == PW_KNOB_MIN, "knob down %u", pw_duty(0, zero));
    CHECK(abs((int)pw_duty(65520, zero) - (int)PW_KNOB_MAX) < 20, "knob up %u",
          pw_duty(65520, zero));

    /* volts at the jack -> ADC reading -> duty, 10 % per volt */
    for (int v = -4; v <= 4; v++) {
        double adc = PW_CV_ADC_V_AT_0V + PW_CV_ADC_V_PER_V * v;
        uint32_t d = pw_duty(0, (uint16_t)(adc / CV_ADC_VREF * 65536.0));
        double want = 0.5 + PW_CV_DUTY_PER_V * v;
        CHECK(fabs(d / 65536.0 - want) < 0.001, "%d V -> %.4f", v, d / 65536.0);
    }

    /* every combination stays inside the limits, and leaves usable registers
     * at the ends of the pitch range */
    for (int k = 0; k <= 65520; k += 840)
        for (int c = 0; c <= 65520; c += 840) {
            uint32_t d = pw_duty((uint16_t)k, (uint16_t)c);
            CHECK(d >= PW_LIMIT_MIN && d <= PW_LIMIT_MAX, "duty %u", d);
            for (int hi = 0; hi < 2; hi++) {
                dco_regs_t r;
                dco_compute(pitch_to_period(hi ? PITCH_MAX : PITCH_MIN), d, 1500, &r);
                double got = r.ccr_pulse / (r.arr + 1.0);
                CHECK(fabs(got - d / 65536.0) < 0.001, "duty %u -> %.4f", d, got);
            }
        }

    /* smoothing: starts on the first reading, settles, filters noise */
    pw_smooth_t s = {0};
    CHECK(pw_update(&s, 30000, zero) == pw_duty(30000, zero), "no fade-in at boot");
    uint32_t d = 0;
    for (int i = 0; i < 400; i++)
        d = pw_update(&s, 60000, 40000);
    CHECK(abs((int)d - (int)pw_duty(60000, 40000)) <= 2, "settles up %u", d);
    for (int i = 0; i < 400; i++)
        d = pw_update(&s, 1000, 20000);
    CHECK(abs((int)d - (int)pw_duty(1000, 20000)) <= 2, "settles down %u", d);
    printf("pulse width: 10 %%/V, limits %.1f..%.1f %%\n", PW_LIMIT_MIN / 655.36,
           PW_LIMIT_MAX / 655.36);
}

static void test_debounce(void)
{
    debounce_t d;
    debounce_init(&d, 1, 0);
    CHECK(d.state == 1, "position at boot is taken as is");

    debounce_init(&d, 0, 0xFFFFFFF0u);            /* tick counter wraps below */
    int changes = 0;
    for (uint32_t i = 0; i < 10; i++)             /* 10 ms of bounce */
        changes += debounce_update(&d, i & 1, 0xFFFFFFF0u + i, 20);
    CHECK(changes == 0 && d.state == 0, "bounce ignored");
    uint32_t at = 0;
    for (uint32_t i = 10; i < 100; i++)
        if (debounce_update(&d, 1, 0xFFFFFFF0u + i, 20)) {
            changes++;
            at = i;
        }
    CHECK(changes == 1 && d.state == 1, "one change (%d)", changes);
    CHECK(at == 29, "accepted 20 ms after the last bounce (%u)", at);   /* last edge at 9 */
}

static void test_front_end(void)
{
    CHECK(CV_ADC_V_AT_0V >= 0.0 && CV_ADC_V_AT_0V < 3.3, "0 V in range");
#if HW_FW == HW_FW_C
    double at0 = CV_ADC_V_AT_0V, per = CV_ADC_V_PER_V;
    double want = HW_PITCH_RF_K == 39 ? 2.867 : HW_PITCH_RF_K == 33 ? 2.743 : at0;
    CHECK(fabs(at0 - want) < 0.001, "pitch input at 0 V: %.3f", at0);
    CHECK(fabs(per + HW_PITCH_RF_K / 100.0) < 1e-9, "pitch input slope %.3f", per);
    CHECK(PW_CV_ADC_V_PER_V < 0, "PW input inverts");
#endif
}

int main(void)
{
    test_exp2();
    test_period();
    test_dco_regs();
    test_cv();
    test_charge();
    test_pw();
    test_settings();
    test_debounce();
    test_front_end();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("all tests passed\n");
    return 0;
}
