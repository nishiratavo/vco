/*
 * ampcal.c - see ampcal.h.
 */
#include "ampcal.h"
#include "config.h"
#include "debug.h"
#include "stm32f1xx_hal.h"

static ramp_cal_t cal[SETTINGS_NUM_OSC];
static volatile uint8_t active;
static int8_t printed[SETTINGS_NUM_OSC];      /* points already reported */

/* 1/16 ADC counts -> mV of ramp, before the feedback divider */
static int32_t ramp_mv(uint32_t height)
{
    return (int32_t)(height * (uint32_t)(CV_ADC_VREF / RAMP_FB_RATIO * 1000.0) / 65536u);
}

void ampcal_start(void)
{
    debug_str("\n-- ramp height calibration, about 20 s (x = cancel) --\n");
    for (int i = 0; i < SETTINGS_NUM_OSC; i++) {
        ramp_cal_start(&cal[i]);
        printed[i] = RAMP_POINTS;
    }
    active = 1;
}

void ampcal_cancel(void)
{
    active = 0;
    debug_str("ramp calibration cancelled, nothing changed\n");
}

int ampcal_active(void)
{
    return active;
}

int ampcal_override(int i, pitch_q16_t *pitch, uint16_t *code)
{
    if (!active)
        return 0;
    *pitch = ramp_cal_pitch(&cal[i]);
    *code = (uint16_t)cal[i].code;
    return 1;
}

void ampcal_feed(const uint16_t saw_max[SETTINGS_NUM_OSC])
{
    if (active)
        for (int i = 0; i < SETTINGS_NUM_OSC; i++)
            ramp_cal_feed(&cal[i], saw_max[i]);
}

static void print_point(int i, int n)
{
    debug_str("  osc");
    debug_u32(i + 1);
    debug_str(" oct ");
    debug_u32(RAMP_FIRST_OCT + n);
    debug_str(": ");
    debug_fixed(ramp_mv(cal[i].height[n]), 3);
    debug_str(" V, dac ");
    debug_fixed(cal[i].table.code[n] * 100 / 16, 2);
    if (cal[i].limited & (1u << n))
        debug_str("  too tall even with the DAC at 0");
    debug_str("\n");
}

static void print_error(int i)
{
    static const char *const text[] = {
        [RAMP_OK] = "",
        [RAMP_NO_SIGNAL] = "no ramp on the feedback pin",
        [RAMP_STUCK_HIGH] = "ramp too tall, and the DAC does not change it",
        [RAMP_TOO_SMALL] = "ramp too small even with the DAC at full scale",
        [RAMP_NOT_FOLLOWING] = "the reading does not follow the DAC, is the feedback connected?",
        [RAMP_UNSTABLE] = "the height did not settle",
    };
    debug_str("  osc");
    debug_u32(i + 1);
    debug_str(" FAILED at oct ");
    debug_u32(RAMP_FIRST_OCT + cal[i].point);
    debug_str(": ");
    debug_str(text[cal[i].error]);
    debug_str(" (last ");
    debug_fixed(ramp_mv(cal[i].height[cal[i].point]), 3);
    debug_str(" V). Keeping the old values.\n");
}

int ampcal_poll(settings_t *s)
{
    int running = 0, good = 0;
    if (!active)
        return 0;

    for (int i = 0; i < SETTINGS_NUM_OSC; i++) {
        /* one consistent look at what the interrupt has finished */
        __disable_irq();
        ramp_cal_state_t st = cal[i].state;
        int next = st == RAMP_CAL_DONE ? -1 : cal[i].point;
        __enable_irq();
        while (printed[i] - 1 > next)
            print_point(i, --printed[i]);
        running += st == RAMP_CAL_RUN;
        good += st == RAMP_CAL_DONE;
    }
    if (running)
        return 0;

    for (int i = 0; i < SETTINGS_NUM_OSC; i++)
        if (cal[i].state == RAMP_CAL_FAILED)
            print_error(i);
    if (good) {
        settings_t next = *s;
        for (int i = 0; i < SETTINGS_NUM_OSC; i++)
            if (cal[i].state == RAMP_CAL_DONE)
                next.ramp[i] = cal[i].table;
        settings_seal(&next);
        __disable_irq();
        *s = next;
        __enable_irq();
        debug_str(settings_save(s) ? "saved to flash\n"
                                   : "FLASH WRITE FAILED (active until reset)\n");
    }
    active = 0;
    return 1;
}

void ampcal_print(const settings_t *s)
{
    for (int i = 0; i < SETTINGS_NUM_OSC; i++) {
        debug_str("osc");
        debug_u32(i + 1);
        debug_str(" ramp: ");
        if (!s->ramp[i].valid) {
            debug_str("not calibrated (press a)\n");
            continue;
        }
        debug_str("dac at oct 2..10:");
        for (int n = 0; n < RAMP_POINTS; n++) {
            debug_str(" ");
            debug_fixed(s->ramp[i].code[n] * 10 / 16, 1);
        }
        debug_str("\n");
    }
}
