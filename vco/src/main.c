/*
 * main.c - dual Juno-style DCO on an STM32F103 (Blue Pill).
 *
 * Control flow:
 *   TIM3 -> ADC scan (16 kHz) -> DMA -> every 8 scans cv_frame_ready() (2 kHz):
 *     pitch CV + tune -> smoothed pitch -> period -> timer registers (glitch-free)
 *                                               -> ramp charge DAC codes
 *   main loop: sends the DAC codes over I2C and prints a status line.
 */
#include "board.h"
#include "calib.h"
#include "config.h"
#include "cv.h"
#include "dco.h"
#include "debounce.h"
#include "debug.h"
#include "mcp4728.h"
#include "pitch.h"
#include "pw.h"
#include "stm32f1xx_hal.h"

#define NUM_OSC 2

static settings_t settings;   /* calibration; read by the control interrupt */

/* DAC code = CHARGE_K / period: full scale at the top of the range */
static uint32_t charge_k;

/* State shared between the control interrupt and the main loop */
static pitch_smooth_t smooth[NUM_OSC];
static volatile pitch_q16_t pitch_state[NUM_OSC];
static volatile uint16_t charge_code[NUM_OSC];
static pw_smooth_t pw[NUM_OSC];
static volatile uint32_t duty_state[NUM_OSC];
static volatile uint32_t dac_pending;
static volatile uint16_t last_raw[CV_COUNT];
static volatile uint32_t control_cycles, control_count;
static volatile uint16_t cv1_min = 0xFFFF, cv1_max;   /* per print window */

void cv_frame_ready(const uint16_t raw16[CV_COUNT])
{
    uint32_t start = board_cycles();
    dco_t *const dcos[NUM_OSC] = {&dco1, &dco2};

    for (int i = 0; i < NUM_OSC; i++) {
        uint16_t cv_raw = raw16[CV_PITCH1];
        if (HW_HAS_PITCH2_CV && i == 1)
            cv_raw = raw16[CV_PITCH2];

        pitch_q16_t p = PITCH_AT_0V + pitch_from_cv(cv_raw, &settings.cal[i]);
        if (HW_HAS_TUNE_KNOBS)
            p += ((int32_t)raw16[CV_TUNE1 + i] - 32768) * (2 * TUNE_RANGE_OCT);

        p = pitch_smooth(&smooth[i], p, PITCH_CENTS(PITCH_JUMP_CENTS),
                         PITCH_SMOOTH_SHIFT);
        pitch_state[i] = p;

        uint16_t pw_knob = HW_HAS_PW_KNOBS ? raw16[CV_PW_KNOB1 + i] : 0;   /* 0 = 50 % */
        uint16_t pw_cv = HW_HAS_PW_CV ? raw16[CV_PW_CV1 + i] : pw_cv_zero();
        uint32_t duty = pw_update(&pw[i], pw_knob, pw_cv);
        duty_state[i] = duty;

        uint32_t period = pitch_to_period(p);
        dco_regs_t r;
        dco_compute(period, duty, RAMP_RESET_NS, &r);
        dco_apply(dcos[i], &r);

        charge_code[i] = dco_charge_code(dco_regs_period(&r), charge_k, DAC_MAX_CODE);
    }
    dac_pending = 1;
    calib_feed(raw16);

    for (int i = 0; i < CV_COUNT; i++)
        last_raw[i] = raw16[i];
    if (raw16[CV_PITCH1] < cv1_min) cv1_min = raw16[CV_PITCH1];
    if (raw16[CV_PITCH1] > cv1_max) cv1_max = raw16[CV_PITCH1];
    control_cycles = board_cycles() - start;
    control_count++;
}

static void print_osc(int i, const dco_t *d)
{
    __disable_irq();
    dco_regs_t r = d->regs;
    pitch_q16_t p = pitch_state[i];
    uint16_t code = charge_code[i];
    uint32_t duty = duty_state[i];
    __enable_irq();

    uint32_t period = dco_regs_period(&r);
    uint32_t centi_hz = (uint32_t)((PITCH_TIMER_HZ * 100ull + period / 2) / period);

    debug_str(" | osc");
    debug_u32(i + 1);
    debug_str(" oct ");
    debug_fixed((int32_t)(((int64_t)p * 1000) >> 16), 3);
    debug_str(" f ");
    debug_fixed((int32_t)centi_hz, 2);
    debug_str("Hz psc ");
    debug_u32(r.psc);
    debug_str(" arr ");
    debug_u32(r.arr);
    debug_str(" dac ");
    debug_u32(code);
    debug_str(" pw ");
    debug_fixed((int32_t)((duty * 1000u) >> 16), 1);
}

static void print_help(void)
{
    debug_str("keys: c calibrate  i show calibration  d erase calibration  "
              "p pause/resume status  h help\n"
              "      s sync osc2 to osc1 on/off  x external sync (PA15) on/off\n");
}

static void print_version(void)
{
    debug_str("\nvco phase 2, firmware ");
    debug_str(HW_FW == HW_FW_A ? "A" : HW_FW == HW_FW_B ? "B" : "C");
    if (HW_FW == HW_FW_C) {
        debug_str(" (");
        debug_u32(HW_PITCH_RF_K);
        debug_str("k pitch inputs)");
    }
    debug_str("\n");
}

static void set_sync_osc2(int on)
{
    dco_sync_osc2(on);
    debug_str(on ? "osc2 synced to osc1\n" : "osc2 sync off\n");
}

int main(void)
{
    board_init();
    debug_init();
    print_version();

    charge_k = DAC_MAX_CODE * pitch_to_period(PITCH_MAX);

    dco_init();

    if (HW_HAS_MCP4728) {
        i2c_init();
        if (mcp4728_init() != I2C_OK)
            debug_str("MCP4728 not responding\n");
    }

    calib_load(&settings);
    for (int i = 0; i < NUM_OSC; i++)
        pitch_smooth_init(&smooth[i], PITCH_AT_0V);
    cv_init();

    print_help();

    int status_on = 1, sync_osc2 = 0, sync_ext = 0;

    /* The switch sets the sync when it moves (and at boot); the s key can
     * still flip it, so the last one used wins. */
    debounce_t sync_switch;
    debounce_init(&sync_switch, board_sync_switch(), HAL_GetTick());
    if (sync_switch.state) {
        sync_osc2 = 1;
        set_sync_osc2(1);
    }

    uint32_t next_print = HAL_GetTick();
    for (;;) {
        int c = debug_getc();
        if (calib_active()) {
            calib_poll(c, &settings);
            c = -1;
        }
        switch (c) {
        case 'c': calib_start(); break;
        case 'i': calib_print(&settings); break;
        case 'p': status_on = !status_on; break;
        case 'd':
            __disable_irq();
            calib_defaults(&settings);
            __enable_irq();
            debug_str(settings_erase() ? "stored calibration erased, using defaults\n"
                                       : "FLASH ERASE FAILED\n");
            break;
        case 's':
            sync_osc2 = !sync_osc2;
            set_sync_osc2(sync_osc2);
            break;
        case 'x':
            sync_ext = !sync_ext;
            dco_sync_ext(sync_ext);
            debug_str(sync_ext ? "osc1 synced to PA15\n" : "external sync off\n");
            break;
        case 'h': case '?': print_help(); break;
        default: break;
        }

        if (debounce_update(&sync_switch, board_sync_switch(), HAL_GetTick(),
                            SYNC_SWITCH_HOLD_MS) &&
            sync_osc2 != sync_switch.state) {
            sync_osc2 = sync_switch.state;
            set_sync_osc2(sync_osc2);
        }

        if (HW_HAS_MCP4728 && dac_pending) {
            uint16_t codes[4] = {0};
            __disable_irq();
            codes[DAC_CH_CHARGE1] = charge_code[0];
            codes[DAC_CH_CHARGE2] = charge_code[1];
            dac_pending = 0;
            __enable_irq();
            mcp4728_write_all(codes);
        }

        if ((int32_t)(HAL_GetTick() - next_print) >= 0) {
            next_print += DEBUG_PRINT_MS;
            board_led((control_count / CONTROL_HZ) & 1);   /* 0.5 Hz blink = loop alive */
            /* restart the pp window every tick, printed or not */
            __disable_irq();
            uint16_t lo = cv1_min, hi = cv1_max;
            cv1_min = 0xFFFF;
            cv1_max = 0;
            __enable_irq();
            if (!status_on || calib_active())
                continue;

            debug_str("cv1 ");
            debug_u32(last_raw[CV_PITCH1]);
            debug_str(" pp ");
            debug_u32(hi >= lo ? hi - lo : 0);
            print_osc(0, &dco1);
            print_osc(1, &dco2);
            debug_str(sync_osc2 ? " | sync 1>2" : " | sync -");
            debug_str(sync_ext ? " ext" : "");
            debug_str(" | ctrl ");
            debug_u32(control_cycles / 72);
            debug_str("us i2c err ");
            debug_u32(i2c_error_count);
            debug_str("\n");
        }
    }
}
