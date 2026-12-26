/*
 * main.c - dual Juno-style DCO on an STM32F103 (Blue Pill).
 *
 * Control flow:
 *   TIM3 -> ADC scan (16 kHz) -> DMA -> every 8 scans cv_frame_ready() (2 kHz):
 *     pitch CV + tune -> smoothed pitch (+ FM) -> period -> timer registers (glitch-free)
 *                                               -> ramp charge DAC codes
 *                                                  (corrected, see ramp.h)
 *   main loop: sends the DAC codes over I2C and prints a status line.
 */
#include "ampcal.h"
#include "board.h"
#include "calib.h"
#include "config.h"
#include "cv.h"
#include "dco.h"
#include "debounce.h"
#include "debug.h"
#include "fm.h"
#include "knobs.h"
#include "mcp4728.h"
#include "pitch.h"
#include "pw.h"
#include "ramp.h"
#include "stm32f1xx_hal.h"

#define NUM_OSC 2

static settings_t settings;   /* calibration; read by the control interrupt */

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
static volatile uint16_t saw_peak[NUM_OSC];           /* same, 12-bit */
static uint16_t dither[NUM_OSC];
static knobs_t knobs;                                 /* HW_HAS_MUX only */

static int32_t fm_zero(int i)
{
    return settings.fm_zero[i] ? settings.fm_zero[i] : fm_nominal_zero();
}

void cv_frame_ready(const uint16_t raw16[CV_COUNT], const uint16_t saw_max[2])
{
    uint32_t start = board_cycles();
    dco_t *const dcos[NUM_OSC] = {&dco1, &dco2};
    static const uint8_t tune[NUM_OSC] = {KNOB_TUNE1, KNOB_TUNE2}, fine[NUM_OSC] = {KNOB_FINE1, KNOB_FINE2};
    static const uint8_t pw_ch[NUM_OSC] = {KNOB_PW1, KNOB_PW2}, fm[NUM_OSC] = {KNOB_FM1, KNOB_FM2};

    /* first: the next scan starts in about 28 us and must see the new channel */
    if (HW_HAS_MUX)
        board_mux_select(knobs_feed(&knobs, raw16[CV_KNOBS]));

    for (int i = 0; i < NUM_OSC; i++) {
        uint16_t cv_raw = raw16[CV_PITCH1];
        if (HW_HAS_PITCH2_CV && i == 1)
            cv_raw = raw16[CV_PITCH2];

        pitch_q16_t p = PITCH_AT_0V + pitch_from_cv(cv_raw, &settings.cal[i]);
        if (HW_HAS_TUNE_KNOBS)
            p += ((int32_t)(HW_HAS_MUX ? knobs.value[tune[i]] : raw16[CV_TUNE1 + i]) - 32768) *
                 (2 * TUNE_RANGE_OCT);
        if (HW_HAS_MUX)
            p += knobs_fine_pitch(knobs.value[fine[i]]);

        p = pitch_smooth(&smooth[i], p, PITCH_CENTS(PITCH_JUMP_CENTS),
                         PITCH_SMOOTH_SHIFT);
        if (HW_HAS_MUX) {
            p += fm_pitch(raw16[CV_FM1 + i], fm_zero(i), knobs.value[fm[i]]);
            if (p < PITCH_MIN) p = PITCH_MIN;
            if (p > PITCH_MAX) p = PITCH_MAX;
        }
        uint16_t code;
        if (!ampcal_override(i, &p, &code))
            code = ramp_code(&settings.ramp[i], p);
        pitch_state[i] = p;

        uint16_t pw_knob = !HW_HAS_PW_KNOBS ? 0 :               /* 0 = 50 % */
                           HW_HAS_MUX ? knobs.value[pw_ch[i]] : raw16[CV_PW_KNOB1 + i];
        uint16_t pw_cv = HW_HAS_PW_CV ? raw16[CV_PW_CV1 + i] : pw_cv_zero();
        uint32_t duty = pw_update(&pw[i], pw_knob, pw_cv);
        duty_state[i] = duty;

        uint32_t period = pitch_to_period(p);
        dco_regs_t r;
        dco_compute(period, duty, RAMP_RESET_NS, &r);
        dco_apply(dcos[i], &r);

        charge_code[i] = ramp_dither(&dither[i], code);
        if (saw_max[i] > saw_peak[i])
            saw_peak[i] = saw_max[i];
    }
    dac_pending = 1;
    calib_feed(raw16);
    ampcal_feed(saw_max);

    for (int i = 0; i < CV_COUNT; i++)
        last_raw[i] = raw16[i];
    if (raw16[CV_PITCH1] < cv1_min) cv1_min = raw16[CV_PITCH1];
    if (raw16[CV_PITCH1] > cv1_max) cv1_max = raw16[CV_PITCH1];
    control_cycles = board_cycles() - start;
    control_count++;
}

static void send_dac(void)
{
    if (!HW_HAS_MCP4728 || !dac_pending)
        return;
    uint16_t codes[4] = {0};
    __disable_irq();
    codes[DAC_CH_CHARGE1] = charge_code[0];
    codes[DAC_CH_CHARGE2] = charge_code[1];
    dac_pending = 0;
    __enable_irq();
    mcp4728_write_all(codes);
}

/* Keep the DAC up to date while a status line is being printed */
static int dac_ready;
void debug_waiting(void)
{
    if (dac_ready)
        send_dac();
}

static void print_osc(int i, const dco_t *d, int show_ramp)
{
    __disable_irq();
    dco_regs_t r = d->regs;
    pitch_q16_t p = pitch_state[i];
    uint16_t code = charge_code[i];
    uint32_t duty = duty_state[i];
    uint32_t peak = saw_peak[i];
    saw_peak[i] = 0;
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
    if (show_ramp) {
        debug_str(" ramp ");
        debug_fixed((int32_t)(peak * (uint32_t)(CV_ADC_VREF / RAMP_FB_RATIO * 100.0) / 4096u), 2);
        debug_str("V");
    }
}

/* k key: knobs in % and the voltages at the FM jacks */
static void print_knobs(void)
{
    static const struct { const char *name; uint8_t channel; } list[KNOB_COUNT] = {
        {"tune1 ", KNOB_TUNE1}, {" fine1 ", KNOB_FINE1}, {" fine2 ", KNOB_FINE2}, {" tune2 ", KNOB_TUNE2},
        {" pw1 ", KNOB_PW1}, {" fm1 ", KNOB_FM1}, {" fm2 ", KNOB_FM2}, {" pw2 ", KNOB_PW2},
    };
    for (int i = 0; i < KNOB_COUNT; i++) {
        debug_str(list[i].name);
        debug_fixed((int32_t)((knobs.value[list[i].channel] * 1000u + 32760u) / 65520u), 1);
    }
    debug_str(" % | fm in ");
    for (int i = 0; i < NUM_OSC; i++) {
        debug_fixed(fm_millivolts(last_raw[CV_FM1 + i], fm_zero(i)), 3);
        debug_str(i ? " V\n" : " V, ");
    }
}

static void print_help(void)
{
    debug_str("keys: c calibrate  i show calibration  d erase calibration  "
              "p pause/resume status  h help\n"
              "      a calibrate the ramp heights  r show the ramp heights on/off\n"
              "      s sync osc2 to osc1 on/off  x external sync (PA15) on/off\n");
    if (HW_HAS_MUX)
        debug_str("      k show the knobs and FM inputs on/off  z store the FM zero\n");
}

static void print_version(void)
{
    debug_str("\nvco phase 5, firmware ");
    static const char letters[][2] = {"A", "B", "C", "D", "E"};
    debug_str(letters[HW_FW - HW_FW_A]);
    if (HW_INPUT_STAGES) {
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

    ramp_init();

    dco_init();

    if (HW_HAS_MCP4728) {
        i2c_init();
        if (mcp4728_init() != I2C_OK)
            debug_str("MCP4728 not responding\n");
        dac_ready = 1;
    }

    calib_load(&settings);
    knobs_init(&knobs);
    if (HW_HAS_MUX)
        board_mux_init();
    for (int i = 0; i < NUM_OSC; i++)
        pitch_smooth_init(&smooth[i], PITCH_AT_0V);
    cv_init();

    print_help();

    int status_on = 1, show_ramp = 0, show_knobs = 0, sync_osc2 = 0, sync_ext = 0;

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
        if (ampcal_active()) {
            int ended = 0;
            if (c == 'x' || c == 27) {
                ampcal_cancel();
                ended = 1;
            } else {
                ended = ampcal_poll(&settings);
            }
            if (ended) {                      /* sync was off meanwhile */
                dco_sync_osc2(sync_osc2);
                dco_sync_ext(sync_ext);
            }
            c = -1;
        }
        switch (c) {
        case 'c': calib_start(); break;
        case 'i':
            calib_print(&settings);
            ampcal_print(&settings);
            break;
        case 'a':
            if (!HW_HAS_MCP4728) {
                debug_str("needs the DAC: firmware B or later\n");
                break;
            }
            dco_sync_osc2(0);                 /* sync would cut ramps short */
            dco_sync_ext(0);
            ampcal_start();
            break;
        case 'k': case 'z':
            if (!HW_HAS_MUX)
                debug_str("needs the 74HC4051 and FM inputs: firmware D or E\n");
            else if (c == 'k')
                show_knobs = !show_knobs;
            else
                calib_start_fm_zero();
            break;
        case 'r': show_ramp = !show_ramp; break;
        case 'p': status_on = !status_on; break;
        case 'd':
            __disable_irq();
            calib_defaults(&settings);
            settings.ramp[0].valid = settings.ramp[1].valid = 0;
            settings.fm_zero[0] = settings.fm_zero[1] = 0;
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

        if (!ampcal_active() &&
            debounce_update(&sync_switch, board_sync_switch(), HAL_GetTick(),
                            SYNC_SWITCH_HOLD_MS) &&
            sync_osc2 != sync_switch.state) {
            sync_osc2 = sync_switch.state;
            set_sync_osc2(sync_osc2);
        }

        send_dac();

        if ((int32_t)(HAL_GetTick() - next_print) >= 0) {
            next_print += DEBUG_PRINT_MS;
            board_led((control_count / CONTROL_HZ) & 1);   /* 0.5 Hz blink = loop alive */
            /* restart the pp window every tick, printed or not */
            __disable_irq();
            uint16_t lo = cv1_min, hi = cv1_max;
            cv1_min = 0xFFFF;
            cv1_max = 0;
            __enable_irq();
            if (!status_on || calib_active() || ampcal_active())
                continue;
            if (show_knobs) {
                print_knobs();
                continue;
            }

            debug_str("cv1 ");
            debug_u32(last_raw[CV_PITCH1]);
            debug_str(" pp ");
            debug_u32(hi >= lo ? hi - lo : 0);
            print_osc(0, &dco1, show_ramp);
            print_osc(1, &dco2, show_ramp);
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
