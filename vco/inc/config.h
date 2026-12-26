/*
 * config.h - pin map, rates and hardware options. See PLAN.md for the
 * reasoning behind the pin choices.
 *
 *  OSC1 (TIM1)  PA8  CH1 ramp reset    PB15 CH3N pulse   PA11 CH4 sub
 *  OSC2 (TIM4)  PB6  CH1 ramp reset    PB7  CH2 pulse    PB8  CH3 sub
 *  ADC1         PA0..PA7, PB0, PB1 (see cv.h for the channel list)
 *  Knobs        PB3, PB4, PB5 -> 74HC4051 S0..S2 (firmware D, E)
 *  TIM3         ADC trigger (internal, no pin)
 *  TIM2         PA15 CH1 external sync input (falling edge, pull-up)
 *  I2C2         PB10 SCL, PB11 SDA -> MCP4728;  PB12 -> MCP4728 LDAC
 *  USART1       PA9 TX status/menu, PA10 RX commands, 115200 8N1
 *  Sync switch  PB13 to GND = OSC2 synced to OSC1 (internal pull-up)
 *  LED          PC13 (active low)
 *  SWD          PA13, PA14
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---- What is actually connected ----------------------------------------- */
/* Chosen with `make FW=A|B|C`; the letters are the ones in
 * hardware/breadboard_tests.pdf.
 *   A  pots straight on the ADC pins, no DAC
 *   B  A + MCP4728
 *   C  B + MCP6004 input stages
 *   D  B with all knobs through a 74HC4051, and the FM inputs
 *   E  C with the same: the finished module */
#define HW_FW_A 1
#define HW_FW_B 2
#define HW_FW_C 3
#define HW_FW_D 4
#define HW_FW_E 5
#ifndef HW_FW
#define HW_FW HW_FW_A
#endif
/* Feedback resistor of the pitch input stage in kOhm (R402, R404), used by
 * C and E. `make FW=C RF=33` for a breadboard with 33k instead of 39k. */
#ifndef HW_PITCH_RF_K
#define HW_PITCH_RF_K 39
#endif

#define HW_INPUT_STAGES     (HW_FW == HW_FW_C || HW_FW == HW_FW_E)
#define HW_HAS_MUX          (HW_FW >= HW_FW_D)   /* knobs on PA2; FM 1, FM 2 on PA3, PA4 */

/* Unconnected ADC pins float and would make the pitch wander, so their
 * readings are ignored when these are 0. */
#define HW_HAS_PITCH2_CV    HW_INPUT_STAGES   /* PA1: OSC2 pitch CV (else OSC2 follows CV1) */
#define HW_HAS_TUNE_KNOBS   1   /* PA2, PA3 (or the 74HC4051) */
#define HW_HAS_PW_KNOBS     1   /* PA4, PA5 (or the 74HC4051) */
#define HW_HAS_PW_CV        1   /* PA6, PA7 */
#define HW_HAS_MCP4728      (HW_FW >= HW_FW_B)   /* I2C2 + LDAC */

/* ---- Pitch -------------------------------------------------------------- */
/* Note played with 0 V at the pitch input and the tune knob centred: C2.
 * (Castor & Pollux defaults to 1 V above its lowest note, i.e. the same
 * idea; change to taste.) */
#define PITCH_AT_0V        (2 * PITCH_OCTAVE)
/* Tune knob range: +-2 octaves */
#define TUNE_RANGE_OCT     2
/* Fine knob range (D, E): +-2 semitones, about 1.5 cents per degree */
#define FINE_RANGE_SEMITONES 2
/* Knobs behind the 74HC4051: one-pole with 1/4 at 125 Hz, ~5 Hz */
#define KNOB_SMOOTH_SHIFT  2

/* Default 1 V/oct front-end, used until a calibration is stored.
 * ADC volts = CV_ADC_V_AT_0V + CV_ADC_V_PER_V * input volts.
 * A, B, D: 0..8 V -> 0..3.3 V, a pot stands in for the input.
 * C, E: MCP6004 inverting stage, 100k in and RF feedback around a reference of
 * 3.3 V * 20k / (12k + 20k); 39k gives 2.867 V at 0 V and -0.39 V/V. */
#if HW_INPUT_STAGES
#define CV_ADC_V_AT_0V     (3.3 * 20.0 / 32.0 * (1.0 + HW_PITCH_RF_K / 100.0))
#define CV_ADC_V_PER_V     (-(HW_PITCH_RF_K / 100.0))
#else
#define CV_ADC_V_AT_0V     0.0
#define CV_ADC_V_PER_V     (3.3 / 8.0)
#endif
#define CV_ADC_VREF        3.3

/* Calibration: a measured 1 V -> 3 V span more than 25 % away from the
 * default front-end is rejected (wrong voltage, unplugged, swapped order). */
#define CAL_SPAN_TOLERANCE 0.25
#define CAL_AVERAGE_FRAMES 256      /* 128 ms per reading at 2 kHz */
/* Last 1 KB page of the first 64 KB: valid on both C8 and CB chips */
#define SETTINGS_FLASH_ADDR 0x0800FC00u

/* Smoothing: jump on changes above 50 cents, else one-pole with 1/4 */
#define PITCH_JUMP_CENTS   50
#define PITCH_SMOOTH_SHIFT 4   /* ~20 Hz at 2 kHz control rate */

/* ---- Oscillator core ---------------------------------------------------- */
#define RAMP_RESET_NS      1500     /* discharge pulse width */

/* Ramp height the calibration (key a) aims for. The parts give 5.2 V at
 * nominal; 5.0 V leaves the DAC room for tolerances. The feedback clips at
 * 3.3 V / RAMP_FB_RATIO = 5.5 V. */
#define RAMP_TARGET_V      5.0
#define RAMP_FB_RATIO      (33.0 / (22.0 + 33.0))   /* R413/R414, R415/R416 */
/* Below this DAC code, alternate between two codes for finer steps */
#define RAMP_DITHER_BELOW  128u

/* ---- Pulse width (Q16 duty: 65536 = 100 %) ------------------------------ */
#define PW_KNOB_MIN        32768u   /* 50 %: knob fully down */
#define PW_KNOB_MAX        62259u   /* 95 %: knob fully up */
#define PW_LIMIT_MIN       3277u    /* 5 %: knob + CV never goes outside */
#define PW_LIMIT_MAX       62259u   /* 95 % */
/* PW CV front-end: ADC volts = AT_0V + PER_V * input volts.
 * A, B, D: a pot on PA6/PA7; centre (1.65 V) = no change, ends = -+5 V.
 * C, E: MCP6004 inverting stage, the same numbers with the sign reversed. */
#define PW_CV_ADC_V_AT_0V  1.65
#if HW_INPUT_STAGES
#define PW_CV_ADC_V_PER_V  (-0.33)
#else
#define PW_CV_ADC_V_PER_V  0.33
#endif
#define PW_CV_DUTY_PER_V   0.10     /* 10 % per volt: +-5 V covers it all */
/* One-pole filters at 2 kHz: 4 = ~20 Hz (knob), 2 = ~90 Hz (CV) */
#define PW_KNOB_SMOOTH_SHIFT 4
#define PW_CV_SMOOTH_SHIFT   2

/* ---- FM (D, E) ---------------------------------------------------------- */
/* Always through its MCP6004 stage: -5..+5 V -> 3.3..0 V */
#define FM_ADC_V_AT_0V     1.65
#define FM_ADC_V_PER_V     (-0.33)
#define FM_MAX_OCT_PER_V   1.0      /* knob fully up */
/* The z key stores the reading with nothing plugged in. At full FM, 1 % off
 * in the reference would detune by about 60 cents. Farther than this from
 * nominal (at the ADC pin) means that something is plugged in. */
#define FM_ZERO_TOLERANCE_V 0.1

/* ---- Control loop ------------------------------------------------------- */
#define CV_TRIGGER_HZ      16000u   /* ADC scans per second */
#define CV_OVERSAMPLE      8        /* scans averaged per control update */
#define CONTROL_HZ         (CV_TRIGGER_HZ / CV_OVERSAMPLE)   /* 2 kHz */

/* ---- MCP4728 ------------------------------------------------------------ */
#define MCP4728_ADDR       0x60     /* factory default address */
/* Gain x2 (0..4.096 V) needs VDD = 5 V; with VDD = 3.3 V keep x1 (0..2.048 V).
 * If the DAC runs at 5 V, pull SDA/SCL up to 5 V (PB10/PB11 are 5 V tolerant):
 * the MCP4728 needs 0.7 * VDD = 3.5 V for a logic high. */
#define MCP4728_GAIN_X2    0
#define DAC_CH_CHARGE1     0        /* channel A */
#define DAC_CH_CHARGE2     1        /* channel B */
#define DAC_MAX_CODE       4095u

/* ---- Sync switch -------------------------------------------------------- */
#define SYNC_SWITCH_HOLD_MS 20u     /* contact bounce filter */

/* ---- Debug -------------------------------------------------------------- */
#define DEBUG_BAUD         115200u
#define DEBUG_PRINT_MS     200u

#endif
