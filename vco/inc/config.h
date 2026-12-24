/*
 * config.h - pin map, rates and hardware options. See PLAN.md for the
 * reasoning behind the pin choices.
 *
 *  OSC1 (TIM1)  PA8  CH1 ramp reset    PB15 CH3N pulse   PA11 CH4 sub
 *  OSC2 (TIM4)  PB6  CH1 ramp reset    PB7  CH2 pulse    PB8  CH3 sub
 *  ADC1         PA0..PA7, PB0, PB1 (see cv.h for the channel list)
 *  TIM3         ADC trigger (internal, no pin)
 *  TIM2         PA15 CH1 external sync input (falling edge, pull-up)
 *  I2C2         PB10 SCL, PB11 SDA -> MCP4728;  PB12 -> MCP4728 LDAC
 *  USART1       PA9 TX status/menu, PA10 RX commands, 115200 8N1
 *  LED          PC13 (active low)
 *  SWD          PA13, PA14
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---- What is actually connected on the breadboard -------------------- */
/* Set to 1 once the part is wired; unconnected ADC pins float and would
 * make the pitch wander, so their readings are ignored when 0. */
#define HW_HAS_PITCH2_CV    0   /* PA1: OSC2 pitch CV (else OSC2 follows CV1) */
#define HW_HAS_TUNE_KNOBS   1   /* PA2, PA3 */
#define HW_HAS_PW_KNOBS     1   /* PA4, PA5 */
#define HW_HAS_PW_CV        1   /* PA6, PA7 */
#define HW_HAS_MCP4728      0   /* I2C2 + LDAC */

/* ---- Pitch -------------------------------------------------------------- */
/* Note played with 0 V at the pitch input and the tune knob centred: C2.
 * (Castor & Pollux defaults to 1 V above its lowest note, i.e. the same
 * idea; change to taste.) */
#define PITCH_AT_0V        (2 * PITCH_OCTAVE)
/* Tune knob range: +-2 octaves */
#define TUNE_RANGE_OCT     2

/* Default 1 V/oct front-end, used until a calibration is stored.
 * ADC volts = CV_ADC_V_AT_0V + CV_ADC_V_PER_V * input volts.
 * Current breadboard: 0..8 V -> 0..3.3 V (non-inverting divider).
 * Planned MCP6004 inverting stage (-1..+7 V): 2.85 V at 0 V, -0.4 V/V. */
#define CV_ADC_V_AT_0V     0.0
#define CV_ADC_V_PER_V     (3.3 / 8.0)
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

/* ---- Pulse width (Q16 duty: 65536 = 100 %) ------------------------------ */
#define PW_KNOB_MIN        32768u   /* 50 %: knob fully down */
#define PW_KNOB_MAX        62259u   /* 95 %: knob fully up */
#define PW_LIMIT_MIN       3277u    /* 5 %: knob + CV never goes outside */
#define PW_LIMIT_MAX       62259u   /* 95 % */
/* PW CV front-end: ADC volts = AT_0V + PER_V * input volts.
 * Breadboard: a pot on PA6/PA7; centre (1.65 V) = no change, ends = -+5 V.
 * Planned MCP6004 inverting stage: same numbers with PER_V = -0.33. */
#define PW_CV_ADC_V_AT_0V  1.65
#define PW_CV_ADC_V_PER_V  0.33
#define PW_CV_DUTY_PER_V   0.10     /* 10 % per volt: +-5 V covers it all */
/* One-pole filters at 2 kHz: 4 = ~20 Hz (knob), 2 = ~90 Hz (CV) */
#define PW_KNOB_SMOOTH_SHIFT 4
#define PW_CV_SMOOTH_SHIFT   2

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

/* ---- Debug -------------------------------------------------------------- */
#define DEBUG_BAUD         115200u
#define DEBUG_PRINT_MS     200u

#endif
