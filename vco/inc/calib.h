/*
 * calib.h - two-point pitch CV calibration and FM zero over the serial port.
 *
 * Apply 1.000 V, press Enter; apply 3.000 V, press Enter. The 1 V/oct gain
 * and the 0 V offset are computed from the two readings (as in Plaits and
 * Braids), checked against the expected front-end, and saved to flash.
 */
#ifndef CALIB_H
#define CALIB_H

#include <stdint.h>
#include "cv.h"
#include "settings.h"

/* Pitch calibration from the CV_ADC_* front-end values in config.h; the
 * ramp calibration is left alone. */
void calib_defaults(settings_t *s);

/* Load from flash, or fall back to the defaults. Prints which. */
void calib_load(settings_t *s);

void calib_start(void);
void calib_start_fm_zero(void);   /* z key: nothing plugged into FM 1 and FM 2 */
int calib_active(void);

/* Main loop: c is the received character or -1. Applies the new
 * calibration to *s (with interrupts off) and saves it when done. */
void calib_poll(int c, settings_t *s);

/* Control interrupt: averages readings while a capture is running. */
void calib_feed(const uint16_t raw16[CV_COUNT]);

void calib_print(const settings_t *s);

#endif
