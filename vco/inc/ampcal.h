/*
 * ampcal.h - runs the ramp height calibration (ramp.h) for both oscillators
 * at once, over the serial port. Needs the DAC and the saw feedback circuit
 * (PB0, PB1: step 12 of hardware/breadboard_tests.pdf).
 */
#ifndef AMPCAL_H
#define AMPCAL_H

#include <stdint.h>
#include "settings.h"

void ampcal_start(void);
void ampcal_cancel(void);
int ampcal_active(void);

/* Main loop: prints progress; when done applies the result to *s (with
 * interrupts off) and saves it. Returns 1 on the call that ends the run. */
int ampcal_poll(settings_t *s);

/* Control interrupt. override: 1 if oscillator i must play *pitch with the
 * Q4 charge code *code instead of its own. feed: highest saw samples since
 * the last call. */
int ampcal_override(int i, pitch_q16_t *pitch, uint16_t *code);
void ampcal_feed(const uint16_t saw_max[SETTINGS_NUM_OSC]);

void ampcal_print(const settings_t *s);

#endif
