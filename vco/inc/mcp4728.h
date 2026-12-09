/*
 * mcp4728.h - quad 12-bit I2C DAC (ramp charge voltages).
 */
#ifndef MCP4728_H
#define MCP4728_H

#include <stdint.h>
#include "i2c.h"

/* Sets the internal 2.048 V reference, gain (config.h), normal power mode */
i2c_status_t mcp4728_init(void);

/* Loads all four channels (fast write, ~200 us at 400 kHz), then pulses
 * LDAC so the outputs change together. */
i2c_status_t mcp4728_write_all(const uint16_t codes[4]);

#endif
