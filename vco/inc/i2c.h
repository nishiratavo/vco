/*
 * i2c.h - polled I2C2 master (PB10 SCL, PB11 SDA), 400 kHz, write only.
 *
 * Written on registers instead of the HAL because the F1 I2C peripheral
 * has known errata (BUSY flag stuck after a reset mid-transfer, see
 * ES096 2.8.7); i2c_recover() clocks the bus free and resets the block.
 */
#ifndef I2C_H
#define I2C_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    I2C_OK = 0,
    I2C_ERR_TIMEOUT,
    I2C_ERR_NACK,
    I2C_ERR_BUS,
} i2c_status_t;

void i2c_init(void);
void i2c_recover(void);
i2c_status_t i2c_write(uint8_t addr7, const uint8_t *data, size_t len);

extern uint32_t i2c_error_count;

#endif
