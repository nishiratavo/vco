/*
 * mcp4728.c - commands from the MCP4728 datasheet (DS22187), section 5.6.
 */
#include "mcp4728.h"
#include "config.h"
#include "stm32f1xx_hal.h"

#define LDAC_PORT GPIOB
#define LDAC_PIN  GPIO_PIN_12

static void ldac(int high)
{
    HAL_GPIO_WritePin(LDAC_PORT, LDAC_PIN, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

i2c_status_t mcp4728_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = LDAC_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    ldac(1);                      /* outputs only change on an LDAC pulse */
    HAL_GPIO_Init(LDAC_PORT, &g);

    i2c_status_t st;
    /* 100x ABCD: Vref select, 1 = internal 2.048 V for all channels */
    const uint8_t vref[] = {0x8F};
    /* 110x ABCD: gain select */
    const uint8_t gain[] = {MCP4728_GAIN_X2 ? 0xCF : 0xC0};
    /* 101x PD1A PD0A PD1B PD0B, PD1C PD0C PD1D PD0D xxxx: all normal mode */
    const uint8_t pd[] = {0xA0, 0x00};

    if ((st = i2c_write(MCP4728_ADDR, vref, sizeof vref)) != I2C_OK)
        return st;
    if ((st = i2c_write(MCP4728_ADDR, gain, sizeof gain)) != I2C_OK)
        return st;
    if ((st = i2c_write(MCP4728_ADDR, pd, sizeof pd)) != I2C_OK)
        return st;

    const uint16_t zero[4] = {0};
    return mcp4728_write_all(zero);
}

i2c_status_t mcp4728_write_all(const uint16_t codes[4])
{
    /* Fast write: per channel 00 PD1 PD0 D11..D8, D7..D0 */
    uint8_t buf[8];
    for (int i = 0; i < 4; i++) {
        uint16_t c = codes[i] > 4095 ? 4095 : codes[i];
        buf[2 * i] = (uint8_t)(c >> 8);
        buf[2 * i + 1] = (uint8_t)c;
    }
    i2c_status_t st = i2c_write(MCP4728_ADDR, buf, sizeof buf);
    if (st == I2C_OK) {
        ldac(0);
        for (volatile int i = 0; i < 10; i++)   /* > 210 ns low pulse */
            ;
        ldac(1);
    }
    return st;
}
