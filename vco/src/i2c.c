/*
 * i2c.c - see i2c.h.
 */
#include "i2c.h"
#include "stm32f1xx_hal.h"

#define SCL GPIO_PIN_10
#define SDA GPIO_PIN_11
#define TIMEOUT_LOOPS 20000u   /* ~ a few hundred microseconds */

uint32_t i2c_error_count;

static void pins_af(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = SCL | SDA;
    g.Mode = GPIO_MODE_AF_OD;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
}

static void short_delay(void)
{
    for (volatile int i = 0; i < 100; i++)   /* ~5 us */
        ;
}

static void peripheral_init(void)
{
    I2C2->CR1 = I2C_CR1_SWRST;
    I2C2->CR1 = 0;
    I2C2->CR2 = 36;                    /* APB1 = 36 MHz */
    I2C2->CCR = I2C_CCR_FS | 30;       /* fast mode, Tlow = 2 Thigh: 36M / (3*30) = 400 kHz */
    I2C2->TRISE = 11;                  /* 300 ns * 36 MHz + 1 */
    I2C2->CR1 = I2C_CR1_PE;
}

void i2c_recover(void)
{
    I2C2->CR1 = 0;

    /* Take the pins over as open-drain GPIO and clock out a stuck slave */
    GPIO_InitTypeDef g = {0};
    g.Pin = SCL | SDA;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(GPIOB, SCL | SDA, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &g);
    short_delay();

    for (int i = 0; i < 9 && !HAL_GPIO_ReadPin(GPIOB, SDA); i++) {
        HAL_GPIO_WritePin(GPIOB, SCL, GPIO_PIN_RESET);
        short_delay();
        HAL_GPIO_WritePin(GPIOB, SCL, GPIO_PIN_SET);
        short_delay();
    }
    /* STOP: SDA low -> high while SCL is high */
    HAL_GPIO_WritePin(GPIOB, SCL, GPIO_PIN_RESET);
    short_delay();
    HAL_GPIO_WritePin(GPIOB, SDA, GPIO_PIN_RESET);
    short_delay();
    HAL_GPIO_WritePin(GPIOB, SCL, GPIO_PIN_SET);
    short_delay();
    HAL_GPIO_WritePin(GPIOB, SDA, GPIO_PIN_SET);
    short_delay();

    pins_af();
    peripheral_init();
}

void i2c_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();
    i2c_recover();
}

/* wait until (SR1 & flag); returns 0 on timeout or NACK */
static i2c_status_t wait_sr1(uint32_t flag)
{
    for (uint32_t n = 0; n < TIMEOUT_LOOPS; n++) {
        uint32_t sr1 = I2C2->SR1;
        if (sr1 & I2C_SR1_AF)
            return I2C_ERR_NACK;
        if (sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO))
            return I2C_ERR_BUS;
        if (sr1 & flag)
            return I2C_OK;
    }
    return I2C_ERR_TIMEOUT;
}

static i2c_status_t fail(i2c_status_t st)
{
    i2c_error_count++;
    if (st == I2C_ERR_NACK) {
        I2C2->CR1 |= I2C_CR1_STOP;
        I2C2->SR1 = 0;                 /* clear AF */
    } else {
        i2c_recover();
    }
    return st;
}

i2c_status_t i2c_write(uint8_t addr7, const uint8_t *data, size_t len)
{
    i2c_status_t st;

    for (uint32_t n = 0; I2C2->SR2 & I2C_SR2_BUSY; n++)
        if (n > TIMEOUT_LOOPS)
            return fail(I2C_ERR_TIMEOUT);

    I2C2->CR1 |= I2C_CR1_START;
    if ((st = wait_sr1(I2C_SR1_SB)) != I2C_OK)
        return fail(st);

    I2C2->DR = (uint32_t)addr7 << 1;
    if ((st = wait_sr1(I2C_SR1_ADDR)) != I2C_OK)
        return fail(st);
    (void)I2C2->SR1;
    (void)I2C2->SR2;                    /* clears ADDR */

    for (size_t i = 0; i < len; i++) {
        if ((st = wait_sr1(I2C_SR1_TXE)) != I2C_OK)
            return fail(st);
        I2C2->DR = data[i];
    }
    if ((st = wait_sr1(I2C_SR1_BTF)) != I2C_OK)
        return fail(st);

    I2C2->CR1 |= I2C_CR1_STOP;
    return I2C_OK;
}
