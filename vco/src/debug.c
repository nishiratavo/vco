/*
 * debug.c - USART1, TX only on PA9 (PA10 is used by TIM1 CH3).
 */
#include "debug.h"
#include "config.h"
#include "stm32f1xx_hal.h"

void debug_init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_9;
    g.Mode = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    USART1->BRR = (72000000u + DEBUG_BAUD / 2) / DEBUG_BAUD;   /* APB2 = 72 MHz */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void put(char c)
{
    while (!(USART1->SR & USART_SR_TXE))
        ;
    USART1->DR = (uint8_t)c;
}

void debug_str(const char *s)
{
    while (*s) {
        if (*s == '\n')
            put('\r');
        put(*s++);
    }
}

void debug_u32(uint32_t v)
{
    char buf[11];
    int i = sizeof buf - 1;
    buf[i] = 0;
    do {
        buf[--i] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    debug_str(&buf[i]);
}

void debug_i32(int32_t v)
{
    if (v < 0) {
        put('-');
        debug_u32((uint32_t)0 - (uint32_t)v);
    } else {
        debug_u32((uint32_t)v);
    }
}

void debug_fixed(int32_t v, unsigned decimals)
{
    uint32_t div = 1;
    for (unsigned i = 0; i < decimals; i++)
        div *= 10;
    uint32_t mag = v < 0 ? (uint32_t)0 - (uint32_t)v : (uint32_t)v;
    if (v < 0)
        put('-');
    debug_u32(mag / div);
    if (decimals) {
        put('.');
        uint32_t frac = mag % div;
        for (uint32_t d = div / 10; d; d /= 10) {
            put((char)('0' + frac / d));
            frac %= d;
        }
    }
}
