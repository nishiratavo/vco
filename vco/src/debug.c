/*
 * debug.c - USART1: TX on PA9 (blocking), RX on PA10 (interrupt + ring buffer).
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
    g.Pin = GPIO_PIN_10;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;            /* idle high when no adapter is connected */
    HAL_GPIO_Init(GPIOA, &g);

    USART1->BRR = (72000000u + DEBUG_BAUD / 2) / DEBUG_BAUD;   /* APB2 = 72 MHz */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);   /* below the CV DMA (1) */
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* ---- RX: single producer (IRQ), single consumer (main loop) ---- */
#define RX_SIZE 32u   /* power of two */
static volatile uint8_t rx_buf[RX_SIZE];
static volatile uint32_t rx_head, rx_tail;

void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t c = (uint8_t)USART1->DR;          /* reading DR also clears ORE */
        if (rx_head - rx_tail < RX_SIZE) {
            rx_buf[rx_head % RX_SIZE] = c;
            rx_head++;
        }
    }
}

int debug_getc(void)
{
    if (rx_tail == rx_head)
        return -1;
    int c = rx_buf[rx_tail % RX_SIZE];
    rx_tail++;
    return c;
}

static void put(char c)
{
    while (!(USART1->SR & USART_SR_TXE))
        debug_waiting();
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
