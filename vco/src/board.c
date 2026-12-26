/*
 * board.c - WeAct Blue Pill (STM32F103C8, 8 MHz crystal).
 */
#include "board.h"
#include "stm32f1xx_hal.h"

/* SYSCLK = HCLK = 72 MHz (8 MHz HSE x 9), APB1 = 36 MHz, APB2 = 72 MHz.
 * Timers on APB1 get x2, so every timer counts at 72 MHz. */
static void clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
        board_fatal();

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK)
        board_fatal();
}

void board_init(void)
{
    HAL_Init();
    clock_init();

    /* SWD only: frees PA15, PB3, PB4 (JTAG pins) for the 74HC4051 */
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_13;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);
    board_led(0);

    /* sync switch: PB13 to GND, open (or not fitted) reads as off */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = GPIO_PIN_13;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &g);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void board_led(int on)
{
    /* PC13 LED is active low */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void board_mux_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    board_mux_select(0);
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
}

void board_mux_select(unsigned channel)
{
    GPIOB->BSRR = ((channel & 7u) << 3) | ((~channel & 7u) << (16 + 3));
}

int board_sync_switch(void)
{
    return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET;
}

void board_fatal(void)
{
    __disable_irq();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIOC->CRH = (GPIOC->CRH & ~(0xFu << 20)) | (0x2u << 20);   /* PC13 output */
    for (;;) {
        GPIOC->ODR ^= GPIO_PIN_13;                               /* fast blink */
        for (volatile uint32_t i = 0; i < 600000; i++)
            ;
    }
}

/* Linked with -nostartfiles (STM32-base's startup replaces newlib's crt0),
 * so provide the empty hooks __libc_init_array expects. */
void _init(void) {}
void _fini(void) {}
