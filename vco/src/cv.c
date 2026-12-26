/*
 * cv.c - ADC1 + DMA1 channel 1 + TIM3 trigger.
 */
#include "cv.h"
#include "board.h"
#include "config.h"
#include "stm32f1xx_hal.h"

ADC_HandleTypeDef cv_adc;
static DMA_HandleTypeDef cv_dma;

/* two halves of CV_OVERSAMPLE scans each */
static uint16_t buffer[2 * CV_OVERSAMPLE * CV_COUNT];

#if (CV_OVERSAMPLE * 4095) > 65535 || (65536 % (CV_OVERSAMPLE * 4096)) != 0
#error "CV_OVERSAMPLE must be a power of two <= 16"
#endif
#define SCALE_SHIFT_TO_16BIT (16 - 12 - __builtin_ctz(CV_OVERSAMPLE))

static void process(const uint16_t *half)
{
    uint16_t raw16[CV_COUNT];
    for (int ch = 0; ch < CV_COUNT; ch++) {
        uint32_t sum = 0;
        for (int s = 0; s < CV_OVERSAMPLE; s++)
            sum += half[s * CV_COUNT + ch];
        raw16[ch] = (uint16_t)(sum << SCALE_SHIFT_TO_16BIT);
    }
    uint16_t saw_max[2] = {0, 0};
    for (int s = 0; s < CV_OVERSAMPLE; s++)
        for (int i = 0; i < 2; i++)
            if (half[s * CV_COUNT + CV_SAW1 + i] > saw_max[i])
                saw_max[i] = half[s * CV_COUNT + CV_SAW1 + i];
    cv_frame_ready(raw16, saw_max);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h)
{
    (void)h;
    process(&buffer[0]);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)
{
    (void)h;
    process(&buffer[CV_OVERSAMPLE * CV_COUNT]);
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *h)
{
    RCC_PeriphCLKInitTypeDef clk = {0};
    clk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    clk.AdcClockSelection = RCC_ADCPCLK2_DIV6;      /* 12 MHz (max 14 MHz) */
    HAL_RCCEx_PeriphCLKConfig(&clk);

    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_ANALOG;
    g.Pin = 0xFF;                                    /* PA0..PA7 */
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &g);

    cv_dma.Instance = DMA1_Channel1;
    cv_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    cv_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    cv_dma.Init.MemInc = DMA_MINC_ENABLE;
    cv_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    cv_dma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    cv_dma.Init.Mode = DMA_CIRCULAR;
    cv_dma.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&cv_dma) != HAL_OK)
        board_fatal();
    __HAL_LINKDMA(h, DMA_Handle, cv_dma);

    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

static void trigger_timer_init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    TIM3->CR1 = 0;
    TIM3->PSC = 0;
    TIM3->ARR = 72000000u / CV_TRIGGER_HZ - 1;
    TIM3->CR2 = TIM_CR2_MMS_1;          /* MMS = 010: update -> TRGO */
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 = TIM_CR1_CEN;
}

void cv_init(void)
{
    cv_adc.Instance = ADC1;
    cv_adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    cv_adc.Init.ScanConvMode = ADC_SCAN_ENABLE;
    cv_adc.Init.ContinuousConvMode = DISABLE;
    cv_adc.Init.DiscontinuousConvMode = DISABLE;
    cv_adc.Init.NbrOfConversion = CV_COUNT;
    cv_adc.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
    if (HAL_ADC_Init(&cv_adc) != HAL_OK)
        board_fatal();

    /* 28.5 + 12.5 cycles at 12 MHz = 3.4 us per channel, 34 us per scan,
     * well inside the 62.5 us between triggers. Inputs must be driven by
     * an op-amp or a pot <= ~10k (sources above that need a longer time). */
    static const uint32_t channels[CV_COUNT] = {
        ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3, ADC_CHANNEL_4,
        ADC_CHANNEL_5, ADC_CHANNEL_6, ADC_CHANNEL_7, ADC_CHANNEL_8, ADC_CHANNEL_9,
    };
    ADC_ChannelConfTypeDef c = {0};
    c.SamplingTime = ADC_SAMPLETIME_28CYCLES_5;
    for (int i = 0; i < CV_COUNT; i++) {
        c.Channel = channels[i];
        c.Rank = ADC_REGULAR_RANK_1 + i;
        if (HAL_ADC_ConfigChannel(&cv_adc, &c) != HAL_OK)
            board_fatal();
    }

    /* the F1 ADC needs its offset calibration after power-up */
    if (HAL_ADCEx_Calibration_Start(&cv_adc) != HAL_OK)
        board_fatal();

    if (HAL_ADC_Start_DMA(&cv_adc, (uint32_t *)buffer,
                          sizeof buffer / sizeof buffer[0]) != HAL_OK)
        board_fatal();

    trigger_timer_init();
}
