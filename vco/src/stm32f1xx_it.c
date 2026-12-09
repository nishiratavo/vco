/*
 * stm32f1xx_it.c - interrupt handlers.
 */
#include "stm32f1xx_it.h"
#include "board.h"
#include "stm32f1xx_hal.h"

extern ADC_HandleTypeDef cv_adc;

void NMI_Handler(void) {}
void HardFault_Handler(void) { board_fatal(); }
void MemManage_Handler(void) { board_fatal(); }
void BusFault_Handler(void) { board_fatal(); }
void UsageFault_Handler(void) { board_fatal(); }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* ADC scan buffer half/full -> cv.c callbacks */
void DMA1_Channel1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(cv_adc.DMA_Handle);
}
