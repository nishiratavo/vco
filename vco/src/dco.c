/*
 * dco.c - timer setup for the two oscillators.
 *
 * Both TIM1 (APB2) and TIM4 (APB1 x2) count at 72 MHz. PSC, ARR and the
 * CCRs are all preloaded, and UDIS is held while writing them, so a new
 * frequency is applied as one set at an update event: no glitches.
 */
#include "dco.h"
#include "config.h"
#include "pitch.h"
#include "stm32f1xx_hal.h"

/* OSC1 pulse uses CH3N (PB15), same polarity as CH3: PA10 is USART1 RX */
dco_t dco1 = {.tim = TIM1, .ch_reset = 1, .ch_pulse = 3, .ch_sub = 4, .pulse_on_n = 1};
dco_t dco2 = {.tim = TIM4, .ch_reset = 1, .ch_pulse = 2, .ch_sub = 3};

#define OCM_PWM1   6u   /* high while CNT < CCR */
#define OCM_TOGGLE 3u   /* toggle on CNT == CCR */

/* Trigger wiring inside the F103 (RM0008, "TIMx internal trigger connection") */
#define TS_TIM4_FROM_TIM1 0u                /* TIM4 ITR0 = TIM1 TRGO */
#define TS_TIM1_FROM_TIM2 TIM_SMCR_TS_0     /* TIM1 ITR1 = TIM2 TRGO */
#define SMS_RESET         TIM_SMCR_SMS_2    /* trigger restarts the counter */

static volatile uint32_t *ccr(TIM_TypeDef *t, uint8_t ch)
{
    return &t->CCR1 + (ch - 1);   /* CCR1..CCR4 are consecutive */
}

static void set_mode(TIM_TypeDef *t, uint8_t ch, uint32_t ocm, int preload, int on_n)
{
    volatile uint32_t *ccmr = ch <= 2 ? &t->CCMR1 : &t->CCMR2;
    uint32_t shift = (ch - 1) % 2 ? 8 : 0;
    uint32_t bits = (ocm << 4) | (preload ? TIM_CCMR1_OC1PE : 0);   /* CCxS = 00: output */
    *ccmr = (*ccmr & ~(0xFFu << shift)) | (bits << shift);
    /* CCxE = 0, CCxNE = 1: only the N pin drives, OCxN = OCxREF (not inverted) */
    t->CCER |= (on_n ? TIM_CCER_CC1NE : TIM_CCER_CC1E) << (4 * (ch - 1));
}

static void timer_init(dco_t *d)
{
    TIM_TypeDef *t = d->tim;

    t->CR1 = TIM_CR1_ARPE;           /* up-counting, ARR preloaded */
    t->CR2 = 0;
    t->SMCR = 0;
    t->CCER = 0;
    set_mode(t, d->ch_reset, OCM_PWM1, 1, 0);
    set_mode(t, d->ch_pulse, OCM_PWM1, 1, d->pulse_on_n);
    set_mode(t, d->ch_sub, OCM_TOGGLE, 0, 0);
    *ccr(t, d->ch_sub) = 0;          /* toggle when each period starts */

    if (IS_TIM_BREAK_INSTANCE(t)) {
        t->RCR = 0;
        t->BDTR = TIM_BDTR_MOE;      /* advanced timer: enable the outputs */
    }

    dco_regs_t r;
    dco_compute(PITCH_TIMER_HZ / 440, DCO_DUTY_50, RAMP_RESET_NS, &r);
    dco_apply(d, &r);
    t->EGR = TIM_EGR_UG;             /* load the shadow registers now */
    t->CR1 |= TIM_CR1_CEN;
}

/* PA15 -> TIM2 capture 1 -> TIM2 TRGO, available to TIM1 as ITR1.
 * The external input transistor inverts, so a rising edge at the jack is a
 * falling edge here. */
static void sync_input_init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_15;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;            /* quiet when nothing is connected */
    HAL_GPIO_Init(GPIOA, &g);

    /* TIM2_CH1 on PA15. SWJ_CFG reads back as undefined, so it must be
     * written again with every MAPR change: keep SWD on, JTAG off. */
    AFIO->MAPR = (AFIO->MAPR & ~(AFIO_MAPR_SWJ_CFG | AFIO_MAPR_TIM2_REMAP)) |
                 AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_TIM2_REMAP_PARTIALREMAP1;

    TIM2->CR1 = 0;
    TIM2->PSC = 0;
    TIM2->ARR = 0xFFFF;
    TIM2->CCMR1 = TIM_CCMR1_CC1S_0 |                    /* CH1 = input TI1 */
                  TIM_CCMR1_IC1F_0 | TIM_CCMR1_IC1F_1;  /* 8 equal samples: ~0.1 us */
    TIM2->CCER = TIM_CCER_CC1P | TIM_CCER_CC1E;         /* capture falling edges */
    TIM2->CR2 = TIM_CR2_MMS_1 | TIM_CR2_MMS_0;          /* each capture -> TRGO */
    TIM2->CR1 = TIM_CR1_CEN;
}

static void set_sync(TIM_TypeDef *t, uint32_t source, int on)
{
    t->SMCR = source;                /* pick the source with the slave mode off */
    if (on)
        t->SMCR = source | SMS_RESET;
}

void dco_sync_osc2(int on)
{
    set_sync(TIM4, TS_TIM4_FROM_TIM1, on);
}

void dco_sync_ext(int on)
{
    set_sync(TIM1, TS_TIM1_FROM_TIM2, on);
}

void dco_init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;   /* 2 MHz edges: plenty for audio, less noise */
    g.Pin = GPIO_PIN_8 | GPIO_PIN_11;                  /* OSC1 reset, sub */
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_15;                               /* OSC1 pulse (CH3N) */
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8;      /* OSC2 reset, pulse, sub */
    HAL_GPIO_Init(GPIOB, &g);

    timer_init(&dco1);
    timer_init(&dco2);

    /* TIM1 TRGO = OC1REF, the reset pulse: rises at every period start. The
     * update event would be the obvious choice, but dco_apply() masks it
     * (UDIS) while writing, and a wrap in that window would lose a sync. */
    TIM1->CR2 = TIM_CR2_MMS_2;
    sync_input_init();
}

void dco_apply(dco_t *d, const dco_regs_t *r)
{
    TIM_TypeDef *t = d->tim;

    t->CR1 |= TIM_CR1_UDIS;          /* no update event while half-written */
    t->PSC = r->psc;
    t->ARR = r->arr;
    *ccr(t, d->ch_reset) = r->ccr_reset;
    *ccr(t, d->ch_pulse) = r->ccr_pulse;
    t->CR1 &= ~TIM_CR1_UDIS;

    d->regs = *r;
}
