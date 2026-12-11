/**
 * @file bsp_tick.c
 * @brief TIM4 update interrupt = control loop heartbeat.
 */
#include "bsp/bsp_tick.h"

#include "stm32f1xx_hal.h"

#define TICK_IRQ_PRIORITY 1u
#define TICK_TIMER_CLK_HZ 1000000u /* 1 us resolution */

static bsp_tick_cb_t s_cb;

bool bsp_tick_init(uint32_t period_us, bsp_tick_cb_t cb)
{
    if ((cb == NULL) || (period_us < 100u) || (period_us > 65535u)) {
        return false;
    }
    s_cb = cb;

    __HAL_RCC_TIM4_CLK_ENABLE();
    /* APB1 = 36 MHz with prescaler 2 -> timer clock = 2 * PCLK1 = 72 MHz. */
    const uint32_t timer_clk_hz = 2u * HAL_RCC_GetPCLK1Freq();
    TIM4->CR1 = 0u;
    TIM4->PSC = (uint16_t)((timer_clk_hz / TICK_TIMER_CLK_HZ) - 1u);
    TIM4->ARR = (uint16_t)(period_us - 1u);
    TIM4->EGR = TIM_EGR_UG; /* load PSC/ARR */
    TIM4->SR = 0u;
    TIM4->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM4_IRQn, TICK_IRQ_PRIORITY, 0u);
    return true;
}

void bsp_tick_start(void)
{
    TIM4->CNT = 0u;
    TIM4->SR = 0u;
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
    TIM4->CR1 |= TIM_CR1_CEN;
}

void TIM4_IRQHandler(void)
{
    if ((TIM4->SR & TIM_SR_UIF) != 0u) {
        TIM4->SR = (uint16_t)~TIM_SR_UIF;
        s_cb();
    }
}
