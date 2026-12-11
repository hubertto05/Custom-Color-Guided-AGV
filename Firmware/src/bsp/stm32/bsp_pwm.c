/**
 * @file bsp_pwm.c
 * @brief TIM1 CH1..CH4 PWM on PA8..PA11 with a glitch-free start sequence.
 */
#include "bsp/bsp_pwm.h"

#include "stm32f1xx_hal.h"

static TIM_HandleTypeDef s_tim1;
static uint16_t s_period_ticks;

static const uint32_t k_channel[BSP_PWM_CHANNELS] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
                                                     TIM_CHANNEL_4};
static const uint16_t k_pin[BSP_PWM_CHANNELS] = {GPIO_PIN_8, GPIO_PIN_9, GPIO_PIN_10,
                                                 GPIO_PIN_11};

bool bsp_pwm_init(uint32_t freq_hz, const bool initial_high[BSP_PWM_CHANNELS])
{
    const uint16_t all_pins = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;

    /* 1) Drive the pins as plain GPIO at the requested (safe) level first. */
    for (uint32_t i = 0u; i < BSP_PWM_CHANNELS; ++i) {
        HAL_GPIO_WritePin(GPIOA, k_pin[i], initial_high[i] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    GPIO_InitTypeDef g = {0};
    g.Pin = all_pins;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    /* 2) Configure TIM1 with compare values reproducing the same levels. */
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_AFIO_REMAP_TIM1_DISABLE(); /* CH1..CH4 = PA8..PA11 */

    const uint32_t timer_clk_hz = HAL_RCC_GetPCLK2Freq(); /* APB2 prescaler = 1 */
    const uint32_t period = timer_clk_hz / freq_hz;
    if ((period < 100u) || (period > 65535u)) {
        return false;
    }
    s_period_ticks = (uint16_t)period;

    s_tim1.Instance = TIM1;
    s_tim1.Init.Prescaler = 0u;
    s_tim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_tim1.Init.Period = period - 1u;
    s_tim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_tim1.Init.RepetitionCounter = 0u;
    s_tim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&s_tim1) != HAL_OK) {
        return false;
    }

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    for (uint32_t i = 0u; i < BSP_PWM_CHANNELS; ++i) {
        /* PWM1: HIGH while CNT < CCR. CCR = period -> always HIGH, 0 -> always LOW. */
        oc.Pulse = initial_high[i] ? period : 0u;
        if (HAL_TIM_PWM_ConfigChannel(&s_tim1, &oc, k_channel[i]) != HAL_OK) {
            return false;
        }
    }
    for (uint32_t i = 0u; i < BSP_PWM_CHANNELS; ++i) {
        if (HAL_TIM_PWM_Start(&s_tim1, k_channel[i]) != HAL_OK) {
            return false;
        }
    }

    /* 3) Timer outputs already match the GPIO levels: hand the pins over. */
    g.Mode = GPIO_MODE_AF_PP;
    HAL_GPIO_Init(GPIOA, &g);
    return true;
}

uint16_t bsp_pwm_period(void)
{
    return s_period_ticks;
}

void bsp_pwm_set(bsp_pwm_ch_t ch, uint16_t high_ticks)
{
    if ((uint32_t)ch >= BSP_PWM_CHANNELS) {
        return;
    }
    if (high_ticks > s_period_ticks) {
        high_ticks = s_period_ticks;
    }
    __HAL_TIM_SET_COMPARE(&s_tim1, k_channel[ch], high_ticks);
}
