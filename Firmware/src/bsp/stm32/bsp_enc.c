/**
 * @file bsp_enc.c
 * @brief TIM2 (right, PA0/PA1) and TIM3 partial remap (left, PB4/PB5) in
 *        encoder mode TI12 (x4 counting).
 */
#include "bsp/bsp_enc.h"

#include "app/app_config.h"
#include "stm32f1xx_hal.h"

static TIM_HandleTypeDef s_tim_right; /* TIM2 */
static TIM_HandleTypeDef s_tim_left;  /* TIM3 */

static bool encoder_timer_init(TIM_HandleTypeDef *h, TIM_TypeDef *instance)
{
    h->Instance = instance;
    h->Init.Prescaler = 0u;
    h->Init.CounterMode = TIM_COUNTERMODE_UP;
    h->Init.Period = 0xFFFFu;
    h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_Encoder_InitTypeDef enc = {0};
    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = ENCODER_INPUT_FILTER;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = ENCODER_INPUT_FILTER;
    if (HAL_TIM_Encoder_Init(h, &enc) != HAL_OK) {
        return false;
    }
    return HAL_TIM_Encoder_Start(h, TIM_CHANNEL_ALL) == HAL_OK;
}

bool bsp_enc_init(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP; /* R40..R43 are DNP; weak internal pull-up as a fallback */

    /* Right encoder J4 -> PA0 (A) / PA1 (B) -> TIM2 CH1/CH2. */
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_AFIO_REMAP_TIM2_DISABLE();
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOA, &g);

    /* Left encoder J5 -> PB5 (A) / PB4 (B) -> TIM3 CH2/CH1 (partial remap).
     * Requires JTAG disabled (done in bsp_gpio_init). */
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_AFIO_REMAP_TIM3_PARTIAL();
    g.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOB, &g);

    return encoder_timer_init(&s_tim_right, TIM2) && encoder_timer_init(&s_tim_left, TIM3);
}

uint16_t bsp_enc_read(wheel_id_t wheel)
{
    return (wheel == WHEEL_LEFT) ? (uint16_t)TIM3->CNT : (uint16_t)TIM2->CNT;
}
