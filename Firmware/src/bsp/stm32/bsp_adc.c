/**
 * @file bsp_adc.c
 * @brief ADC1 continuous scan of 5 channels, DMA1 channel 1 circular buffer.
 *        One scan = 5 x (239.5 + 12.5) cycles @ 12 MHz = 105 us, so the
 *        LINE_ADC_OVERSAMPLE-scan buffer spans ~3.4 ms of the 10 ms period.
 */
#include "bsp/bsp_adc.h"

#include "app/app_config.h"
#include "stm32f1xx_hal.h"

static ADC_HandleTypeDef s_adc;
static DMA_HandleTypeDef s_dma;
static volatile uint16_t s_buf[LINE_ADC_OVERSAMPLE * BSP_ADC_LINE_CHANNELS];

/* LINE1..LINE5 in rank order (schematic R22, connector J1 pins 3..7). */
static const uint32_t k_channels[BSP_ADC_LINE_CHANNELS] = {
    ADC_CHANNEL_8, /* LINE1 PB0 */
    ADC_CHANNEL_9, /* LINE2 PB1 */
    ADC_CHANNEL_2, /* LINE3 PA2 */
    ADC_CHANNEL_3, /* LINE4 PA3 */
    ADC_CHANNEL_4  /* LINE5 PA4 */
};

bool bsp_adc_init(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &g);

    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    s_dma.Instance = DMA1_Channel1;
    s_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    s_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    s_dma.Init.MemInc = DMA_MINC_ENABLE;
    s_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_dma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    s_dma.Init.Mode = DMA_CIRCULAR;
    s_dma.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&s_dma) != HAL_OK) {
        return false;
    }
    __HAL_LINKDMA(&s_adc, DMA_Handle, s_dma);

    s_adc.Instance = ADC1;
    s_adc.Init.ScanConvMode = ADC_SCAN_ENABLE;
    s_adc.Init.ContinuousConvMode = ENABLE;
    s_adc.Init.DiscontinuousConvMode = DISABLE;
    s_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    s_adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    s_adc.Init.NbrOfConversion = (uint32_t)BSP_ADC_LINE_CHANNELS;
    if (HAL_ADC_Init(&s_adc) != HAL_OK) {
        return false;
    }

    ADC_ChannelConfTypeDef ch = {0};
    ch.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    for (uint32_t i = 0u; i < BSP_ADC_LINE_CHANNELS; ++i) {
        ch.Channel = k_channels[i];
        ch.Rank = ADC_REGULAR_RANK_1 + i;
        if (HAL_ADC_ConfigChannel(&s_adc, &ch) != HAL_OK) {
            return false;
        }
    }

    if (HAL_ADCEx_Calibration_Start(&s_adc) != HAL_OK) {
        return false;
    }
    /* DMA interrupts are not enabled in the NVIC: the buffer is simply polled. */
    return HAL_ADC_Start_DMA(&s_adc, (uint32_t *)(uintptr_t)s_buf,
                             LINE_ADC_OVERSAMPLE * BSP_ADC_LINE_CHANNELS) == HAL_OK;
}

void bsp_adc_read_line(uint16_t out[BSP_ADC_LINE_CHANNELS])
{
    uint32_t sum[BSP_ADC_LINE_CHANNELS] = {0u};
    for (uint32_t s = 0u; s < LINE_ADC_OVERSAMPLE; ++s) {
        for (uint32_t c = 0u; c < BSP_ADC_LINE_CHANNELS; ++c) {
            sum[c] += s_buf[(s * BSP_ADC_LINE_CHANNELS) + c];
        }
    }
    for (uint32_t c = 0u; c < BSP_ADC_LINE_CHANNELS; ++c) {
        out[c] = (uint16_t)((sum[c] + (LINE_ADC_OVERSAMPLE / 2u)) / LINE_ADC_OVERSAMPLE);
    }
}
