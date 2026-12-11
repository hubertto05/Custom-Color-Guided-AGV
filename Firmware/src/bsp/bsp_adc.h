/**
 * @file bsp_adc.h
 * @brief ADC1 scan of the 5 line sensors with circular DMA and oversampling.
 *   rank 1..5 = LINE1..LINE5 = PB0 (ch8), PB1 (ch9), PA2 (ch2), PA3 (ch3), PA4 (ch4).
 */
#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_ADC_LINE_CHANNELS 5u

bool bsp_adc_init(void);

/** Average of the DMA buffer (last LINE_ADC_OVERSAMPLE scans), 12-bit counts. */
void bsp_adc_read_line(uint16_t out[BSP_ADC_LINE_CHANNELS]);

#endif /* BSP_ADC_H */
