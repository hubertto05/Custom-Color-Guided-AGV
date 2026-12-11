/**
 * @file bsp_enc.h
 * @brief Hardware quadrature counters (x4).
 *   RIGHT wheel: J4 (ENC1) -> PA0/PA1 -> TIM2 CH1/CH2, no remap.
 *   LEFT  wheel: J5 (ENC2) -> PB4/PB5 -> TIM3 CH1/CH2, partial remap
 *                (A = PB5 = CH2, B = PB4 = CH1: direction set by encoder sign).
 */
#ifndef BSP_ENC_H
#define BSP_ENC_H

#include <stdbool.h>
#include <stdint.h>

#include "common/agv_types.h"

bool bsp_enc_init(void);

/** Raw 16-bit counter of the encoder on the given wheel. */
uint16_t bsp_enc_read(wheel_id_t wheel);

#endif /* BSP_ENC_H */
