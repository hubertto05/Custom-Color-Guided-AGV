/**
 * @file bsp_tick.h
 * @brief TIM4 periodic interrupt that paces the control loop (Ts = 10 ms).
 */
#ifndef BSP_TICK_H
#define BSP_TICK_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*bsp_tick_cb_t)(void);

/** Configure TIM4 for @p period_us and call @p cb from its ISR (keep it short). */
bool bsp_tick_init(uint32_t period_us, bsp_tick_cb_t cb);
void bsp_tick_start(void);

#endif /* BSP_TICK_H */
