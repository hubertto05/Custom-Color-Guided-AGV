/**
 * @file bsp_pwm.h
 * @brief TIM1 4-channel PWM on PA8..PA11 (motor driver inputs through the opto).
 *
 * Channel map [schematic R22]:
 *   CH1 PA8  = M1_IN1 (left,  U2)    CH2 PA9  = M1_IN2 (left,  U2)
 *   CH3 PA10 = M2_IN1 (right, U15)   CH4 PA11 = M2_IN2 (right, U15)
 * Compare value = number of timer ticks the *GPIO* is HIGH in each period
 * (PWM mode 1). 0 = always LOW, period() = always HIGH.
 */
#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_PWM_CHANNELS 4u

typedef enum {
    BSP_PWM_LEFT_IN1 = 0,
    BSP_PWM_LEFT_IN2 = 1,
    BSP_PWM_RIGHT_IN1 = 2,
    BSP_PWM_RIGHT_IN2 = 3
} bsp_pwm_ch_t;

/**
 * Safe start sequence: pins are first driven as GPIO with the level given by
 * @p initial_high (true = GPIO HIGH), the timer is started with matching
 * compare values, and only then the pins are handed to the timer.
 */
bool bsp_pwm_init(uint32_t freq_hz, const bool initial_high[BSP_PWM_CHANNELS]);

/** Ticks per PWM period (ARR + 1). */
uint16_t bsp_pwm_period(void);

void bsp_pwm_set(bsp_pwm_ch_t ch, uint16_t high_ticks);

#endif /* BSP_PWM_H */
