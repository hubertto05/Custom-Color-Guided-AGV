/**
 * @file bsp_system.h
 * @brief Clock, pin housekeeping, time base and reset cause.
 *        HAL-free interface: implemented by bsp/stm32 (target) or bsp/sim (host).
 */
#ifndef BSP_SYSTEM_H
#define BSP_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BSP_RESET_POWER_ON = 0,
    BSP_RESET_WATCHDOG,
    BSP_RESET_SOFTWARE,
    BSP_RESET_PIN,
    BSP_RESET_OTHER
} bsp_reset_cause_t;

/** HAL init, SYSCLK 72 MHz from HSE 8 MHz. Returns false if HSE/PLL fail. */
bool bsp_system_init(void);

/** GPIO clocks, JTAG off (SWD kept, frees PB4), unused pins analog. */
void bsp_gpio_init(void);

uint32_t bsp_time_ms(void);

/** Blocking delay (start-up only, never in the control path). */
void bsp_delay_ms(uint32_t ms);

/** Free running CPU cycle counter (DWT), for loop timing statistics. */
uint32_t bsp_cycles(void);
uint32_t bsp_cycles_per_us(void);

bsp_reset_cause_t bsp_reset_cause(void);

/** Global interrupt mask helpers for short critical sections. */
uint32_t bsp_irq_save(void);
void bsp_irq_restore(uint32_t state);

/** Last-resort stop: motor pins to brake level, then spin (watchdog resets). */
void bsp_fatal(void);

#endif /* BSP_SYSTEM_H */
