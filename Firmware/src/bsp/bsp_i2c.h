/**
 * @file bsp_i2c.h
 * @brief I2C1 master on PB6 (SCL) / PB7 (SDA), 100 kHz, blocking with timeout.
 *        Board pull-ups R2/R3 are DNP: the colour module must provide them.
 */
#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool bsp_i2c_init(void);
bool bsp_i2c_write(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len);
bool bsp_i2c_read(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len);

/** Bus recovery (9 SCL clocks + re-init) after an error. */
void bsp_i2c_recover(void);

#endif /* BSP_I2C_H */
