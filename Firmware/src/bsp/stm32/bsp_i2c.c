/**
 * @file bsp_i2c.c
 * @brief I2C1 master (PB6 SCL / PB7 SDA), blocking transfers with timeout and
 *        bus recovery for the F1 "BUSY stuck" errata.
 */
#include "bsp/bsp_i2c.h"

#include "stm32f1xx_hal.h"

#define I2C_CLOCK_HZ       100000u
#define I2C_TIMEOUT_MS     3u
#define I2C_RECOVER_CLOCKS 9u
#define I2C_PIN_SCL        GPIO_PIN_6
#define I2C_PIN_SDA        GPIO_PIN_7

static I2C_HandleTypeDef s_i2c;

static void short_delay(void)
{
    for (volatile uint32_t i = 0u; i < 200u; ++i) {
        /* ~5 us at 72 MHz */
    }
}

static void bus_clear(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = I2C_PIN_SCL | I2C_PIN_SDA;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOB, I2C_PIN_SCL | I2C_PIN_SDA, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &g);
    for (uint32_t i = 0u; i < I2C_RECOVER_CLOCKS; ++i) {
        if (HAL_GPIO_ReadPin(GPIOB, I2C_PIN_SDA) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(GPIOB, I2C_PIN_SCL, GPIO_PIN_RESET);
        short_delay();
        HAL_GPIO_WritePin(GPIOB, I2C_PIN_SCL, GPIO_PIN_SET);
        short_delay();
    }
    /* STOP condition: SDA low -> high while SCL high. */
    HAL_GPIO_WritePin(GPIOB, I2C_PIN_SDA, GPIO_PIN_RESET);
    short_delay();
    HAL_GPIO_WritePin(GPIOB, I2C_PIN_SDA, GPIO_PIN_SET);
    short_delay();
}

static bool peripheral_init(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = I2C_PIN_SCL | I2C_PIN_SDA;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();

    s_i2c.Instance = I2C1;
    s_i2c.Init.ClockSpeed = I2C_CLOCK_HZ;
    s_i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    s_i2c.Init.OwnAddress1 = 0u;
    s_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    s_i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    s_i2c.Init.OwnAddress2 = 0u;
    s_i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    s_i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    return HAL_I2C_Init(&s_i2c) == HAL_OK;
}

bool bsp_i2c_init(void)
{
    __HAL_AFIO_REMAP_I2C1_DISABLE(); /* PB6/PB7 */
    bus_clear();
    return peripheral_init();
}

void bsp_i2c_recover(void)
{
    (void)HAL_I2C_DeInit(&s_i2c);
    bus_clear();
    (void)peripheral_init();
}

bool bsp_i2c_write(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    return HAL_I2C_Mem_Write(&s_i2c, (uint16_t)(addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)(uintptr_t)data, (uint16_t)len,
                             I2C_TIMEOUT_MS) == HAL_OK;
}

bool bsp_i2c_read(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len)
{
    return HAL_I2C_Mem_Read(&s_i2c, (uint16_t)(addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT, data,
                            (uint16_t)len, I2C_TIMEOUT_MS) == HAL_OK;
}
