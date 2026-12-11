/**
 * @file bsp_system.c
 * @brief STM32F103 clock tree, pin housekeeping, cycle counter, reset cause.
 */
#include "bsp/bsp_system.h"

#include "app/app_config.h"
#include "stm32f1xx_hal.h"

static bsp_reset_cause_t s_reset_cause = BSP_RESET_OTHER;

static void capture_reset_cause(void)
{
    const uint32_t csr = RCC->CSR;
    if ((csr & RCC_CSR_IWDGRSTF) != 0u) {
        s_reset_cause = BSP_RESET_WATCHDOG;
    } else if ((csr & RCC_CSR_SFTRSTF) != 0u) {
        s_reset_cause = BSP_RESET_SOFTWARE;
    } else if ((csr & RCC_CSR_PORRSTF) != 0u) {
        s_reset_cause = BSP_RESET_POWER_ON;
    } else if ((csr & RCC_CSR_PINRSTF) != 0u) {
        s_reset_cause = BSP_RESET_PIN;
    } else {
        s_reset_cause = BSP_RESET_OTHER;
    }
    RCC->CSR |= RCC_CSR_RMVF;
}

bool bsp_system_init(void)
{
    capture_reset_cause();

    if (HAL_Init() != HAL_OK) {
        return false;
    }

    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSI;
    osc.HSEState = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.LSIState = RCC_LSI_ON;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL = RCC_PLL_MUL9; /* 8 MHz * 9 = 72 MHz */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        return false;
    }

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                    RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;  /* 72 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;   /* 36 MHz, timers x2 = 72 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;   /* 72 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        return false;
    }

    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    pclk.AdcClockSelection = RCC_ADCPCLK2_DIV6; /* 12 MHz (max 14 MHz) */
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        return false;
    }

    if (HAL_RCC_GetSysClockFreq() != SYSCLK_HZ) {
        return false;
    }

    /* DWT cycle counter for execution-time statistics. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return true;
}

void bsp_gpio_init(void)
{
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* JTAG off, SWD kept: frees PB3/PB4 (PB4 = TIM3_CH1 for the left encoder). */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* Unused pins (context 4.2) -> analog: lowest noise and power. */
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_12;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_3 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 |
            GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOC, &g);
}

uint32_t bsp_time_ms(void)
{
    return HAL_GetTick();
}

void bsp_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

uint32_t bsp_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t bsp_cycles_per_us(void)
{
    return SYSCLK_HZ / 1000000u;
}

bsp_reset_cause_t bsp_reset_cause(void)
{
    return s_reset_cause;
}

uint32_t bsp_irq_save(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void bsp_irq_restore(uint32_t state)
{
    __set_PRIMASK(state);
}

void bsp_fatal(void)
{
    __disable_irq();
    /* Take the four motor pins back as GPIO at the brake level. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
#if MOTOR_OPTO_INVERTED
    GPIOA->BRR = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11; /* LOW -> IN HIGH */
#else
    GPIOA->BSRR = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
#endif
    /* CRH: PA8..PA11 general purpose push-pull output, 2 MHz (MODE=10, CNF=00). */
    GPIOA->CRH = (GPIOA->CRH & ~0x0000FFFFu) | 0x00002222u;
    for (;;) {
        /* Wait for the independent watchdog to reset the MCU. */
    }
}
