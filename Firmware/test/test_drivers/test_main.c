/**
 * Motor mapping through the inverting opto, safe init level, clamps, signs;
 * encoder wrap-around; text formatting / parsing.
 */
#include <string.h>
#include <unity.h>

#include "app/app_config.h"
#include "bsp/sim/bsp_sim.h"
#include "common/fmt.h"
#include "drivers/encoder.h"
#include "drivers/motor_drv8871.h"
#include "drivers/tcs34725.h"

void setUp(void)
{
    bsp_sim_reset();
    TEST_ASSERT_TRUE(motor_init());
    motor_set_limit_pct(MOTOR_PWM_LIMIT_DEFAULT_PCT);
    motor_set_direction_sign(WHEEL_LEFT, 1);
    motor_set_direction_sign(WHEEL_RIGHT, 1);
}
void tearDown(void) {}

static void test_map_inverted(void)
{
    /* Brake = IN 1/1 -> GPIO 0/0 through the inverting opto. */
    motor_gpio_duty_t b = motor_map_brake(true);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.in1_gpio_high);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.in2_gpio_high);
    /* Forward 30 %: IN1 = 1, IN2 low 30 % of the time -> GPIO2 high 30 %. */
    motor_gpio_duty_t f = motor_map_drive(30.0f, true);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, f.in1_gpio_high);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.30f, f.in2_gpio_high);
    motor_gpio_duty_t r = motor_map_drive(-30.0f, true);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.30f, r.in1_gpio_high);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r.in2_gpio_high);
    /* Coast = IN 0/0 -> GPIO 1/1. */
    motor_gpio_duty_t c = motor_map_coast(true);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, c.in1_gpio_high);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, c.in2_gpio_high);
    /* Without the opto inversion (U17 fitted) brake is GPIO 1/1. */
    motor_gpio_duty_t nb = motor_map_brake(false);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, nb.in1_gpio_high);
}

static void test_init_starts_in_brake(void)
{
    TEST_ASSERT_TRUE(bsp_sim_pwm_started());
    for (uint32_t ch = 0; ch < BSP_PWM_CHANNELS; ++ch) {
        TEST_ASSERT_EQUAL_UINT16(0u, bsp_sim_pwm((bsp_pwm_ch_t)ch)); /* all GPIO LOW */
    }
}

static void test_clamp_and_sign(void)
{
    const float applied = motor_set_pwm_pct(WHEEL_RIGHT, 90.0f);
    TEST_ASSERT_EQUAL_FLOAT(MOTOR_PWM_LIMIT_DEFAULT_PCT, applied);
    TEST_ASSERT_EQUAL_UINT16(0u, bsp_sim_pwm(BSP_PWM_RIGHT_IN1));
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(0.6f * BSP_SIM_PWM_PERIOD + 0.5f),
                             bsp_sim_pwm(BSP_PWM_RIGHT_IN2));
    motor_set_direction_sign(WHEEL_LEFT, -1);
    (void)motor_set_pwm_pct(WHEEL_LEFT, 20.0f); /* forward for the robot = reverse bridge */
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(0.2f * BSP_SIM_PWM_PERIOD + 0.5f),
                             bsp_sim_pwm(BSP_PWM_LEFT_IN1));
    TEST_ASSERT_EQUAL_UINT16(0u, bsp_sim_pwm(BSP_PWM_LEFT_IN2));
    motor_brake_all();
    for (uint32_t ch = 0; ch < BSP_PWM_CHANNELS; ++ch) {
        TEST_ASSERT_EQUAL_UINT16(0u, bsp_sim_pwm((bsp_pwm_ch_t)ch));
    }
}

static void test_encoder_wrap_and_sign(void)
{
    encoder_t e;
    encoder_reset(&e, 65530u, 1);
    TEST_ASSERT_EQUAL_INT16(10, encoder_update(&e, 4u)); /* wrapped forward */
    TEST_ASSERT_EQUAL_INT16(-14, encoder_update(&e, 65526u));
    TEST_ASSERT_EQUAL_INT32(-4, e.total_counts);
    encoder_reset(&e, 100u, -1);
    TEST_ASSERT_EQUAL_INT16(-5, encoder_update(&e, 105u));
    /* 13.2 counts per 10 ms at 1320 CPR = 60 rpm. */
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 60.0f, encoder_counts_to_rpm(132, 1320.0f, 0.1f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.14159265f * 0.065f,
                             encoder_counts_to_m(1320, 1320.0f, 0.065f));
}

static void test_fmt(void)
{
    char b[64];
    fmt_t f;
    fmt_init(&f, b, sizeof(b));
    fmt_i32(&f, -2147483647 - 1);
    fmt_char(&f, ' ');
    fmt_fixed(&f, -1.2345f, 3);
    fmt_char(&f, ' ');
    fmt_fixed(&f, 0.9996f, 3);
    fmt_char(&f, ' ');
    fmt_scaled(&f, -3.456f, 100.0f);
    fmt_end(&f);
    TEST_ASSERT_EQUAL_STRING("-2147483648 -1.235 1.000 -346", b);
    float v = 0.0f;
    TEST_ASSERT_TRUE(fmt_parse_float("-0.00015", &v));
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, -0.00015f, v);
    TEST_ASSERT_TRUE(fmt_parse_float("88", &v));
    TEST_ASSERT_EQUAL_FLOAT(88.0f, v);
    TEST_ASSERT_FALSE(fmt_parse_float("1e3", &v));
    TEST_ASSERT_FALSE(fmt_parse_float("-", &v));
    char small[4];
    fmt_init(&f, small, sizeof(small));
    fmt_str(&f, "overflow");
    fmt_end(&f); /* terminates the buffer; without it strlen read past it */
    TEST_ASSERT_TRUE(f.overflow);
    TEST_ASSERT_EQUAL(3u, strlen(small));
}

/* Regression for the on-robot bug: BDATAH must come from its own register. */
static void test_tcs_reads_every_byte(void)
{
    const tcs_rgbc_t truth = {109u, 26u, 41u, 0x0126u};
    bsp_sim_set_tcs(true, &truth);
    TEST_ASSERT_TRUE(tcs_init());
    TEST_ASSERT_TRUE(tcs_configure(16u, 21u));
    tcs_rgbc_t got = {0u, 0u, 0u, 0u};
    bool fresh = false;
    TEST_ASSERT_TRUE(tcs_poll(&got, &fresh));
    TEST_ASSERT_TRUE(fresh);
    TEST_ASSERT_EQUAL_UINT16(109u, got.c);
    TEST_ASSERT_EQUAL_UINT16(26u, got.r);
    TEST_ASSERT_EQUAL_UINT16(41u, got.g);
    TEST_ASSERT_EQUAL_UINT16(0x0126u, got.b);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_map_inverted);
    RUN_TEST(test_init_starts_in_brake);
    RUN_TEST(test_clamp_and_sign);
    RUN_TEST(test_encoder_wrap_and_sign);
    RUN_TEST(test_fmt);
    RUN_TEST(test_tcs_reads_every_byte);
    return UNITY_END();
}
