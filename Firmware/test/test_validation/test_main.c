/* Independent checks of the handed-over PD/PI architecture.
 * All numerical trajectories below are simulations, not measurements.
 * Motor model: K/(s+a), exact ZOH, 10 ms; 1320 CPR quantisation;
 * no friction/dead zone, no measurement noise, no payload mismatch.
 */
#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "app/app_config.h"
#include "app/app_params.h"
#include "app/color_classifier.h"
#include "app/startup_policy.h"
#include "control/pi_speed.h"
#include "control/pd_line.h"
#include "control/kinematics.h"
#include "drivers/encoder.h"
#include "drivers/line_sensor.h"

#define TS 0.01f
#define CPR 1320.0f
#define DIAMETER 0.065f
#define TRACK 0.180f
#define PI_F 3.14159265358979323846f

void setUp(void) {}
void tearDown(void) {}

typedef struct { float peak, final, mean_err, settle_s; unsigned saturated; } metrics_t;

static metrics_t simulate_pi(float kplant, float a, float kp, float ki,
                             float input_dist_pct)
{
    pi_speed_cfg_t cfg = {kp, ki, TS, 60.0f, PI_AW_CONDITIONAL};
    pi_speed_t pi;
    pi_speed_init(&pi, &cfg);
    const float sp = 0.300f / (PI_F * DIAMETER) * 60.0f;
    const float phi = expf(-a * TS);
    const float gamma = kplant * (1.0f - phi) / a;
    float rpm = 0.0f;
    double position = 0.0;
    int32_t prev = 0;
    float history[500];
    metrics_t m = {0};
    for (unsigned n = 0; n < 500; ++n) {
        const int32_t count = (int32_t)floor(position);
        const float measured = (float)(count - prev) * 60.0f / (CPR * TS);
        prev = count;
        const float u = pi_speed_step(&pi, sp, measured);
        TEST_ASSERT_TRUE(isfinite(u));
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.0f, fabsf(u));
        m.saturated += pi.saturated ? 1u : 0u;
        const float next = phi * rpm + gamma * (u + input_dist_pct);
        position += 0.5 * (double)(rpm + next) * (double)TS * (double)CPR / 60.0;
        rpm = next;
        history[n] = rpm;
        m.peak = fmaxf(m.peak, rpm);
        if (n >= 300u) m.mean_err += (rpm - sp) / 200.0f;
    }
    m.final = rpm;
    for (int n = 499; n >= 0; --n) {
        if (fabsf(history[n] - sp) > 0.02f * sp) {
            m.settle_s = (float)(n + 1) * TS;
            break;
        }
    }
    return m;
}

static void report_pi(const char *wheel, metrics_t m)
{
    char msg[200];
    snprintf(msg, sizeof(msg),
             "SIM %s target=88.147rpm peak=%.3f final=%.3f mean_error=%.4f settle2%%=%.3fs saturation=%u/500",
             wheel, (double)m.peak, (double)m.final, (double)m.mean_err,
             (double)m.settle_s, m.saturated);
    TEST_MESSAGE(msg);
}

static void test_requested_pi_with_quantised_encoder_right(void)
{
    metrics_t m = simulate_pi(25.94f, 7.701f, 0.320f, 3.046f, 0.0f);
    report_pi("R", m);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 88.14735f, m.final);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f, m.mean_err);
    TEST_ASSERT_LESS_THAN_FLOAT(1.0f, m.settle_s);
}

static void test_requested_pi_with_quantised_encoder_left(void)
{
    /* Physical negative motor sign is corrected by the retained BSP direction.
     * The plant here is expressed in robot-forward rpm and %PWM. */
    metrics_t m = simulate_pi(23.82f, 7.555f, 0.355f, 3.317f, 0.0f);
    report_pi("L", m);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 88.14735f, m.final);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.0f, m.mean_err);
    TEST_ASSERT_LESS_THAN_FLOAT(1.0f, m.settle_s);
}

static void test_pi_rejects_simple_load_disturbance(void)
{
    metrics_t m = simulate_pi(25.94f, 7.701f, 0.320f, 3.046f, -8.0f);
    report_pi("R disturbance -8%", m);
    TEST_ASSERT_FLOAT_WITHIN(0.20f, 0.0f, m.mean_err);
}

static void test_pi_antiwindup_and_reset(void)
{
    for (unsigned mode = PI_AW_CONDITIONAL; mode <= PI_AW_BACKCALC; ++mode) {
        pi_speed_cfg_t cfg = {0.32f, 3.046f, TS, 60.0f, (pi_aw_mode_t)mode};
        pi_speed_t pi;
        pi_speed_init(&pi, &cfg);
        for (unsigned n = 0; n < 1000; ++n) {
            TEST_ASSERT_FLOAT_WITHIN(0.001f, 60.0f,
                                    pi_speed_step(&pi, 1000.0f, 0.0f));
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.0f, fabsf(pi.integ_pct));
        }
        const float reverse = pi_speed_step(&pi, 0.0f, 100.0f);
        TEST_ASSERT_TRUE(reverse < 0.0f);
        pi_speed_reset(&pi);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, pi.integ_pct);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, pi.u_pct);
    }
}

static void test_pi_negative_feedback(void)
{
    pi_speed_cfg_t cfg = {0.32f, 3.046f, TS, 60.0f, PI_AW_CONDITIONAL};
    pi_speed_t pi;
    pi_speed_init(&pi, &cfg);
    TEST_ASSERT_TRUE(pi_speed_step(&pi, 80.0f, 70.0f) > 0.0f);
    pi_speed_reset(&pi);
    TEST_ASSERT_TRUE(pi_speed_step(&pi, 80.0f, 90.0f) < 0.0f);
}

static void test_encoder_units_wrap_and_sign(void)
{
    encoder_t enc;
    encoder_reset(&enc, 65530u, 1);
    TEST_ASSERT_EQUAL_INT16(10, encoder_update(&enc, 4u));
    TEST_ASSERT_EQUAL_INT16(-14, encoder_update(&enc, 65526u));
    encoder_reset(&enc, 100u, -1);
    TEST_ASSERT_EQUAL_INT16(-10, encoder_update(&enc, 110u));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 60.0f, encoder_counts_to_rpm(132, CPR, 0.1f));
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, PI_F * DIAMETER,
                            encoder_counts_to_m(1320, CPR, DIAMETER));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, encoder_counts_to_rpm(1, 0.0f, TS));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, encoder_counts_to_rpm(1, CPR, 0.0f));
}

static void test_line_normalisation_polarity_order_and_zero_signal(void)
{
    line_cal_t cal;
    line_cfg_t cfg;
    line_meas_t out;
    line_cfg_default(&cfg);
    for (unsigned i = 0; i < 5u; ++i) {
        cal.white[i] = 3500u;
        cal.black[i] = 600u;
    }
    const uint16_t left[5] = {600,3500,3500,3500,3500};
    line_process(left, &cal, &cfg, LINE_MODE_FULL, NULL, &out);
    TEST_ASSERT_TRUE(out.found);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -28.0f * (float)cfg.order, out.err_mm);
    cfg.order = (int8_t)-cfg.order;
    line_process(left, &cal, &cfg, LINE_MODE_FULL, NULL, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -28.0f * (float)cfg.order, out.err_mm);
    const uint16_t white[5] = {3500,3500,3500,3500,3500};
    line_process(white, &cal, &cfg, LINE_MODE_FULL, NULL, &out);
    TEST_ASSERT_FALSE(out.found);
    TEST_ASSERT_TRUE(isfinite(out.err_mm));
    for (unsigned i = 0; i < 5u; ++i) {
        cal.white[i] = 600u;
        cal.black[i] = 3500u;
    }
    const uint16_t inverted[5] = {3500,600,600,600,600};
    line_process(inverted, &cal, &cfg, LINE_MODE_FULL, NULL, &out);
    TEST_ASSERT_TRUE(out.found);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -28.0f * (float)cfg.order, out.err_mm);
}

static void test_color_votes_require_consecutive_colors(void)
{
    color_cfg_t cfg;
    color_vote_t vote;
    color_cfg_default(&cfg);
    cfg.votes_required = 3;
    color_vote_reset(&vote);
    color_result_t sample = {0};
    sample.present = true;
    for (unsigned n = 0; n < 20; ++n) {
        sample.color = (n & 1u) ? CARGO_COLOR_RED : CARGO_COLOR_BLUE;
        TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&vote, &cfg, &sample));
    }
    sample.color = CARGO_COLOR_UNKNOWN;
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&vote, &cfg, &sample));
    sample.color = CARGO_COLOR_RED;
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&vote, &cfg, &sample));
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, color_vote_feed(&vote, &cfg, &sample));
    TEST_ASSERT_EQUAL(CARGO_COLOR_RED, color_vote_feed(&vote, &cfg, &sample));
    color_vote_reset(&vote);
    TEST_ASSERT_EQUAL(CARGO_COLOR_NONE, vote.locked);
}

static void test_color_calibration_rejects_missing_or_duplicate_references(void)
{
    color_cal_t cal;
    color_cal_default(&cal);
    cal.valid_mask = 15u;
    TEST_ASSERT_FALSE(color_cal_valid(&cal));
    cal.ref[COLOR_REF_DARK] = (tcs_rgbc_t){10,10,10,10};
    cal.ref[COLOR_REF_EMPTY] = (tcs_rgbc_t){110,43,43,43};
    cal.ref[COLOR_REF_RED] = (tcs_rgbc_t){510,410,60,40};
    cal.ref[COLOR_REF_BLUE] = (tcs_rgbc_t){510,40,60,410};
    TEST_ASSERT_TRUE(color_cal_valid(&cal));
    cal.ref[COLOR_REF_RED] = cal.ref[COLOR_REF_BLUE];
    TEST_ASSERT_FALSE(color_cal_valid(&cal));
}

static void test_nested_pd_pi_discrete_model_at_03mps(void)
{
    app_params_t params;
    params_defaults(&params);
    pd_line_cfg_t pdc = {params.pd_kp, params.pd_kd, params.pd_d_tau_s, TS,
                         params.pd_omega_limit_rps, params.pd_d_filter,0.0f};
    pd_line_t pd;
    pd_line_init(&pd, &pdc);
    pi_speed_t pi[2];
    const float k[2] = {23.82f,25.94f}, a[2] = {7.555f,7.701f};
    float rpm[2] = {0}, last_pwm[2] = {0};
    double position[2] = {0};
    int32_t prev_count[2] = {0};
    for (unsigned w = 0; w < 2; ++w) {
        pi_speed_cfg_t cfg = {params.pi_kp[w],params.pi_ki[w],TS,
                             params.pwm_limit_pct,PI_AW_CONDITIONAL};
        pi_speed_init(&pi[w], &cfg);
    }
    /* Small-angle chassis around straight reference; +y means left of line.
     * At t=4s reference becomes a radius .5m arc (constant omega .6rad/s).
     * Real code PD/PI, exact wheel ZOH and quantised feedback are used.
     * Line error itself is an ideal geometric sample, no ADC noise or payload.
     */
    float y = 0.005f, heading = 0.0f, peak_error_mm = 0.0f, mean_abs_error = 0.0f;
    unsigned pwm_saturated = 0u;
    for (unsigned n = 0; n < 1000u; ++n) {
        const float e_mm = (y + 0.068f * heading) * 1000.0f;
        const float omega_ref = pd_line_step(&pd, e_mm);
        const float vl_ref = 0.300f - TRACK * omega_ref / 2.0f;
        const float vr_ref = 0.300f + TRACK * omega_ref / 2.0f;
        const float ref[2] = {vl_ref,vr_ref};
        peak_error_mm = fmaxf(peak_error_mm, fabsf(e_mm));
        if (n > 800u) mean_abs_error += fabsf(e_mm) / 199.0f;
        for (unsigned w = 0; w < 2; ++w) {
            const int32_t count = (int32_t)floor(position[w]);
            const float measured = (float)(count - prev_count[w]) * 60.0f / (CPR * TS);
            prev_count[w] = count;
            const float sp = ref[w] / (PI_F * DIAMETER) * 60.0f;
            const float u = pi_speed_step(&pi[w], sp, measured);
            last_pwm[w] = u;
            pwm_saturated += pi[w].saturated ? 1u : 0u;
            const float phi = expf(-a[w] * TS);
            const float next = phi * rpm[w] + k[w] * (1.0f-phi) / a[w] * u;
            position[w] += 0.5 * (double)(rpm[w] + next) * (double)TS * (double)CPR / 60.0;
            rpm[w] = next;
            TEST_ASSERT_TRUE(isfinite(rpm[w]));
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(params.pwm_limit_pct, fabsf(u));
        }
        const float vl = rpm[0] * PI_F * DIAMETER / 60.0f;
        const float vr = rpm[1] * PI_F * DIAMETER / 60.0f;
        const float omega = (vr - vl) / TRACK;
        const float v = (vr + vl) / 2.0f;
        y += v * sinf(heading) * TS;
        heading += (omega - (n >= 400u ? 0.6f : 0.0f)) * TS;
    }
    char msg[220];
    snprintf(msg,sizeof(msg),"SIM nested @vref=.300: peak_error=%.3fmm, final_arc_mean_abs_error=%.3fmm, PWM=%.2f/%.2f%%, saturated=%u/2000",
             (double)peak_error_mm,(double)mean_abs_error,(double)last_pwm[0],
             (double)last_pwm[1],pwm_saturated);
    TEST_MESSAGE(msg);
    TEST_ASSERT_LESS_THAN_FLOAT(15.0f,peak_error_mm);
    TEST_ASSERT_LESS_THAN_FLOAT(5.0f,mean_abs_error);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_requested_pi_with_quantised_encoder_right);
    RUN_TEST(test_requested_pi_with_quantised_encoder_left);
    RUN_TEST(test_pi_rejects_simple_load_disturbance);
    RUN_TEST(test_pi_antiwindup_and_reset);
    RUN_TEST(test_pi_negative_feedback);
    RUN_TEST(test_encoder_units_wrap_and_sign);
    RUN_TEST(test_line_normalisation_polarity_order_and_zero_signal);
    RUN_TEST(test_color_votes_require_consecutive_colors);
    RUN_TEST(test_color_calibration_rejects_missing_or_duplicate_references);
    RUN_TEST(test_nested_pd_pi_discrete_model_at_03mps);
    return UNITY_END();
}
