/**
 * PI speed loop vs. the identified plants of Bao_cao_PI.pdf.
 *   G_R = 25.94/(s+7.701), Kp=1.947, Ki=14.971
 *   G_L = -23.82/(s+7.555) raw (sign handled by the direction flag), Kp=2.120, Ki=16.013
 * Report target (continuous PI, 100 rpm step): overshoot ~0 %, ts(2 %) ~0.078 s.
 */
#include <math.h>
#include <stdio.h>
#include <unity.h>

#include "app/app_config.h"
#include "control/pi_speed.h"
#include "estimation/wheel_kf.h"

#define TS 0.01f
#define STEPS 200
#define SP 100.0f

typedef struct {
    float k;
    float a;
} plant_t;

typedef struct {
    float overshoot_pct;
    float ts_s;
    float final_rpm;
} step_metrics_t;

static const plant_t k_right = {PLANT_RIGHT_K, PLANT_RIGHT_A};
static const plant_t k_left = {PLANT_LEFT_K, PLANT_LEFT_A};

void setUp(void) {}
void tearDown(void) {}

/* Exact ZOH simulation of K/(s+a). w is the wheel speed in the robot-forward
 * sense, measured by a correctly signed encoder. raw_sign = -1 models the left
 * motor's negative raw gain; dir_sign is the firmware motor direction flag. */
static step_metrics_t run_step(plant_t p, float kp, float ki, float limit, pi_aw_mode_t aw,
                               float raw_sign, float dir_sign, float dist_pct)
{
    pi_speed_cfg_t cfg = {kp, ki, TS, limit, aw};
    pi_speed_t pi;
    pi_speed_init(&pi, &cfg);
    const float phi = expf(-p.a * TS);
    const float gam = p.k * (1.0f - phi) / p.a;
    float w = 0.0f;
    float y[STEPS + 1];
    for (int k = 0; k < STEPS; ++k) {
        y[k] = w;
        const float u = pi_speed_step(&pi, SP, w);
        w = (phi * w) + (gam * ((raw_sign * dir_sign * u) + dist_pct));
    }
    y[STEPS] = w;

    step_metrics_t m = {0.0f, 0.0f, y[STEPS]};
    float peak = 0.0f;
    for (int k = 0; k <= STEPS; ++k) {
        peak = fmaxf(peak, y[k]);
    }
    m.overshoot_pct = fmaxf(0.0f, (peak - SP) / SP * 100.0f);
    for (int k = STEPS; k >= 0; --k) {
        if (fabsf(y[k] - SP) > 0.02f * SP) {
            m.ts_s = (float)(k + 1) * TS;
            break;
        }
    }
    return m;
}

static void report(const char *name, step_metrics_t m)
{
    char msg[128];
    snprintf(msg, sizeof(msg), "%s: overshoot %.2f %%, ts(2%%) %.3f s, final %.2f rpm", name,
             (double)m.overshoot_pct, (double)m.ts_s, (double)m.final_rpm);
    TEST_MESSAGE(msg);
}

/* Linear case (no saturation): reproduces the report design. */
static void test_right_linear_matches_report(void)
{
    const step_metrics_t m =
        run_step(k_right, PI_RIGHT_KP, PI_RIGHT_KI, 1e6f, PI_AW_CONDITIONAL, 1.0f, 1.0f, 0.0f);
    report("R linear", m);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(0.5f, m.overshoot_pct);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(0.08f, m.ts_s);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, SP, m.final_rpm);
}

static void test_left_linear_matches_report_with_sign(void)
{
    /* Raw left plant is -23.82/(s+7.555): with direction flag -1 the loop is
     * normal negative feedback and tracks +100 rpm. */
    const step_metrics_t m =
        run_step(k_left, PI_LEFT_KP, PI_LEFT_KI, 1e6f, PI_AW_CONDITIONAL, -1.0f, -1.0f, 0.0f);
    report("L linear (raw -K, dir -1)", m);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(0.5f, m.overshoot_pct);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(0.08f, m.ts_s);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, SP, m.final_rpm);
}

static void test_left_wrong_sign_diverges(void)
{
    /* Same plant without the direction flag = positive feedback: must not track. */
    const step_metrics_t m =
        run_step(k_left, PI_LEFT_KP, PI_LEFT_KI, 60.0f, PI_AW_CONDITIONAL, -1.0f, 1.0f, 0.0f);
    TEST_ASSERT_TRUE(fabsf(m.final_rpm - SP) > 50.0f);
}

static void test_saturated_conditional_and_backcalc(void)
{
    /* With the 60 %PWM safety clamp the first error (100 rpm * Kp = 195 %)
     * saturates: compare the two anti-windup schemes. */
    const step_metrics_t c =
        run_step(k_right, PI_RIGHT_KP, PI_RIGHT_KI, 60.0f, PI_AW_CONDITIONAL, 1.0f, 1.0f, 0.0f);
    const step_metrics_t b =
        run_step(k_right, PI_RIGHT_KP, PI_RIGHT_KI, 60.0f, PI_AW_BACKCALC, 1.0f, 1.0f, 0.0f);
    report("R clamp60 conditional", c);
    report("R clamp60 backcalc Kt=Ki/Kp", b);
    const step_metrics_t cl =
        run_step(k_left, PI_LEFT_KP, PI_LEFT_KI, 60.0f, PI_AW_CONDITIONAL, 1.0f, 1.0f, 0.0f);
    const step_metrics_t bl =
        run_step(k_left, PI_LEFT_KP, PI_LEFT_KI, 60.0f, PI_AW_BACKCALC, 1.0f, 1.0f, 0.0f);
    report("L clamp60 conditional", cl);
    report("L clamp60 backcalc Kt=Ki/Kp", bl);
    /* Both must be windup-free (no large overshoot) and reach the set-point. */
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(1.0f, c.overshoot_pct);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(1.0f, b.overshoot_pct);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, SP, c.final_rpm);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, SP, b.final_rpm);
    /* Back-calculation settles faster under saturation (evidence for README). */
    TEST_ASSERT_TRUE(b.ts_s < c.ts_s);
}

static void test_rejects_input_disturbance(void)
{
    /* -8 %PWM input disturbance (dead zone / payload): zero steady-state error. */
    const step_metrics_t m =
        run_step(k_right, PI_RIGHT_KP, PI_RIGHT_KI, 60.0f, PI_AW_CONDITIONAL, 1.0f, 1.0f, -8.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, SP, m.final_rpm);
}

static void test_output_clamped_and_integrator_bounded(void)
{
    pi_speed_cfg_t cfg = {PI_RIGHT_KP, PI_RIGHT_KI, TS, 60.0f, PI_AW_CONDITIONAL};
    pi_speed_t pi;
    pi_speed_init(&pi, &cfg);
    for (int k = 0; k < 1000; ++k) {
        const float u = pi_speed_step(&pi, 300.0f, 0.0f); /* stalled wheel */
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.0f, u);
    }
    TEST_ASSERT_TRUE(pi.saturated);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.0f, fabsf(pi.integ_pct));
    /* Error reverses: output must leave saturation immediately (no windup). */
    const float u = pi_speed_step(&pi, 0.0f, 50.0f);
    TEST_ASSERT_TRUE(u < 0.0f + 60.0f);
    TEST_ASSERT_TRUE(u < 0.0f);
}

/* Realistic loop: 1320 CPR quantised encoder -> (KF) -> PI. Returns PWM
 * step RMS and writes the mean speed error. */
static float quantised_loop(bool use_kf, float *mean_err_out)
{
    const plant_t p = k_right;
    const float phi = expf(-p.a * TS);
    const float gam = p.k * (1.0f - phi) / p.a;
    pi_speed_cfg_t pc = {PI_RIGHT_KP, PI_RIGHT_KI, TS, MOTOR_PWM_LIMIT_DEFAULT_PCT,
                         (PI_ANTIWINDUP_BACKCALC != 0) ? PI_AW_BACKCALC : PI_AW_CONDITIONAL};
    pi_speed_t pi;
    pi_speed_init(&pi, &pc);
    wheel_kf_cfg_t kc = {p.k, p.a, TS, WKF_Q_SPEED_RPM2, WKF_Q_DIST_PCT2, WKF_R_EXTRA_RPM2,
                         ENCODER_CPR_DEFAULT, WKF_DIST_LIMIT_PCT};
    wheel_kf_t kf;
    wheel_kf_init(&kf, &kc);

    const float rpm_per_count = 60.0f / (ENCODER_CPR_DEFAULT * TS);
    const float sp = 88.1f; /* 0.3 m/s */
    float w = 0.0f;
    float pos_counts = 0.0f;
    int32_t last_counts = 0;
    float u = 0.0f;
    float sum_err = 0.0f;
    float sum_du2 = 0.0f;
    float u_prev = 0.0f;
    int n = 0;
    for (int k = 0; k < 300; ++k) {
        const float w_next = (phi * w) + (gam * u);
        pos_counts += 0.5f * (w + w_next) * TS / 60.0f * ENCODER_CPR_DEFAULT;
        w = w_next;
        const int32_t counts = (int32_t)floorf(pos_counts);
        const float meas = (float)(counts - last_counts) * rpm_per_count;
        last_counts = counts;
        const float est = wheel_kf_step(&kf, u, meas);
        u = pi_speed_step(&pi, sp, use_kf ? est : meas);
        if (k >= 100) {
            sum_err += w - sp;
            sum_du2 += (u - u_prev) * (u - u_prev);
            n++;
        }
        u_prev = u;
    }
    *mean_err_out = sum_err / (float)n;
    return sqrtf(sum_du2 / (float)n);
}

static void test_loop_with_quantised_encoder_and_kf(void)
{
    float err_raw = 0.0f;
    float err_kf = 0.0f;
    const float du_raw = quantised_loop(false, &err_raw);
    const float du_kf = quantised_loop(true, &err_kf);
    char msg[160];
    snprintf(msg, sizeof(msg),
             "@88 rpm, 1320 CPR: PWM step rms raw %.2f %% -> KF %.2f %%, mean err raw %.2f / KF %.2f rpm",
             (double)du_raw, (double)du_kf, (double)err_raw, (double)err_kf);
    TEST_MESSAGE(msg);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, err_kf);
    /* The KF must at least halve the actuator chatter caused by quantisation. */
    TEST_ASSERT_LESS_THAN_FLOAT(0.5f * du_raw, du_kf);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_right_linear_matches_report);
    RUN_TEST(test_left_linear_matches_report_with_sign);
    RUN_TEST(test_left_wrong_sign_diverges);
    RUN_TEST(test_saturated_conditional_and_backcalc);
    RUN_TEST(test_rejects_input_disturbance);
    RUN_TEST(test_output_clamped_and_integrator_bounded);
    RUN_TEST(test_loop_with_quantised_encoder_and_kf);
    return UNITY_END();
}
