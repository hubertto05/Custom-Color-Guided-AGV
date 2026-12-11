/* Frozen Flash layouts. v3/v4/v5 keep calibration/hardware only; v6 keeps all fields. */
#ifndef APP_PARAMS_LEGACY_H
#define APP_PARAMS_LEGACY_H
#include <stdbool.h>
#include <stdint.h>
#include "app/color_classifier.h"
#include "drivers/line_sensor.h"
#include "common/agv_types.h"
typedef struct {
 float v_cruise_mps,v_approach_mps,v_recovery_mps,v_survey_mps;
 float load_win_min_m,load_win_max_m;uint8_t load_debounce_ticks;
 uint32_t load_settle_ms,classify_timeout_ms,recovery_ms;
 float fork_win_min_m,fork_win_max_m,end_red_m,end_blue_m,end_window_m,end_slowdown_m;
 float end_peak_thr,end_detect_offset_m,load_stop_offset_m,pos_tol_m,pos_corr_max_m;
 bool pos_corr_enable;uint32_t pos_corr_timeout_ms;
} mission_cfg_v4_t;
typedef struct {
 uint32_t magic;uint16_t version,size;
 line_cal_t line_cal;line_cfg_t line_cfg;color_cal_t color_cal;color_cfg_t color_cfg;
 float cpr[WHEEL_COUNT];int8_t enc_sign[WHEEL_COUNT],motor_sign[WHEEL_COUNT];
 float pwm_limit_pct,pd_kp,pd_kd,pd_u_limit_mps,pd_ff_gain;
 float wkf_q_speed_rpm2,wkf_q_dist_pct2,wkf_r_extra_rpm2;
 float lekf_sigma_meas_mm,lekf_sigma_d_mm,lekf_sigma_psi_mrad,lekf_sigma_kappa;
 mission_cfg_v4_t mission;uint8_t telemetry_hz;bool autostart;
 uint8_t tcs_gain_x,tcs_integ_steps;uint32_t crc32;
} app_params_v4_t;
typedef struct {
 float v_cruise_mps,v_approach_mps,v_recovery_mps,v_survey_mps;
 float load_win_min_m,load_win_max_m;uint8_t load_debounce_ticks;
 uint32_t load_settle_ms,classify_timeout_ms,recovery_ms;
 float fork_win_min_m,fork_win_max_m,end_red_m,end_blue_m,end_window_m,slow_margin_m;
 float end_peak_thr,end_detect_offset_m,load_stop_offset_m,pos_tol_m,pos_corr_max_m;
 bool pos_corr_enable;uint32_t pos_corr_timeout_ms;uint8_t run_mode;
 float v_mode1_mps,v_fast_mps,load_pos_m;
} mission_cfg_v5_t;
typedef struct {
 uint32_t magic;uint16_t version,size;
 line_cal_t line_cal;line_cfg_t line_cfg;color_cal_t color_cal;color_cfg_t color_cfg;
 float cpr[WHEEL_COUNT];int8_t enc_sign[WHEEL_COUNT],motor_sign[WHEEL_COUNT];
 float pwm_limit_pct,pd_kp,pd_kd,pd_u_limit_mps,pd_ff_gain;
 float pi_kp[WHEEL_COUNT],pi_ki[WHEEL_COUNT],pd_design_v_mps;bool pi_manual,pd_manual;
 float wkf_q_speed_rpm2,wkf_q_dist_pct2,wkf_r_extra_rpm2;
 float lekf_sigma_meas_mm,lekf_sigma_d_mm,lekf_sigma_psi_mrad,lekf_sigma_kappa;
 mission_cfg_v5_t mission;uint8_t telemetry_hz;bool autostart;
 uint8_t tcs_gain_x,tcs_integ_steps;uint32_t crc32;
} app_params_v5_t;

/* Exact mission and parameter storage used by Flash format v6. Keep this
 * independent of mission_cfg_t so future runtime fields cannot alter it. */
typedef struct {
 uint8_t load_debounce_ticks,clear_debounce_ticks,fork_debounce_ticks,end_debounce_ticks;
 uint32_t load_settle_ms,line_loss_ms,run_timeout_ms;
 bool red_left,end_on_white;
} mission_cfg_v6_t;

typedef struct {
 uint32_t magic;uint16_t version,size;
 line_cal_t line_cal;line_cfg_t line_cfg;color_cal_t color_cal;color_cfg_t color_cfg;
 float cpr[WHEEL_COUNT];int8_t enc_sign[WHEEL_COUNT],motor_sign[WHEEL_COUNT];
 float pwm_limit_pct,pd_kp,pd_kd,pd_omega_limit_rps,pd_d_tau_s;bool pd_d_filter;
 float pi_kp[WHEEL_COUNT],pi_ki[WHEEL_COUNT];
 mission_cfg_v6_t mission;uint8_t telemetry_hz;bool autostart;
 uint8_t tcs_gain_x,tcs_integ_steps;uint32_t crc32;
} app_params_v6_t;
typedef struct {
 uint32_t magic;uint16_t version,size;
 line_cal_t line_cal;line_cfg_t line_cfg;color_cal_t color_cal;color_cfg_t color_cfg;
 float cpr[WHEEL_COUNT];int8_t enc_sign[WHEEL_COUNT],motor_sign[WHEEL_COUNT];
 float pwm_limit_pct,pd_kp,pd_kd,pd_omega_limit_rps,pd_d_tau_s;bool pd_d_filter;
 float pi_kp[WHEEL_COUNT],pi_ki[WHEEL_COUNT];
 mission_cfg_v6_t mission;uint8_t telemetry_hz;bool autostart;
 uint8_t tcs_gain_x,tcs_integ_steps;float v_ref_mps;uint32_t crc32;
} app_params_v7_t;
#endif
