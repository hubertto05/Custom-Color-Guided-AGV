#include <math.h>
#include <stddef.h>
#include <string.h>
#include <unity.h>
#include "app/app_params.h"
#include "app/app_params_legacy.h"
#include "app/command.h"
#include "app/control_loop.h"
#include "app/startup_policy.h"
#include "app/telemetry.h"
#include "bsp/bsp_flash.h"
#include "bsp/bsp_uart.h"
#include "bsp/sim/bsp_sim.h"
#include "drivers/motor_drv8871.h"
#include "drivers/tcs34725.h"
#include "fixture_v6.h"
#include "fixture_v7.h"

static app_params_t p;
static uint16_t enc;
static void good_calibration(app_params_t *params)
{
    for (unsigned i=0;i<5;i++) {
        params->line_cal.white[i]=(uint16_t)(3500u+i);
        params->line_cal.black[i]=(uint16_t)(600u+i);
    }
    params->color_cal.valid_mask=15u;
    params->color_cal.ref[COLOR_REF_DARK]=(tcs_rgbc_t){10,10,10,10};
    params->color_cal.ref[COLOR_REF_EMPTY]=(tcs_rgbc_t){110,43,43,43};
    params->color_cal.ref[COLOR_REF_RED]=(tcs_rgbc_t){510,410,60,40};
    params->color_cal.ref[COLOR_REF_BLUE]=(tcs_rgbc_t){510,40,60,410};
}
void setUp(void)
{
    bsp_sim_reset();
    params_defaults(&p);good_calibration(&p);
    p.telemetry_hz=0u;p.mission.load_settle_ms=0u;p.color_cfg.votes_required=3u;
    const uint16_t center[5]={3500,3501,602,3503,3504};
    bsp_sim_set_adc(center);
    bsp_sim_set_tcs(true,&p.color_cal.ref[COLOR_REF_EMPTY]);
    TEST_ASSERT_TRUE(tcs_init());
    TEST_ASSERT_TRUE(motor_init());
    TEST_ASSERT_TRUE(control_init(&p,true,bsp_time_ms()));
    telemetry_init(0u);command_init(&p,false);
    control_background();
    enc=0u;
    bsp_sim_advance_ms(10);control_tick_isr();control_step();
    TEST_ASSERT_TRUE(control_cal_ok());
}
void tearDown(void) {}
static void ticks(unsigned n,bool motion,bool background)
{
    while(n--) {
        bsp_sim_advance_ms(10u);
        if(motion) {enc=(uint16_t)(enc+19u);bsp_sim_set_enc(WHEEL_LEFT,enc);bsp_sim_set_enc(WHEEL_RIGHT,enc);}
        if(background)control_background();
        control_tick_isr();control_step();
    }
}
static void brake_outputs(void)
{
    for(unsigned i=0;i<BSP_PWM_CHANNELS;i++)TEST_ASSERT_EQUAL_UINT16(0u,bsp_sim_pwm((bsp_pwm_ch_t)i));
}
static void test_uart_stop_cancels_autostart_immediately(void)
{
    TEST_ASSERT_TRUE(control_arm_autostart(bsp_time_ms(),1000u));
    bsp_sim_uart_inject("STOP\n");command_poll();
    TEST_ASSERT_FALSE(control_autostart_pending());
    TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);
    brake_outputs();ticks(150,false,true);
    TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);
}
static void test_power_on_countdown_runs_without_uart(void)
{
    TEST_ASSERT_TRUE(startup_may_autostart(BSP_RESET_POWER_ON));
    TEST_ASSERT_FALSE(startup_may_autostart(BSP_RESET_WATCHDOG));
    TEST_ASSERT_FALSE(startup_may_autostart(BSP_RESET_SOFTWARE));
    TEST_ASSERT_FALSE(startup_may_autostart(BSP_RESET_PIN));
    TEST_ASSERT_TRUE(control_arm_autostart(bsp_time_ms(),1000u));
    ticks(99,true,true);
    TEST_ASSERT_EQUAL(MS_READY,control_mission()->state);
    ticks(1,true,true);
    TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
    TEST_ASSERT_FLOAT_WITHIN(.00001f,.3f,control_snapshot()->v_ref_mps);
}
static void test_stale_color_sample_is_not_counted_on_control_ticks(void)
{
    control_mission()->state=MS_CLASSIFY;
    bsp_sim_set_tcs(true,&p.color_cal.ref[COLOR_REF_RED]);
    ticks(4,false,false);
    control_background();
    ticks(20,false,false);
    TEST_ASSERT_EQUAL(MS_CLASSIFY,control_mission()->state);
    uint32_t errors,fresh;
    control_color_diag(&errors,&fresh);
    TEST_ASSERT_EQUAL_UINT32(2u,fresh);
    for(unsigned i=0;i<100;i++)control_background();
    /* One new conversion may be read at this later time; further calls at the
     * same timestamp are blocked by the nonblocking poll deadline. */
    control_color_diag(&errors,&fresh);
    TEST_ASSERT_EQUAL_UINT32(3u,fresh);
    ticks(1,false,false);
    TEST_ASSERT_EQUAL(MS_CLASSIFY,control_mission()->state);
    ticks(5,false,true);
    TEST_ASSERT_EQUAL(MS_TO_FORK,control_mission()->state);
}
static void test_tcs_disconnect_faults_and_stop_remains_responsive(void)
{
    TEST_ASSERT_TRUE(control_cmd_start());
    bsp_sim_set_tcs(false,NULL);
    ticks(30,true,true);
    TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);
    TEST_ASSERT_EQUAL(MERR_SENSOR,control_mission()->error);
    brake_outputs();
    bsp_sim_uart_inject("STOP\n");command_poll();
    TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);
    brake_outputs();
}
static void test_encoder_speed_uses_elapsed_ticks_and_overrun_brakes(void)
{
    TEST_ASSERT_TRUE(control_cmd_start());
    bsp_sim_advance_ms(10);bsp_sim_set_enc(WHEEL_LEFT,10);bsp_sim_set_enc(WHEEL_RIGHT,10);control_tick_isr();
    bsp_sim_advance_ms(10);bsp_sim_set_enc(WHEEL_LEFT,20);bsp_sim_set_enc(WHEEL_RIGHT,20);control_tick_isr();
    control_step();
    TEST_ASSERT_FLOAT_WITHIN(.001f,45.454545f,control_snapshot()->meas_rpm[0]);
    TEST_ASSERT_EQUAL_UINT32(20000u,control_snapshot()->dt_us);
    TEST_ASSERT_EQUAL_UINT32(1u,control_snapshot()->overruns);
    TEST_ASSERT_EQUAL(MERR_OVERRUN,control_mission()->error);brake_outputs();
}
static void test_stalled_encoder_faults(void)
{
    TEST_ASSERT_TRUE(control_cmd_start());ticks(80,false,true);
    TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);
    TEST_ASSERT_EQUAL(MERR_STALL,control_mission()->error);brake_outputs();
}
static void test_uart_tx_backpressure_does_not_prevent_stop(void)
{
    TEST_ASSERT_TRUE(control_cmd_start());ticks(1,true,true);
    static char fill[65000];memset(fill,'x',sizeof(fill));
    (void)bsp_uart_write(fill,sizeof(fill));
    bsp_sim_uart_inject("STOP\n");command_poll();
    TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brake_outputs();
    ticks(5,false,true);TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);
}
static void legacy_common_v5(app_params_v5_t *old)
{
    memset(old,0,sizeof(*old));old->magic=PARAM_MAGIC;old->version=5u;old->size=sizeof(*old);
    old->line_cal=p.line_cal;old->line_cfg=p.line_cfg;old->color_cal=p.color_cal;old->color_cfg=p.color_cfg;
    old->cpr[0]=1400;old->cpr[1]=1500;old->enc_sign[0]=-1;old->enc_sign[1]=1;
    old->motor_sign[0]=-1;old->motor_sign[1]=1;old->pwm_limit_pct=55.0f;
    old->telemetry_hz=5u;old->autostart=true;old->tcs_gain_x=4u;old->tcs_integ_steps=10u;
    old->pd_kp=99.0f;old->pd_kd=88.0f;old->pi_kp[0]=77.0f;old->pi_ki[1]=66.0f;
    old->mission.v_mode1_mps=0.1f;old->mission.pos_corr_enable=true;
    old->crc32=params_crc_bytes(old,offsetof(app_params_v5_t,crc32));
}
static void test_v5_flash_preserves_calibration_but_replaces_old_control(void)
{
    app_params_v5_t old;legacy_common_v5(&old);
    TEST_ASSERT_TRUE(bsp_flash_param_write(&old,sizeof(old)));
    app_params_t loaded;params_defaults(&loaded);TEST_ASSERT_TRUE(params_load(&loaded));
    TEST_ASSERT_EQUAL_MEMORY(&p.line_cal,&loaded.line_cal,sizeof(p.line_cal));
    TEST_ASSERT_EQUAL_MEMORY(&p.color_cal,&loaded.color_cal,sizeof(p.color_cal));
    TEST_ASSERT_EQUAL_FLOAT(1400.0f,loaded.cpr[0]);TEST_ASSERT_EQUAL(-1,loaded.enc_sign[0]);
    TEST_ASSERT_EQUAL(-1,loaded.motor_sign[0]);TEST_ASSERT_EQUAL_FLOAT(55.0f,loaded.pwm_limit_pct);
    TEST_ASSERT_FLOAT_WITHIN(.000001f,PD_KP_DEFAULT,loaded.pd_kp);
    TEST_ASSERT_FLOAT_WITHIN(.000001f,PD_KD_DEFAULT,loaded.pd_kd);
    TEST_ASSERT_FLOAT_WITHIN(.000001f,.355f,loaded.pi_kp[0]);
    TEST_ASSERT_FLOAT_WITHIN(.000001f,3.046f,loaded.pi_ki[1]);
    TEST_ASSERT_EQUAL(PARAM_VERSION,loaded.version);TEST_ASSERT_EQUAL_FLOAT(.3f,mission_run_speed(&loaded.mission));
}
static void test_v3_v4_flash_migrate_calibration(void)
{
    for(unsigned version=3u;version<=4u;version++) {
        app_params_v4_t old;memset(&old,0,sizeof(old));
        old.magic=PARAM_MAGIC;old.version=(uint16_t)version;old.size=sizeof(old);
        old.line_cal=p.line_cal;old.line_cfg=p.line_cfg;old.color_cal=p.color_cal;old.color_cfg=p.color_cfg;
        old.cpr[0]=1320;old.cpr[1]=1320;old.enc_sign[0]=1;old.enc_sign[1]=-1;
        old.motor_sign[0]=1;old.motor_sign[1]=-1;old.pwm_limit_pct=60;old.telemetry_hz=0;
        old.crc32=params_crc_bytes(&old,offsetof(app_params_v4_t,crc32));
        TEST_ASSERT_TRUE(bsp_flash_param_write(&old,sizeof(old)));
        app_params_t loaded;params_defaults(&loaded);TEST_ASSERT_TRUE(params_load(&loaded));
        TEST_ASSERT_EQUAL_MEMORY(&p.line_cal,&loaded.line_cal,sizeof(p.line_cal));
        TEST_ASSERT_EQUAL_MEMORY(&p.color_cal,&loaded.color_cal,sizeof(p.color_cal));
        TEST_ASSERT_EQUAL(-1,loaded.enc_sign[1]);TEST_ASSERT_EQUAL(PARAM_VERSION,loaded.version);
    }
}
static void test_crc_corruption_rejected_without_destroying_ram_calibration(void)
{
    app_params_v5_t old;legacy_common_v5(&old);old.line_cal.white[0]^=1u;
    TEST_ASSERT_TRUE(bsp_flash_param_write(&old,sizeof(old)));
    app_params_t before=p;TEST_ASSERT_FALSE(params_load(&p));
    TEST_ASSERT_EQUAL_MEMORY(&before,&p,sizeof(p));
}
static void test_nan_flash_scalar_is_defaulted_independently(void)
{
    app_params_v5_t old;legacy_common_v5(&old);old.cpr[0]=NAN;
    old.crc32=params_crc_bytes(&old,offsetof(app_params_v5_t,crc32));
    TEST_ASSERT_TRUE(bsp_flash_param_write(&old,sizeof(old)));
    app_params_t loaded;params_defaults(&loaded);TEST_ASSERT_TRUE(params_load(&loaded));
    TEST_ASSERT_EQUAL_FLOAT(ENCODER_CPR_DEFAULT,loaded.cpr[0]);
    TEST_ASSERT_EQUAL_MEMORY(&p.line_cal,&loaded.line_cal,sizeof(p.line_cal));
    TEST_ASSERT_FALSE(params_set(&loaded,params_find("pd_kp"),NAN));
    TEST_ASSERT_FALSE(params_set(&loaded,params_find("enc_sign_l"),0.0f));
    TEST_ASSERT_NULL(params_find("v_approach"));TEST_ASSERT_NULL(params_find("load_pos"));
}
static void test_start_requires_new_tcs_data_but_countdown_can_arm_before_first_sample(void)
{
    TEST_ASSERT_TRUE(control_init(&p,true,bsp_time_ms()));
    ticks(1,false,false);
    TEST_ASSERT_FALSE(control_cmd_start());
    TEST_ASSERT_TRUE(control_arm_autostart(bsp_time_ms(),1000u));
    TEST_ASSERT_TRUE(control_autostart_pending());
    ticks(100,true,true);
    TEST_ASSERT_EQUAL(MS_TO_LOAD,control_mission()->state);
}
static void test_get_all_is_deferred_and_stop_cancels_listing(void)
{
    bsp_sim_uart_clear();
    char get[]="GET";command_execute(get);
    for(size_t n=0;n<params_count()+2u;n++)command_poll();
    size_t count=0u;const char *cursor=bsp_sim_uart_output();
    while((cursor=strstr(cursor,"#P,"))!=NULL){count++;cursor+=3;}
    TEST_ASSERT_EQUAL_UINT32(params_count(),count);
    TEST_ASSERT_NOT_NULL(strstr(bsp_sim_uart_output(),"#OK GET"));
    bsp_sim_uart_clear();char second_get[]="GET";command_execute(second_get);
    command_poll();
    bsp_sim_uart_inject("STOP\n");command_poll();
    for(unsigned n=0;n<100;n++)command_poll();
    count=0u;cursor=bsp_sim_uart_output();
    while((cursor=strstr(cursor,"#P,"))!=NULL){count++;cursor+=3;}
    TEST_ASSERT_EQUAL_UINT32(1u,count);
    TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);
}
static void test_uart_rx_overflow_brakes_and_discards_corrupted_start(void)
{
    TEST_ASSERT_TRUE(control_cmd_start());
    char burst[800];memset(burst,'x',sizeof(burst)-1u);burst[sizeof(burst)-1u]=0;
    bsp_sim_uart_inject(burst);
    bsp_sim_uart_inject("\nRESET\nSTART\n");
    TEST_ASSERT_TRUE(bsp_uart_rx_overflows()>0u);
    for(unsigned n=0;n<20;n++)command_poll();
    TEST_ASSERT_EQUAL(MS_STOP,control_mission()->state);brake_outputs();
}
static void test_tcs_failure_aborts_color_calibration(void)
{
    TEST_ASSERT_TRUE(control_cmd_calibrate(CAL_COLOR_RED));
    bsp_sim_set_tcs(false,NULL);
    ticks(30,false,true);
    TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);
    TEST_ASSERT_EQUAL(MERR_SENSOR,control_mission()->error);
    control_notice_t notice;TEST_ASSERT_TRUE(control_pop_notice(&notice));
    TEST_ASSERT_EQUAL(CAL_COLOR_RED,notice.kind);TEST_ASSERT_FALSE(notice.ok);
    brake_outputs();
}
static void test_genuine_v6_fixture_keeps_all_saved_fields_without_flash_write(void)
{
    TEST_ASSERT_EQUAL_UINT32(sizeof(app_params_v6_t),sizeof(fixture_v6));
    TEST_ASSERT_TRUE(bsp_flash_param_write(fixture_v6,sizeof(fixture_v6)));
    uint8_t flash_before[PARAM_FLASH_PAGE_SIZE];
    memcpy(flash_before,bsp_flash_param_ptr(),sizeof(flash_before));
    app_params_t loaded;params_defaults(&loaded);
    TEST_ASSERT_TRUE(params_load(&loaded));
    TEST_ASSERT_EQUAL_UINT16(PARAM_VERSION,loaded.version);
    TEST_ASSERT_EQUAL_UINT16(sizeof(loaded),loaded.size);
    TEST_ASSERT_EQUAL_FLOAT(.300f,loaded.v_ref_mps);
    /* Independently produced v6 bytes contain distinct tuned/calibration values. */
    TEST_ASSERT_EQUAL_MEMORY(fixture_v6+8u,(const uint8_t *)&loaded+8u,
                             offsetof(app_params_v6_t,crc32)-8u);
    TEST_ASSERT_EQUAL_MEMORY(flash_before,bsp_flash_param_ptr(),sizeof(flash_before));
    TEST_ASSERT_EQUAL_UINT32(params_crc(&loaded),loaded.crc32);
    TEST_ASSERT_TRUE(line_cal_valid(&loaded.line_cal));
    TEST_ASSERT_TRUE(color_cal_valid(&loaded.color_cal));
    TEST_ASSERT_EQUAL_FLOAT(.25f,loaded.pd_kp);
    TEST_ASSERT_EQUAL_FLOAT(.005f,loaded.pd_kd);
    TEST_ASSERT_EQUAL_FLOAT(1321.5f,loaded.cpr[0]);
    TEST_ASSERT_EQUAL_FLOAT(1325.0f,loaded.cpr[1]);
    TEST_ASSERT_FALSE(loaded.autostart);
}
static void test_v6_upgrade_save_reload_preserves_calibration_and_manual_speed(void)
{
    TEST_ASSERT_TRUE(bsp_flash_param_write(fixture_v6,sizeof(fixture_v6)));
    app_params_t loaded;params_defaults(&loaded);TEST_ASSERT_TRUE(params_load(&loaded));
    TEST_ASSERT_TRUE(params_set(&loaded,params_find("v_ref"),.22f));
    TEST_ASSERT_TRUE(params_save(&loaded));
    app_params_t again;params_defaults(&again);TEST_ASSERT_TRUE(params_load(&again));
    TEST_ASSERT_EQUAL_FLOAT(.22f,again.v_ref_mps);
    TEST_ASSERT_EQUAL_MEMORY(&loaded,&again,sizeof(loaded));
    TEST_ASSERT_EQUAL_UINT16(PARAM_VERSION,((const app_params_t*)bsp_flash_param_ptr())->version);
}
static void test_v6_corrupt_crc_or_size_does_not_destroy_ram(void)
{
    for(unsigned fault=0;fault<2;fault++) {
        uint8_t bytes[sizeof(fixture_v6)];memcpy(bytes,fixture_v6,sizeof(bytes));
        if(fault==0)bytes[8]^=1u;else bytes[6]^=4u;
        TEST_ASSERT_TRUE(bsp_flash_param_write(bytes,sizeof(bytes)));
        app_params_t before=p;TEST_ASSERT_FALSE(params_load(&p));
        TEST_ASSERT_EQUAL_MEMORY(&before,&p,sizeof(p));
    }
}
static void test_vref_limits_and_nan_rejected(void)
{
    const param_desc_t *d=params_find("v_ref");TEST_ASSERT_NOT_NULL(d);
    TEST_ASSERT_TRUE(params_set(&p,d,.10f));TEST_ASSERT_TRUE(params_set(&p,d,.50f));
    TEST_ASSERT_FALSE(params_set(&p,d,.099f));TEST_ASSERT_FALSE(params_set(&p,d,.501f));
    TEST_ASSERT_FALSE(params_set(&p,d,NAN));TEST_ASSERT_FALSE(params_set(&p,d,INFINITY));
    TEST_ASSERT_EQUAL_FLOAT(.50f,p.v_ref_mps);
}
static void test_vref_uart_status_runtime_and_moving_rejection(void)
{
    char set[]="SET v_ref 0.22";command_execute(set);
    TEST_ASSERT_FLOAT_WITHIN(.000001f,.22f,p.v_ref_mps);
    char get[]="GET v_ref";command_execute(get);
    TEST_ASSERT_NOT_NULL(strstr(bsp_sim_uart_output(),"#P,v_ref,0.220000"));
    TEST_ASSERT_TRUE(control_cmd_start());ticks(2,true,true);
    TEST_ASSERT_FLOAT_WITHIN(.000001f,.22f,control_snapshot()->v_ref_mps);
    char other[]="SET v_ref 0.4";command_execute(other);
    TEST_ASSERT_FLOAT_WITHIN(.000001f,.22f,p.v_ref_mps);
    TEST_ASSERT_NOT_NULL(strstr(bsp_sim_uart_output(),"only while braked"));
    char status[]="STATUS";command_execute(status);
    TEST_ASSERT_NOT_NULL(strstr(bsp_sim_uart_output(),"v_task_mps=0.220"));
    control_cmd_stop();ticks(1,false,true);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,control_snapshot()->v_ref_mps);brake_outputs();
}
static void test_low_speed_large_line_error_keeps_forward_wheel_references(void)
{
    const float speeds[]={.10f,.15f,.20f,.30f,.50f};
    for(unsigned speed=0;speed<sizeof(speeds)/sizeof(speeds[0]);speed++) {
        for(unsigned side=0;side<2;side++) {
            setUp();p.v_ref_mps=speeds[speed];p.pd_omega_limit_rps=5.0f;control_apply_params();
            TEST_ASSERT_TRUE(control_cmd_start());
            uint16_t edge[5]={3500,3501,3502,3503,3504};edge[side?4:0]=(uint16_t)(600+(side?4:0));
            bsp_sim_set_adc(edge);ticks(3,false,true);
            const control_snapshot_t *s=control_snapshot();
            TEST_ASSERT_EQUAL(MS_TO_LOAD,s->state);
            TEST_ASSERT_FLOAT_WITHIN(.000001f,speeds[speed],s->v_ref_mps);
            TEST_ASSERT_TRUE(s->sp_rpm[0]>=0.0f);TEST_ASSERT_TRUE(s->sp_rpm[1]>=0.0f);
            const float mean_mps=(s->sp_rpm[0]+s->sp_rpm[1])*.5f*3.14159265358979323846f*.065f/60.0f;
            TEST_ASSERT_FLOAT_WITHIN(.00001f,speeds[speed],mean_mps);
            control_cmd_stop();ticks(1,false,true);brake_outputs();
        }
    }
}

static void test_genuine_v7_migration_keeps_speed_pi_calibration_and_adds_slew(void)
{
    TEST_ASSERT_EQUAL_UINT32(sizeof(app_params_v7_t),sizeof(fixture_v7));
    TEST_ASSERT_TRUE(bsp_flash_param_write(fixture_v7,sizeof(fixture_v7)));
    uint8_t before[PARAM_FLASH_PAGE_SIZE];memcpy(before,bsp_flash_param_ptr(),sizeof(before));
    app_params_t loaded;params_defaults(&loaded);TEST_ASSERT_TRUE(params_load(&loaded));
    TEST_ASSERT_EQUAL_MEMORY(fixture_v7+8,(const uint8_t*)&loaded+8,offsetof(app_params_v7_t,crc32)-8);
    TEST_ASSERT_EQUAL_MEMORY(before,bsp_flash_param_ptr(),sizeof(before));
    TEST_ASSERT_EQUAL_FLOAT(.22f,loaded.v_ref_mps);
    TEST_ASSERT_EQUAL_FLOAT(.005f,loaded.pd_kd);
    TEST_ASSERT_EQUAL_FLOAT(20.0f,loaded.pd_omega_slew_rps2);
    TEST_ASSERT_EQUAL_UINT16(8u,loaded.version);
    TEST_ASSERT_TRUE(params_save(&loaded));
    app_params_t again;params_defaults(&again);TEST_ASSERT_TRUE(params_load(&again));
    TEST_ASSERT_EQUAL_MEMORY(&loaded,&again,sizeof(again));
}
static void test_pd_slew_uart_limits_and_persistence(void)
{
    const param_desc_t *d=params_find("pd_omega_slew");TEST_ASSERT_NOT_NULL(d);
    TEST_ASSERT_TRUE(params_set(&p,d,0.0f));TEST_ASSERT_TRUE(params_set(&p,d,20.0f));
    TEST_ASSERT_FALSE(params_set(&p,d,-.1f));TEST_ASSERT_FALSE(params_set(&p,d,201.0f));
    TEST_ASSERT_FALSE(params_set(&p,d,NAN));TEST_ASSERT_TRUE(params_save(&p));
    app_params_t loaded;params_defaults(&loaded);TEST_ASSERT_TRUE(params_load(&loaded));
    TEST_ASSERT_EQUAL_FLOAT(20.0f,loaded.pd_omega_slew_rps2);
}
static void prepare_early_capture(void)
{
    control_mission()->state=MS_TO_FORK;control_mission()->color=CARGO_COLOR_RED;
    control_mission()->station_cleared=true;
    const uint16_t normal[5]={3500,2631,892,2633,3504};bsp_sim_set_adc(normal);ticks(20,true,true);
    const uint16_t broad[5]={3355,1181,747,1183,3359};bsp_sim_set_adc(broad);ticks(5,true,true);
}
static void test_runtime_early_target_is_observed_before_two_clusters_and_exits_centered(void)
{
    prepare_early_capture();const control_snapshot_t *s=control_snapshot();
    TEST_ASSERT_EQUAL(MS_BRANCH,s->state);TEST_ASSERT_TRUE(s->guide_valid);
    TEST_ASSERT_EQUAL(1,s->line_src);TEST_ASSERT_TRUE(fabsf(s->e_raw_mm)<.2f);
    TEST_ASSERT_TRUE(s->e_pd_mm < -3.0f);
    const uint16_t normal[5]={3500,2631,892,2633,3504};bsp_sim_set_adc(normal);ticks(30,true,true);
    TEST_ASSERT_EQUAL(MS_TO_END,control_mission()->state);
    TEST_ASSERT_TRUE(control_snapshot()->guide_valid);
    control_cmd_stop();ticks(1,false,true);brake_outputs();
}
static void test_runtime_unobserved_target_is_flagged_then_brakes(void)
{
    prepare_early_capture();
    const uint16_t black[5]={600,601,602,603,604};bsp_sim_set_adc(black);ticks(4,true,true);
    TEST_ASSERT_EQUAL(MS_BRANCH,control_mission()->state);
    TEST_ASSERT_FALSE(control_snapshot()->guide_valid);
    TEST_ASSERT_EQUAL(4,control_snapshot()->guide_method);
    TEST_ASSERT_EQUAL_UINT32(4u,control_snapshot()->run_guide_unknown_ticks);
    ticks(6,true,true);TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);
    TEST_ASSERT_EQUAL(MERR_LINE_LOST,control_mission()->error);brake_outputs();
}
static void test_100hz_error_peak_survives_stop_reset_and_status_until_new_start(void)
{
    TEST_ASSERT_TRUE(control_cmd_start());
    const uint16_t edge[5]={600,3501,3502,3503,3504};bsp_sim_set_adc(edge);ticks(1,true,true);
    const uint16_t center[5]={3500,3501,602,3503,3504};bsp_sim_set_adc(center);ticks(9,true,true);
    const control_snapshot_t *s=control_snapshot();
    TEST_ASSERT_EQUAL_UINT32(10u,s->run_control_ticks);
    TEST_ASSERT_EQUAL_UINT32(1u,s->run_e_ge3_ticks);
    TEST_ASSERT_FLOAT_WITHIN(.001f,28.0f,s->run_e_max_mm);
    TEST_ASSERT_EQUAL_UINT32(0u,s->run_guide_unknown_ticks);
    control_cmd_stop();ticks(2,false,true);TEST_ASSERT_TRUE(control_cmd_reset());ticks(2,false,true);
    control_apply_params();ticks(1,false,true);
    TEST_ASSERT_EQUAL_UINT32(10u,control_snapshot()->run_control_ticks);
    TEST_ASSERT_EQUAL_UINT32(1u,control_snapshot()->run_e_ge3_ticks);
    bsp_sim_uart_clear();char status[]="STATUS";command_execute(status);
    TEST_ASSERT_NOT_NULL(strstr(bsp_sim_uart_output(),"#PD_RUN ticks=10 e_max_mm=28.000000 ge3_ticks=1 unknown_ticks=0"));
    TEST_ASSERT_TRUE(control_cmd_start());
    TEST_ASSERT_EQUAL_UINT32(0u,control_snapshot()->run_control_ticks);
    TEST_ASSERT_EQUAL_FLOAT(0.0f,control_snapshot()->run_e_max_mm);
    ticks(1,true,true);TEST_ASSERT_EQUAL_UINT32(1u,control_snapshot()->run_control_ticks);
}
static void test_first_unobservable_target_abort_cannot_leave_false_clean_run(void)
{
    control_cmd_stop();
    control_mission()->state=MS_TO_FORK;control_mission()->color=CARGO_COLOR_RED;
    control_mission()->station_cleared=true;
    const uint16_t black[5]={600,601,602,603,604};bsp_sim_set_adc(black);ticks(1,true,true);
    TEST_ASSERT_EQUAL(MS_ERROR,control_mission()->state);
    TEST_ASSERT_EQUAL(MERR_LINE_LOST,control_mission()->error);
    TEST_ASSERT_EQUAL_UINT32(1u,control_snapshot()->run_control_ticks);
    TEST_ASSERT_EQUAL_UINT32(1u,control_snapshot()->run_guide_unknown_ticks);brake_outputs();
}
static void test_lost_line_counts_unknown_but_intentional_white_end_does_not(void)
{
    TEST_ASSERT_TRUE(control_cmd_start());
    const uint16_t white[5]={3500,3501,3502,3503,3504};bsp_sim_set_adc(white);ticks(1,true,true);
    TEST_ASSERT_EQUAL_UINT32(1u,control_snapshot()->run_control_ticks);
    TEST_ASSERT_EQUAL_UINT32(1u,control_snapshot()->run_guide_unknown_ticks);
    control_cmd_stop();const uint16_t center[5]={3500,3501,602,3503,3504};
    bsp_sim_set_adc(center);ticks(1,false,true);TEST_ASSERT_TRUE(control_cmd_reset());
    TEST_ASSERT_TRUE(control_cmd_start());control_mission()->state=MS_TO_END;
    bsp_sim_set_adc(white);ticks(3,true,true);
    TEST_ASSERT_EQUAL(MS_DONE,control_mission()->state);
    TEST_ASSERT_EQUAL_UINT32(0u,control_snapshot()->run_control_ticks);
    TEST_ASSERT_EQUAL_UINT32(0u,control_snapshot()->run_guide_unknown_ticks);brake_outputs();
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_uart_stop_cancels_autostart_immediately);
    RUN_TEST(test_power_on_countdown_runs_without_uart);
    RUN_TEST(test_stale_color_sample_is_not_counted_on_control_ticks);
    RUN_TEST(test_tcs_disconnect_faults_and_stop_remains_responsive);
    RUN_TEST(test_encoder_speed_uses_elapsed_ticks_and_overrun_brakes);
    RUN_TEST(test_stalled_encoder_faults);
    RUN_TEST(test_uart_tx_backpressure_does_not_prevent_stop);
    RUN_TEST(test_v5_flash_preserves_calibration_but_replaces_old_control);
    RUN_TEST(test_v3_v4_flash_migrate_calibration);
    RUN_TEST(test_crc_corruption_rejected_without_destroying_ram_calibration);
    RUN_TEST(test_nan_flash_scalar_is_defaulted_independently);
    RUN_TEST(test_start_requires_new_tcs_data_but_countdown_can_arm_before_first_sample);
    RUN_TEST(test_get_all_is_deferred_and_stop_cancels_listing);
    RUN_TEST(test_uart_rx_overflow_brakes_and_discards_corrupted_start);
    RUN_TEST(test_tcs_failure_aborts_color_calibration);
    RUN_TEST(test_genuine_v6_fixture_keeps_all_saved_fields_without_flash_write);
    RUN_TEST(test_v6_upgrade_save_reload_preserves_calibration_and_manual_speed);
    RUN_TEST(test_v6_corrupt_crc_or_size_does_not_destroy_ram);
    RUN_TEST(test_vref_limits_and_nan_rejected);
    RUN_TEST(test_vref_uart_status_runtime_and_moving_rejection);
    RUN_TEST(test_low_speed_large_line_error_keeps_forward_wheel_references);
    RUN_TEST(test_genuine_v7_migration_keeps_speed_pi_calibration_and_adds_slew);
    RUN_TEST(test_pd_slew_uart_limits_and_persistence);
    RUN_TEST(test_runtime_early_target_is_observed_before_two_clusters_and_exits_centered);
    RUN_TEST(test_runtime_unobserved_target_is_flagged_then_brakes);
    RUN_TEST(test_100hz_error_peak_survives_stop_reset_and_status_until_new_start);
    RUN_TEST(test_first_unobservable_target_abort_cannot_leave_false_clean_run);
    RUN_TEST(test_lost_line_counts_unknown_but_intentional_white_end_does_not);
    return UNITY_END();
}
