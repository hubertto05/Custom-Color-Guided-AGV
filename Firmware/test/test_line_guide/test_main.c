#include <math.h>
#include <string.h>
#include <unity.h>
#include "app/line_guide.h"
static line_guide_t guide;
static line_cfg_t cfg;
static line_guide_out_t out;
static uint32_t now;
static const float normal[5]={0.0f,.3f,1.0f,.3f,0.0f};
static const float widening[5]={.02f,.75f,.9f,.75f,.02f};
static const float split[5]={.9f,.85f,.05f,.9f,.95f};
void setUp(void){line_cfg_default(&cfg);cfg.order=1;line_guide_reset(&guide);now=0u;}
void tearDown(void){}
static line_meas_t measurement(const float n[5])
{
 line_meas_t m;memset(&m,0,sizeof(m));float wx=0.0f;bool dark=false;
 for(unsigned i=0u;i<5u;i++){
  m.norm[cfg.order<0?4u-i:i]=n[i];m.sum+=n[i];wx+=((float)i-2.0f)*14.0f*n[i];
  if(n[i]>m.peak)m.peak=n[i];
  bool d=n[i]>=cfg.cluster_thr;if(d&&!dark)m.clusters++;dark=d;
 }
 m.found=m.sum>=cfg.sum_min;m.wide=m.sum>=cfg.wide_sum;
 m.err_raw_mm=m.sum>0.0f?wx/m.sum:0.0f;m.err_full_mm=line_lut_apply(cfg.lut_true_mm,m.err_raw_mm);m.err_mm=m.err_full_mm;
 return m;
}
static void step(const float n[5],bool armed,line_mode_t choice)
{line_meas_t m=measurement(n);line_guide_step(&guide,&cfg,&m,armed,choice,now,&out);now+=10u;}
static void learn(line_mode_t choice){for(unsigned i=0u;i<6u;i++)step(normal,true,choice);}
static void enter_early(line_mode_t choice){learn(choice);for(unsigned i=0u;i<4u;i++)step(widening,true,choice);}
static void normal_does_not_select_branch(void)
{
 for(unsigned i=0u;i<100u;i++)step(normal,true,LINE_MODE_LEFT);
 TEST_ASSERT_EQUAL(LINE_GUIDE_LEARN,out.phase);TEST_ASSERT_FALSE(out.active);TEST_ASSERT_FALSE(out.early_split_hint);TEST_ASSERT_TRUE(out.valid);
 TEST_ASSERT_FLOAT_WITHIN(.01f,0.0f,out.error_mm);
}
static void each_color_selects_before_two_clusters(void)
{
 enter_early(LINE_MODE_LEFT);
 TEST_ASSERT_EQUAL(1,measurement(widening).clusters);TEST_ASSERT_EQUAL(LINE_GUIDE_EARLY,out.phase);
 TEST_ASSERT_TRUE(out.valid);TEST_ASSERT_TRUE(out.early_split_hint);TEST_ASSERT_EQUAL(LINE_GUIDE_METHOD_OUTER_EDGE,out.method);
 TEST_ASSERT_LESS_THAN_FLOAT(-3.0f,out.error_mm);
 line_guide_reset(&guide);now=0u;enter_early(LINE_MODE_RIGHT);
 TEST_ASSERT_EQUAL(LINE_GUIDE_EARLY,out.phase);TEST_ASSERT_GREATER_THAN_FLOAT(3.0f,out.error_mm);
}
static void reversed_raw_order_preserves_physical_choice(void)
{
 const float asymmetric[5]={.02f,.70f,.95f,.80f,.04f};
 learn(LINE_MODE_LEFT);for(unsigned i=0u;i<4u;i++)step(asymmetric,true,LINE_MODE_LEFT);
 float expected=out.error_mm;TEST_ASSERT_TRUE(out.active);
 cfg.order=-1;line_guide_reset(&guide);now=0u;
 learn(LINE_MODE_LEFT);for(unsigned i=0u;i<4u;i++)step(asymmetric,true,LINE_MODE_LEFT);
 TEST_ASSERT_FLOAT_WITHIN(.001f,expected,out.error_mm);TEST_ASSERT_LESS_THAN_FLOAT(-3.0f,out.error_mm);
}
static void widening_does_not_teach_a_wider_normal_line(void)
{
 learn(LINE_MODE_LEFT);float span=guide.normal_span_mm;unsigned samples=guide.normal_samples;
 for(unsigned i=0u;i<10u;i++)step(widening,true,LINE_MODE_LEFT);
 TEST_ASSERT_FLOAT_WITHIN(.0001f,span,guide.normal_span_mm);TEST_ASSERT_EQUAL(samples,guide.normal_samples);TEST_ASSERT_TRUE(guide.learn_frozen);
}
static void disarmed_station_and_short_patch_do_not_enter(void)
{
 for(unsigned i=0u;i<20u;i++)step(widening,false,LINE_MODE_LEFT);
 TEST_ASSERT_FALSE(out.active);TEST_ASSERT_FALSE(out.early_split_hint);
 learn(LINE_MODE_LEFT);step(widening,true,LINE_MODE_LEFT);step(widening,true,LINE_MODE_LEFT);step(normal,true,LINE_MODE_LEFT);
 TEST_ASSERT_EQUAL(LINE_GUIDE_LEARN,out.phase);TEST_ASSERT_FALSE(out.early_split_hint);
}
static void all_black_has_bounded_invalid_hold_then_brakes(void)
{
 const float black[5]={1,1,1,1,1};enter_early(LINE_MODE_LEFT);float last=out.error_mm;
 step(black,true,LINE_MODE_LEFT);TEST_ASSERT_FALSE(out.valid);TEST_ASSERT_TRUE(out.hold);TEST_ASSERT_FALSE(out.brake);
 TEST_ASSERT_EQUAL(LINE_GUIDE_METHOD_HOLD,out.method);TEST_ASSERT_FLOAT_WITHIN(.0001f,last,out.error_mm);
 now=guide.last_valid_ms+80u;step(black,true,LINE_MODE_LEFT);TEST_ASSERT_TRUE(out.hold);TEST_ASSERT_FALSE(out.brake);
 step(black,true,LINE_MODE_LEFT);TEST_ASSERT_FALSE(out.hold);TEST_ASSERT_TRUE(out.brake);TEST_ASSERT_FALSE(out.valid);
}
static void split_uses_visible_inner_edge_and_latches_choice(void)
{
 enter_early(LINE_MODE_LEFT);step(split,false,LINE_MODE_RIGHT);
 TEST_ASSERT_EQUAL(LINE_GUIDE_SPLIT,out.phase);TEST_ASSERT_EQUAL(LINE_MODE_LEFT,out.choice);
 TEST_ASSERT_TRUE(out.valid);TEST_ASSERT_EQUAL(LINE_GUIDE_METHOD_INNER_EDGE,out.method);
 TEST_ASSERT_FLOAT_WITHIN(.02f,-19.8333f,out.error_mm);
}
static void release_requires_centered_single_line_for_100ms(void)
{
 enter_early(LINE_MODE_LEFT);step(split,true,LINE_MODE_LEFT);
 now=guide.entered_ms+100u;
 for(unsigned i=0u;i<10u;i++)step(normal,true,LINE_MODE_LEFT);
 TEST_ASSERT_FALSE(out.aligned);step(normal,true,LINE_MODE_LEFT);
 TEST_ASSERT_TRUE(out.aligned);TEST_ASSERT_FALSE(out.active);TEST_ASSERT_EQUAL(LINE_GUIDE_ALIGNED,out.phase);
 step(widening,true,LINE_MODE_RIGHT);TEST_ASSERT_TRUE(out.aligned);TEST_ASSERT_FALSE(out.active);
}
static void alignment_timer_resets_on_another_offset(void)
{
 const float offset[5]={0,0,.1f,1.0f,.3f};enter_early(LINE_MODE_LEFT);step(split,true,LINE_MODE_LEFT);
 now=guide.entered_ms+100u;
 for(unsigned i=0u;i<8u;i++)step(normal,true,LINE_MODE_LEFT);
 step(offset,true,LINE_MODE_LEFT);TEST_ASSERT_FALSE(out.aligned);
 for(unsigned i=0u;i<10u;i++)step(normal,true,LINE_MODE_LEFT);
 TEST_ASSERT_FALSE(out.aligned);step(normal,true,LINE_MODE_LEFT);TEST_ASSERT_TRUE(out.aligned);
}
static void early_capture_can_finish_without_two_visible_clusters(void)
{
 enter_early(LINE_MODE_RIGHT);
 TEST_ASSERT_EQUAL(LINE_GUIDE_EARLY,out.phase);
 now=guide.entered_ms+100u;
 for(unsigned i=0u;i<11u;i++)step(normal,true,LINE_MODE_RIGHT);
 TEST_ASSERT_TRUE(out.aligned);TEST_ASSERT_EQUAL(LINE_GUIDE_ALIGNED,out.phase);
}
static void learned_asymmetric_edges_preserve_centroid_coordinates(void)
{
 const float asymmetric_normal[5]={0.0f,.7f,1.0f,.15f,0.0f};
 for(unsigned reversed=0u;reversed<2u;reversed++){
  for(unsigned right=0u;right<2u;right++){
   line_guide_reset(&guide);now=0u;cfg.order=reversed?-1:1;
   line_mode_t choice=right?LINE_MODE_RIGHT:LINE_MODE_LEFT;
   for(unsigned i=0u;i<6u;i++)step(asymmetric_normal,true,choice);
   TEST_ASSERT_FLOAT_WITHIN(.002f,-4.16216f,out.error_mm);
   TEST_ASSERT_FLOAT_WITHIN(.002f,18.83784f,guide.left_offset_mm);
   TEST_ASSERT_FLOAT_WITHIN(.002f,16.51510f,guide.right_offset_mm);
   for(unsigned i=0u;i<4u;i++)step(widening,true,choice);
   TEST_ASSERT_TRUE(out.active);TEST_ASSERT_TRUE(out.valid);
   TEST_ASSERT_FLOAT_WITHIN(.005f,right?7.07394f:-4.75120f,out.error_mm);
  }
 }
}
static void merged_low_contrast_width_cannot_fake_alignment(void)
{
 const float merged[5]={.1f,.45f,.65f,.45f,.1f};
 enter_early(LINE_MODE_LEFT);now=guide.entered_ms+100u;
 TEST_ASSERT_FALSE(measurement(merged).wide);
 for(unsigned i=0u;i<20u;i++)step(merged,true,LINE_MODE_LEFT);
 TEST_ASSERT_FALSE(out.aligned);TEST_ASSERT_TRUE(out.valid);
 TEST_ASSERT_EQUAL(LINE_GUIDE_METHOD_OUTER_EDGE,out.method);TEST_ASSERT_LESS_THAN_FLOAT(-3.0f,out.error_mm);
}
static void disappearance_cannot_switch_to_the_opposite_branch(void)
{
 const float other_branch[5]={0.0f,0.0f,.05f,.85f,.9f};
 enter_early(LINE_MODE_LEFT);step(split,true,LINE_MODE_LEFT);
 float selected=out.error_mm;TEST_ASSERT_LESS_THAN_FLOAT(-7.0f,selected);
 step(other_branch,true,LINE_MODE_LEFT);
 TEST_ASSERT_FALSE(out.valid);TEST_ASSERT_TRUE(out.hold);
 TEST_ASSERT_FLOAT_WITHIN(.001f,selected,out.error_mm);
 now=guide.last_valid_ms+90u;step(other_branch,true,LINE_MODE_LEFT);
 TEST_ASSERT_FALSE(out.valid);TEST_ASSERT_TRUE(out.brake);TEST_ASSERT_FALSE(out.aligned);
}
static void weak_or_unbracketed_centroid_does_not_teach_edges(void)
{
 const float low_contrast[5]={.249f,.260f,.240f,.249f,.249f};
 const float tails_outside[5]={0.0f,.6f,.249f,.249f,.249f};
 for(unsigned i=0u;i<10u;i++)step(low_contrast,true,LINE_MODE_LEFT);
 TEST_ASSERT_EQUAL(0,guide.normal_samples);TEST_ASSERT_TRUE(out.valid);TEST_ASSERT_EQUAL(LINE_GUIDE_METHOD_FULL,out.method);
 for(unsigned i=0u;i<10u;i++)step(tails_outside,true,LINE_MODE_LEFT);
 TEST_ASSERT_EQUAL(0,guide.normal_samples);TEST_ASSERT_TRUE(out.valid);
 learn(LINE_MODE_LEFT);unsigned count=guide.normal_samples;
 float width=guide.normal_span_mm,left=guide.left_offset_mm,right=guide.right_offset_mm;
 for(unsigned i=0u;i<10u;i++)step(low_contrast,true,LINE_MODE_LEFT);
 for(unsigned i=0u;i<10u;i++)step(tails_outside,true,LINE_MODE_LEFT);
 TEST_ASSERT_EQUAL(count,guide.normal_samples);TEST_ASSERT_FLOAT_WITHIN(.0001f,width,guide.normal_span_mm);
 TEST_ASSERT_FLOAT_WITHIN(.0001f,left,guide.left_offset_mm);TEST_ASSERT_FLOAT_WITHIN(.0001f,right,guide.right_offset_mm);
}
int main(void)
{
 UNITY_BEGIN();RUN_TEST(normal_does_not_select_branch);RUN_TEST(each_color_selects_before_two_clusters);
 RUN_TEST(reversed_raw_order_preserves_physical_choice);RUN_TEST(widening_does_not_teach_a_wider_normal_line);
 RUN_TEST(disarmed_station_and_short_patch_do_not_enter);RUN_TEST(all_black_has_bounded_invalid_hold_then_brakes);
 RUN_TEST(split_uses_visible_inner_edge_and_latches_choice);RUN_TEST(release_requires_centered_single_line_for_100ms);
 RUN_TEST(alignment_timer_resets_on_another_offset);RUN_TEST(early_capture_can_finish_without_two_visible_clusters);
 RUN_TEST(learned_asymmetric_edges_preserve_centroid_coordinates);
 RUN_TEST(merged_low_contrast_width_cannot_fake_alignment);
 RUN_TEST(disappearance_cannot_switch_to_the_opposite_branch);
 RUN_TEST(weak_or_unbracketed_centroid_does_not_teach_edges);return UNITY_END();
}
