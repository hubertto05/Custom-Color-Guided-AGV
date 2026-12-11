/* Synthetic Y smoke test. Optical shape and motor model are assumptions.
 * This is NOT a replay or physical proof of 3 mm accuracy. */
#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include "app/line_guide.h"
#include "control/pd_line.h"
#include "control/pi_speed.h"
#define PI 3.14159265358979323846
#define DT .01
static float candidate_kp=.25f,candidate_kd=.008f,candidate_tau=.05f,candidate_slew=20.f;
static double noise_mm=0;
static int scenario_profile=0;
static double optical_sigma=.0025,optical_gain=1;
static double optical(double d){return fmin(1.,optical_gain*.95*.5*(1+erf((.012-fabs(d))/(sqrt(2.)*optical_sigma))));}
static double ray_distance(double x,double y,double angle)
{
 double c=cos(angle),s=sin(angle),along=x*c+y*s;
 return along<0?hypot(x,y):fabs(-x*s+y*c);
}
static double track_norm(double x,double y,double angle)
{
 if(scenario_profile==1)return optical(x<0?fabs(y):fabs(hypot(x,y-.5)-.5));
 if(scenario_profile>=2)return optical(fabs(y));
 double trunk=x<=0?fabs(y):hypot(x,y);
 double d=fmin(trunk,fmin(ray_distance(x,y,angle),ray_distance(x,y,-angle)));
 return optical(d);
}
static void run(double angle_deg,bool left,int order,bool optimized)
{
 line_cfg_t cfg;line_cfg_default(&cfg);cfg.order=(int8_t)order;
 line_cal_t cal;for(unsigned i=0;i<5;i++){cal.white[i]=4000;cal.black[i]=0;}
 line_guide_t guide;line_guide_reset(&guide);line_guide_out_t go={0};
 pd_line_cfg_t pc={.kp_rps_per_mm=optimized?candidate_kp:.25f,.kd_rps_per_mmps=optimized?candidate_kd:.005f,.d_tau_s=optimized?candidate_tau:.03f,.ts_s=.01f,
   .omega_limit_rps=2.222222f,.d_filter=true,.omega_slew_rps2=optimized?candidate_slew:0.f};
 pd_line_t pd;pd_line_init(&pd,&pc);pi_speed_t pi[2];
 const double plant_k[2]={23.82,25.94},plant_a[2]={7.555,7.701},cpr[2]={1321.5,1325.};
 const float kp[2]={.355f,.320f},ki[2]={3.317f,3.046f};
 for(unsigned w=0;w<2;w++){pi_speed_cfg_t c={kp[w],ki[w],.01f,60.f,PI_AW_CONDITIONAL};pi_speed_init(&pi[w],&c);}
 double rpm[2]={0},counts[2]={0};long previous[2]={0};
 double x=-.3,y=0,heading=0,max_error=0,max_estimate=0,max_omega_step=0,last_omega=0;
 unsigned held=0,observed=0,over3=0,n=0;bool fault=false,was_active=false,early=false,captured=false;
 unsigned split_count=0,merge_count=0;bool old_branch=false,old_done=false;
 line_mode_t old_mode=LINE_MODE_FULL;
 double first_early_x=999;
 const double angle=angle_deg*PI/180;
 for(n=0;n<800;n++){
  optical_sigma=scenario_profile==3&&n>=50&&n<80?.004:.0025;
  optical_gain=scenario_profile==3&&n>=50&&n<80?1.4:1.;
  double sx=x+.068*cos(heading),sy=y+.068*sin(heading);
  uint16_t raw[5];for(unsigned k=0;k<5;k++){
   unsigned logical=order<0?4-k:k;
   double lateral=((int)logical-2)*.014;
   double apparent=noise_mm*.001*sin(2*PI*8*n*DT);
   double px=sx+lateral*sin(heading)-apparent*sin(heading),py=sy-lateral*cos(heading)+apparent*cos(heading);
   raw[k]=(uint16_t)lround(4000*(1-track_norm(px,py,angle)));
  }
  line_meas_t m;line_process(raw,&cal,&cfg,LINE_MODE_FULL,NULL,&m);
  if(optimized)line_guide_step(&guide,&cfg,&m,true,left?LINE_MODE_LEFT:LINE_MODE_RIGHT,n*10,&go);
  else {
   bool state_changed=false;line_mode_t mode=LINE_MODE_FULL;
   if(!old_done){
    if(!old_branch){
     if(m.clusters>=2){split_count++;mode=left?LINE_MODE_LEFT:LINE_MODE_RIGHT;}
     else split_count=0;
     if(split_count>=3){old_branch=true;state_changed=true;}
    } else {
     mode=left?LINE_MODE_LEFT:LINE_MODE_RIGHT;
     if(m.clusters==1&&!m.wide)merge_count++;else merge_count=0;
     if(merge_count>=5){old_done=true;old_branch=false;state_changed=true;mode=LINE_MODE_FULL;}
    }
   }
   line_meas_t selected;line_process(raw,&cal,&cfg,mode,NULL,&selected);
   memset(&go,0,sizeof(go));go.valid=selected.found&&!selected.ambiguous;
   go.error_mm=selected.err_mm;go.active=mode!=LINE_MODE_FULL;go.aligned=old_done;
   go.brake=!go.valid;
   if(mode!=old_mode||state_changed)pd_line_reset(&pd);
   old_mode=mode;
  }
  if(go.active&&!early){early=true;first_early_x=x;}
  if(go.aligned)captured=true;
  if(go.brake){fault=true;break;}
  held+=go.hold;observed+=go.valid;
  if(optimized&&go.active&&!was_active)pd_line_reseed(&pd,go.error_mm);
  was_active=go.active;
  double omega=pd_line_step(&pd,go.error_mm);
  if(fabs(omega-last_omega)>max_omega_step)max_omega_step=fabs(omega-last_omega);
  last_omega=omega;
  double wheel_ref[2]={(.3-.09*omega)*60/(PI*.065),(.3+.09*omega)*60/(PI*.065)};
  for(unsigned w=0;w<2;w++){
   long count=(long)floor(counts[w]);double measured=(count-previous[w])*60/(cpr[w]*DT);previous[w]=count;
   double u=pi_speed_step(&pi[w],(float)wheel_ref[w],(float)measured);
   double phi=exp(-plant_a[w]*DT),next=phi*rpm[w]+plant_k[w]*(1-phi)/plant_a[w]*u;
   counts[w]+=.5*(rpm[w]+next)*DT*cpr[w]/60;rpm[w]=next;
  }
  double vl=rpm[0]*PI*.065/60,vr=rpm[1]*PI*.065/60;
  x+=(vl+vr)/2*cos(heading)*DT;y+=(vl+vr)/2*sin(heading)*DT;heading+=(vr-vl)/.180*DT;
  double true_error=(scenario_profile==1?(sx<0?sy:hypot(sx,sy-.5)-.5):scenario_profile>=2?sy:
      sx<0?sy:(cos(angle)*sy+(left?-1:1)*sin(angle)*sx))*1000;
  if(fabs(true_error)>max_error)max_error=fabs(true_error);
  if(fabs(go.error_mm)>max_estimate)max_estimate=fabs(go.error_mm);
  over3+=fabs(true_error)>=3;
  if(x>(scenario_profile==1?.32:.8))break;
 }
 printf("%s,%.0f,%s,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%u,%u,%u,%u,%.4f\n",optimized?"candidate":"v7_baseline",angle_deg,left?"LEFT":"RIGHT",order,
  fault,early,captured,x,y,first_early_x,max_error,max_estimate,held,observed,over3,n,max_omega_step);
}
int main(int argc,char **argv)
{
 if(argc>=6){candidate_kp=(float)atof(argv[1]);candidate_kd=(float)atof(argv[2]);candidate_tau=(float)atof(argv[3]);candidate_slew=(float)atof(argv[4]);noise_mm=atof(argv[5]);}
 if(argc>=7)scenario_profile=atoi(argv[6]);
 puts("algorithm,angle_deg,choice,order,fault,early,captured,final_x,final_y,first_early_x,true_error_max_mm,target_est_max_mm,hold_ticks,observed_ticks,over3_ticks,steps,max_omega_step");
 const double angles[]={10,15};
 for(unsigned model=argc>=6?1:0;model<2;model++)for(unsigned a=0;a<2;a++)for(unsigned l=0;l<2;l++)for(unsigned o=0;o<2;o++)run(angles[a],l!=0,o?1:-1,model!=0);
 return 0;
}
