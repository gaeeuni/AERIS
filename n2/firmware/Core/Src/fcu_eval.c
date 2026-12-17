/* Pure C historical controller-equivalence core. Offline simulator data only.
 * No persistent recording, command dispatcher, or actuator output. */
#include "fcu_eval.h"
#include "fcu_math.h"
#include "fcu_landing15l.h"
#include <string.h>
#include <stdlib.h>
_Static_assert(sizeof(double)==8 && DBL_MANT_DIG==53 && DBL_MAX_EXP==1024,"binary64 required");
enum Index {latitude_deg,longitude_deg,plane_alt_ft,indicated_alt_ft,pitch_deg_sdk,bank_deg_sdk,true_heading_deg,ias_kt,groundspeed_kt,vertical_speed_ft_s,on_ground,agl_ft,mag_heading_deg,tas_kt,aileron_input_sdk,elevator_input_sdk,rudder_input_sdk,left_rad,right_rad,elevator_rad,rudder_rad,throttle_pct,elevator_trim_rad,flaps_index,rpm,ap_master,sim_s,sim_rate,rate_x_sdk,rate_y_sdk,rate_z_sdk,alpha_rad,beta_rad,parking_brake,combustion,wind_x_kt,wind_y_kt,wind_z_kt,weight_lb,cg_fraction,vel_x_fps,vel_y_fps,vel_z_fps,rel_x_fps,rel_y_fps,rel_z_fps,brake_left_pct,brake_right_pct,nosewheel_rad,manifold_inhg,mixture_pct,prop_thrust_lb,flap_left_rad,flap_right_rad,flap_speed_exceeded,flap_damage_speed,ambient_wind_direction_deg,ambient_wind_speed_kt};
typedef enum{THROTTLE,PARK,LEFT,RIGHT,RUDDER,AILERON,ELEVATOR,PAUSE,FLAP1,FLAP2,FLAP3} Event;
static const double PI=3.14159265358979323846;
typedef struct {unsigned seq;int step,nav_phase,approach_stage,rudder,aileron,elevator,throttle;double pitch,bank;bool available;} Diagnostic;
typedef struct {
 bool opened,bad,quit,valid,active,pause_ack;
 int pause,running,step;
 unsigned seq;
 const char *reason;
 unsigned failure_seq,initial_gate_seq,capture_seq,level_gate_seq,crosswind_gate_seq,downwind_gate_seq,abeam_gate_seq,base_gate_seq,course_gate_seq,configured_gate_seq,approach_gate_seq,final_gate_seq,lower_gate_seq,touchdown_seq,stop_seq;
 bool rollout,approach_mode;
 int flap_request,flap_previous;
 double host_ms,v[58],base[58];
} App;
static App a;
static FcuLiveOutput *live_out;
static uint32_t live_stage;
static double live_started,live_since,live_stable,live_last_sim,live_last_host;
static bool live_failed, live_ground_straight, live_ground_return;
static void fail(const char *why){if(!a.reason){a.reason=why;a.failure_seq=a.seq;}a.bad=true;}
static const char *common_failure(void){
  if(!a.opened)return "active gate: simulator not open";
  if(a.quit)return "active gate: simulator quit";
  if(!a.valid)return "active gate: invalid or stale observation";
  if(a.pause!=0)return "active gate: simulator pause state";
  if(a.running==0)return "active gate: simulator stopped";
  if(a.v[combustion]==0)return "active gate: engine combustion";
  if(a.v[ap_master]!=0)return "active gate: autopilot enabled";
  if(!(fabs(a.v[sim_rate]-1)<.001))return "active gate: simulation rate";
  if(!(fabs(a.v[weight_lb]-2199)<=10))return "active gate: weight";
  if(!(fabs(a.v[cg_fraction]-.211)<=.005))return "active gate: center of gravity";
  if(!(a.v[mixture_pct]>=99&&a.v[mixture_pct]<=100.1))return "active gate: mixture";
  if(!a.approach_mode&&a.v[flaps_index]!=0)return "active gate: flaps";
  if(a.approach_mode){
   if(a.v[flaps_index]!=a.flap_request&&a.v[flaps_index]!=a.flap_previous)return "approach: unexpected flap index";
   if(a.v[flap_speed_exceeded]!=0||a.v[flap_damage_speed]!=0)return "approach: flap overspeed/damage";
   if(a.v[flaps_index]>=2&&a.v[ias_kt]>85.)return "approach: configured overspeed";
  }
  return NULL;
}
static double app_cross(void){double h=a.base[true_heading_deg]*PI/180,n=(a.v[latitude_deg]-a.base[latitude_deg])*111195.,e=remainder(a.v[longitude_deg]-a.base[longitude_deg],360.)*111195.*cos(a.base[latitude_deg]*PI/180);return e*cos(h)-n*sin(h);}
static double app_along(void){double h=a.base[true_heading_deg]*PI/180,n=(a.v[latitude_deg]-a.base[latitude_deg])*111195.,e=remainder(a.v[longitude_deg]-a.base[longitude_deg],360.)*111195.*cos(a.base[latitude_deg]*PI/180);return e*sin(h)+n*cos(h);}
static double app_height(void){return a.v[plane_alt_ft]-a.base[plane_alt_ft];}
static bool check_command(Event ev,int raw){
 if(!a.opened||a.quit)return false;
 if(ev!=PAUSE){if(!a.active||a.bad){fail("command inhibit");return false;}const char *why=common_failure();if(why){fail(why);return false;}}
 if((ev==PAUSE&&raw!=1)||(ev==THROTTLE&&(raw<0||raw>16383))||(ev==PARK&&(raw!=0||a.step!=1))||((ev==LEFT||ev==RIGHT)&&!((raw==-16383&&a.step==1)||(a.rollout&&a.step==8&&a.v[on_ground]!=0&&raw>=-16383&&raw<=8192)))||((ev==RUDDER||ev==AILERON||ev==ELEVATOR)&&abs(raw)>8192)){fail("event range");return false;}
 if(ev>=FLAP1&&(raw!=0||!a.approach_mode||a.step!=8||a.flap_request!=(int)ev-(int)FLAP1+1||a.v[ias_kt]<65.||a.v[ias_kt]>83.||fabs(a.v[bank_deg_sdk])>5.||a.v[agl_ft]<350.)){fail("approach: flap command inhibit");return false;}
 if(ev==THROTTLE&&raw>0&&(a.v[parking_brake]!=0||a.v[brake_left_pct]>2||a.v[brake_right_pct]>2)){fail("brakes not released");return false;}
 if(live_out){
   if(ev==PAUSE || live_out->mask&(1u<<(unsigned)ev)){fail("live event duplicate or pause");return false;}
   unsigned count=0;for(unsigned i=0;i<11;i++)if(live_out->mask&(1u<<i))count++;
   if(count<8)live_out->order_lo|=((uint32_t)ev+1u)<<(4u*count);
   else live_out->order_hi|=((uint32_t)ev+1u)<<(4u*(count-8u));
   live_out->mask|=1u<<(unsigned)ev;live_out->raw[ev]=raw;
 }
 return true; // intents only: no event is dispatched here
}
static int axis(double x){return (int)(lround(16384.*clamp_d(x,-.5,.5)));}
typedef struct {
 Diagnostic diag; bool completed;
 double prev_sim;
 double prev_pitch;
 double prev_bank;
 double prev_head;
 double dp;
 double db;
 double dh;
 bool lifted;
 int stable;
 double airborne_since;
 double speed_trim_deg;
 bool extended;
 bool capture;
 double last_ias;
 double ias_rate;
 double blend;
 double power_blend;
 double vs_trim;
 double power_trim;
 double power_cmd;
 double level_since;
 double last_level_sim;
 double last_power_match;
 int prev_power;
 int nav_phase;
 double nav_ref;
 double nav_cross;
 double nav_along;
 double nav_since;
 double nav_stable_since;
 double nav_last_sim;
 double nav_rate;
 double nav_bank_ff;
 double downwind_cross;
 double abeam_stable_since;
 double abeam_last_sim;
 double track_prev_cross;
 double track_prev_along;
 double track_vc;
 double track_va;
 bool track_valid;
 double track_course;
 double track_error;
 double track_drift;
 double track_offset;
 double track_ref;
 unsigned drift_warning_mask;
 unsigned departure_warning_mask;
 double departure_drift;
 double departure_offset;
 double downwind_floor;
 unsigned downwind_energy_warning;
 double downwind_pitch_bias;
 double base_course_goal;
 double base_heading_goal;
 double base_line_error;
 double course_goal;
 double course_heading_goal;
 r102_Ref ar;
 r102_Path path;
 double approach_since;
 double flap_since;
 double approach_stable;
 double approach_last;
 double descent_origin;
 double progress;
 double path_error;
 double slope;
 int confirmed_flap;
 r102_Pt runway_pos;
 double runway_course;
 double final_stable;
 double final_last;
 double lower_stable;
 double lower_last;
 unsigned lower_state;
 r108_Landing land;
 r117_Roundout roundout;
 unsigned gate_warn;
 unsigned land_warn;
 double ground_since;
 double stop_since;
 double first_contact;
 int prev_brake;
 double brake_since;
 int approach_stage;
 unsigned approach_warning_mask;
 int prev_raw[3];
 double last_match[3];
} Replay;
static Replay s;

static bool build_approach(r102_Pt start, double tas, double alt, bool surveyed)
{
 if(!path_build(&s.path,start,tas,alt))return false;
 path_add(&s.path,(r102_Pt){0.,3500.});
 if(s.path.overflow)return false;
 if(surveyed)landing15l_align_path(&s.path);
 return true;
}
/* r128: one read-only trace of the current historical comparison.
 * Single owner: FCU replay worker. No history or command output. */
static uint32_t trace_source, state_trace[8];
static bool phase_pair_ok(int nav,int stage)
{
    if(nav==8) return stage>=1 && stage<=3;
    return nav>=0 && nav<=5 && stage==0;
}
static void init_replay(void){
 memset(&s,0,sizeof s);
s.prev_sim=a.v[sim_s];
s.prev_pitch=-a.v[pitch_deg_sdk];
s.prev_bank=a.v[bank_deg_sdk];
s.prev_head=a.v[true_heading_deg];
s.dp=0;
s.db=0;
s.dh=0;
s.lifted=false;
s.stable=0;
s.airborne_since=-1;
s.speed_trim_deg=0.;
s.extended=false;
s.capture=false;
s.last_ias=a.v[ias_kt];
s.ias_rate=0.;
s.blend=0.;
s.power_blend=0.;
s.vs_trim=0.;
s.power_trim=0.;
s.power_cmd=1.;
s.level_since=-1.;
s.last_level_sim=-1.;
s.last_power_match=a.host_ms;
s.prev_power=16383;
s.nav_phase=0;
s.nav_ref=0.;
s.nav_cross=0.;
s.nav_along=0.;
s.nav_since=-1.;
s.nav_stable_since=-1.;
s.nav_last_sim=-1.;
s.nav_rate=0.;
s.nav_bank_ff=0.;
s.downwind_cross=0.;
s.abeam_stable_since=-1.;
s.abeam_last_sim=-1.;
s.track_prev_cross=app_cross();
s.track_prev_along=app_along();
s.track_vc=0.;
s.track_va=0.;
s.track_valid=false;
s.track_course=0.;
s.track_error=0.;
s.track_drift=0.;
s.track_offset=0.;
s.track_ref=0.;
s.drift_warning_mask=0;
s.departure_warning_mask=0;
s.departure_drift=0.;
s.departure_offset=0.;
s.downwind_floor=.60;
s.downwind_energy_warning=0;
s.downwind_pitch_bias=0.;
s.base_course_goal=0.;
s.base_heading_goal=0.;
s.base_line_error=0.;
s.course_goal=0.;
s.course_heading_goal=0.;
s.approach_since=-1.;
s.flap_since=-1.;
s.approach_stable=-1.;
s.approach_last=-1.;
s.descent_origin=0.;
s.progress=0.;
s.path_error=0.;
s.slope=0.;
s.confirmed_flap=0;
s.runway_course=0.;
s.final_stable=-1.;
s.final_last=-1.;
s.lower_stable=-1.;
s.lower_last=-1.;
s.lower_state=0;
s.gate_warn=0;
s.land_warn=0;
s.ground_since=-1.;
s.stop_since=-1.;
s.first_contact=-1.;
s.prev_brake=-16383;
s.brake_since=-1.;
s.approach_stage=0;
s.approach_warning_mask=0;
s.prev_raw[0]=0;
s.prev_raw[1]=0;
s.prev_raw[2]=0;
s.last_match[0]=a.host_ms;
s.last_match[1]=a.host_ms;
s.last_match[2]=a.host_ms;
 s.ar.power=.60;s.ar.speed=80.;s.ar.alt=1500.;s.ar.bias_hold=true;s.path.start_alt=1500.;
}
 static bool update(double elapsed_s) {
   s.diag=(Diagnostic){0};
   if(a.bad || s.completed)return false;
   const char *why=common_failure();if(why){fail(why);return false;}
   if(!isfinite(elapsed_s)||elapsed_s<0||elapsed_s>=800){fail("replay deadline or time");return false;}
  double *v=a.v;double t=elapsed_s,pitch=-v[pitch_deg_sdk],bank=v[bank_deg_sdk],heading=remainder(v[true_heading_deg]-a.base[true_heading_deg],360.),ias=v[ias_kt];
  double dt=v[sim_s]-s.prev_sim;bool fresh_step=dt>.001&&dt<.2;
  const double departure_heading=heading;
  if(fresh_step){
     const double vc=(app_cross()-s.track_prev_cross)/dt, va=(app_along()-s.track_prev_along)/dt;
     const double k=dt/(.7+dt);
     if(s.track_valid){s.track_vc+=k*(vc-s.track_vc);s.track_va+=k*(va-s.track_va);}
     else{s.track_vc=vc;s.track_va=va;s.track_valid=true;}
     s.track_prev_cross=app_cross();s.track_prev_along=app_along();
     if(hypot(s.track_vc,s.track_va)>5.)s.track_course=atan2(s.track_vc,s.track_va)*180./PI;
   }else if(dt>=.2){s.track_valid=false;s.track_prev_cross=app_cross();s.track_prev_along=app_along();}
   if(s.nav_phase&&s.nav_phase<=4&&fresh_step){
    const double goal=s.nav_phase<=2?-90.:-180.;
    // PC-only diagnostic turn reference: ramp toward a nominal standard rate,
    // then decelerate before the reference reaches the target heading.
    const double remaining=max_d(0.,s.nav_ref-goal);
    const double requested=min_d(3.,sqrt(2.*1.5*remaining));
    s.nav_rate+=clamp_d(requested-s.nav_rate,-1.5*dt,1.5*dt);
    s.nav_ref=max_d(goal,s.nav_ref-s.nav_rate*dt);
    if(s.nav_ref<=goal)s.nav_rate=0.;
  }
  if(s.nav_phase==5){
     // Simulator-only line s.capture experiment. Desired line comes from the
     // acquired downwind gate; the target is a geometric line, not a prescribed
     // bank or timed turn sequence. No verified runway threshold is assumed.
     s.track_error=app_cross()-s.downwind_cross;
     if(fresh_step&&s.track_valid&&hypot(s.track_vc,s.track_va)>5.){
       s.track_drift=remainder(s.track_course-departure_heading,360.);
       const TrackReference94 ref=track_reference94(s.track_error,s.track_drift,s.track_ref,dt);
       s.track_offset=ref.intercept_deg;s.track_ref=ref.offset_deg;
     }
     s.nav_ref=-180.+s.track_ref;s.nav_rate=0.;
   }
   s.runway_pos=r102_position(v[latitude_deg],v[longitude_deg]);
   /* Only live landing guidance uses the survey. Hard pavement containment
    * and every along-runway station still use the inherited geometry. */
   const bool surveyed_landing=live_out!=NULL&&s.nav_phase==8;
   const double landing_heading=surveyed_landing?landing15l_heading:r102_heading;
   const double landing_cross=surveyed_landing?
       s.runway_pos.x-landing15l_center_x(s.runway_pos.y):s.runway_pos.x;
   s.runway_course=r102_angle(s.track_course+a.base[true_heading_deg]-landing_heading);
   if(s.nav_phase==8&&fresh_step&&s.track_valid&&hypot(s.track_vc,s.track_va)>5.){
     s.progress=path_project(&s.path,s.runway_pos,s.progress);
     const r102_Pt nearest=path_at(&s.path,s.progress), target=path_at(&s.path,s.progress+220.);
     s.path_error=r102_distance(s.runway_pos,nearest);
     s.course_goal=atan2(target.x-s.runway_pos.x,target.y-s.runway_pos.y)*180./PI;
     // Compare measured ground track to measured true heading, both in runway frame.
     const double drift=r102_angle(s.track_course-departure_heading);
     s.course_heading_goal=r102_angle(s.course_goal+r102_heading-a.base[true_heading_deg]-clamp_d(drift,-12.,12.));
     const double rem=r102_angle(s.nav_ref-s.course_heading_goal);
     const double request=copysign(min_d(3.,sqrt(3.*fabs(rem))),rem);
     s.nav_rate+=clamp_d(request-s.nav_rate,-1.5*dt,1.5*dt);
     double inc=s.nav_rate*dt;
     if(inc*rem>0&&fabs(inc)>fabs(rem)){inc=rem;s.nav_rate=inc/dt;}
     s.nav_ref-=inc;
     s.approach_stage=s.progress<s.path.first_turn?1:(s.progress<s.path.final?2:3);
   }
   if(s.nav_phase==8&&s.land.phase>=3){
     s.nav_ref=r102_angle(landing_heading-a.base[true_heading_deg]);s.nav_rate=0.;
   }
   // Departure only: measured ground course minus body heading, no weather preset input.
   if(!s.nav_phase && s.lifted && v[on_ground]==0){
     if(fresh_step&&s.track_valid&&hypot(s.track_vc,s.track_va)>5.){
       s.departure_drift=remainder(s.track_course-departure_heading,360.);
       s.departure_offset=r110_drift_reference(s.departure_drift,s.departure_offset,dt);
     }
     heading=remainder(departure_heading-s.departure_offset,360.);
   }
   if(s.nav_phase)heading=remainder(departure_heading-s.nav_ref,360.);
  if(fresh_step){s.ias_rate=.85*s.ias_rate+.15*(ias-s.last_ias)/dt;s.last_ias=ias;s.dp=.6*s.dp+.4*(pitch-s.prev_pitch)/dt;s.db=.6*s.db+.4*(bank-s.prev_bank)/dt;s.dh=.6*s.dh+.4*remainder(v[true_heading_deg]-s.prev_head,360.)/dt;s.prev_sim=v[sim_s];s.prev_pitch=pitch;s.prev_bank=bank;s.prev_head=v[true_heading_deg];}
  const bool ground=v[on_ground]!=0;
  const double runway_height=v[plane_alt_ft]-r102_elevation;
  if(s.nav_phase==8){
   const unsigned prior=s.land.phase;
   if(ground && s.lifted){
    if(!r108_on_pavement(s.runway_pos.x,s.runway_pos.y)||prior<1){fail("landing: unexpected/off-runway contact");return false;}
    if(!a.touchdown_seq){a.touchdown_seq=a.seq;s.first_contact=v[sim_s];(void)0;}
    if(prior!=3){s.ground_since=v[sim_s];s.stop_since=-1.;}
    s.land.phase=3;
   }else if(prior==3){
    if(s.prev_brake!=-16383){fail("landing: airborne after braking");return false;}
    s.ground_since=-1.;s.stop_since=-1.;s.land.phase=2;(void)0;
   }else if(prior==0 && s.approach_stage==3 && r108_roundout_allowed(s.runway_pos.x,s.runway_pos.y,runway_height,v[agl_ft],r102_angle(v[true_heading_deg]-r102_heading),bank,ias,s.confirmed_flap,s.ar.low)){
    s.land.phase=1;s.land.pitch=s.ar.pitch;s.land.power=s.ar.power;
   }else if(prior==1&&runway_height<=16.&&v[agl_ft]<=20.)s.land.phase=2;
   if(prior!=s.land.phase)(void)0;
   a.rollout=s.land.phase==3&&ground;
   if(a.rollout){s.nav_ref=r102_angle(landing_heading-a.base[true_heading_deg]);s.nav_rate=0.;heading=r102_angle(v[true_heading_deg]-landing_heading);}
  }
  if(v[parking_brake]!=0){fail("candidate simulator envelope exceeded: parking brake");return false;}
  if(!a.rollout&&(v[brake_left_pct]>2||v[brake_right_pct]>2)){fail("candidate simulator envelope exceeded: wheel brakes");return false;}
  if(fabs(v[elevator_trim_rad]-a.base[elevator_trim_rad])>.01){fail("candidate simulator envelope exceeded: trim change");return false;}
  if(fabs(heading)>12){fail("candidate simulator envelope exceeded: heading");return false;}
  if(fabs(bank)>20){fail("candidate simulator envelope exceeded: bank");return false;}
  if(pitch>18||pitch< -8){fail("candidate simulator envelope exceeded: pitch");return false;}
  if(!s.nav_phase){
   const r110_Lateral lateral=r110_lateral_check(app_cross(),ground,s.extended);
   if(lateral.warning!=s.departure_warning_mask){
     (void)0;s.departure_warning_mask=lateral.warning;
   }
   if(lateral.hard){fail(ground?"departure: ground lateral containment":"departure: airborne lateral containment");return false;}
   if(app_along()>(s.extended?10000.:2600.)||app_along()< -5){fail("candidate simulator envelope exceeded: along track");return false;}
  }else{
   if(hypot(app_cross()-s.nav_cross,app_along()-s.nav_along)>(s.nav_phase==8?12000.:8000.)){fail("navigation trial displacement limit");return false;}
   if(s.nav_phase<=5&&v[sim_s]-s.nav_since>250.){fail("navigation trial deadline");return false;}
   if(s.nav_phase==8&&(s.path_error>600.||s.runway_pos.x< -3000.||s.runway_pos.x>600.||s.runway_pos.y< -5100.||s.runway_pos.y>(s.approach_stage==3?3500.:300.))){fail("integrated approach containment");return false;}
    if(s.nav_phase==8&&r117_deadline_exceeded(v[sim_s],s.approach_since,s.first_contact,a.rollout)){fail(a.rollout?"landing: rollout deadline":"integrated approach deadline");return false;}
   // Qualification gates are diagnostic; containment and actual flight faults remain hard.
   if(s.nav_phase==8){
    if(!ground&&v[vertical_speed_ft_s]<-12.){fail("integrated approach: descent rate limit");return false;}
    if(s.approach_stage<3&&(v[plane_alt_ft]<300.||v[agl_ft]<275.)){fail("approach: premature descent");return false;}
    if(s.approach_stage==3&&!ground){
     if(s.runway_pos.y< -350.&&v[agl_ft]<100.){fail("landing: premature low clearance");return false;}
     if(s.runway_pos.y<0.&&(runway_height<15.||v[agl_ft]<15.)){fail("landing: low before runway");return false;}
     if(s.land.phase==0&&s.runway_pos.y>=0.&&(runway_height<20.||v[agl_ft]<15.)){fail("landing: roundout not acquired");return false;}
     if(s.runway_pos.y>1500.){fail("landing: airborne beyond trial touchdown region");return false;}
    }
    if(s.land.phase&&(!r108_on_pavement(s.runway_pos.x,s.runway_pos.y)||fabs(r102_angle(v[true_heading_deg]-r102_heading))>10.||fabs(bank)>10.||pitch>12.)){fail("landing: runway containment or attitude");return false;}
   }

  }
  if(!s.nav_phase&&t>200.&&!(live_ground_straight&&s.capture)){fail("r90 altitude capture deadline");return false;}
  if(ias<0||ias>100){fail("candidate simulator envelope exceeded: IAS");return false;}
  if(v[groundspeed_kt]>110){fail("candidate simulator envelope exceeded: ground speed");return false;}
  if((!s.extended&&app_height()>450)||(s.extended&&v[plane_alt_ft]>1600.)){fail("candidate simulator envelope exceeded: height ceiling");return false;}
  if(!s.extended&&t>75){fail("r86 initial gate deadline");return false;}
  if(s.extended&&s.land.phase==0&&ias<65.){fail("extended experiment: low IAS");return false;}
  if(t>2&&!s.capture&&v[throttle_pct]<97){fail("candidate simulator envelope exceeded: climb throttle below 97 percent");return false;}
   if(t>2&&s.nav_phase<8&&v[rpm]<1800){fail("candidate simulator envelope exceeded: engine RPM below 1800");return false;}
   if(s.nav_phase==8&&v[rpm]<(a.rollout?400.:600.)){fail("approach/rollout engine RPM below idle envelope");return false;}
  if(!s.lifted&&v[on_ground]==0&&app_height()>3){s.lifted=true;a.step=4;s.airborne_since=v[sim_s];}
  if(s.lifted&&s.land.phase==0&&(v[on_ground]!=0||app_height()<2)){fail("unexpected ground recontact");return false;}
  if(s.lifted&&!ground&&v[sim_s]-s.airborne_since>3&&ias<55&&(s.land.phase==0||runway_height>12.)){fail("airborne low airspeed");return false;}
  if(s.nav_phase<8&&s.lifted&&v[sim_s]-s.airborne_since>5&&v[vertical_speed_ft_s]<(s.capture?-4.:-2.)){fail("unexpected descent");return false;}
  if(!s.lifted&&t>40){fail("liftoff not reached");return false;}
  if(!s.lifted&&ias>=55)a.step=3;
  // r85: avoid lowering the experimental rotation target at the first airborne transition.
  double pitch_target=a.step==2?0.0:(s.lifted?max_d(7.,clamp_d(6.+.25*(ias-75.),2.,10.)):7.);
  // r86 PC-only simulator trial: bounded, slow IAS feedback correction after
  // the proven initial transition. Keep the original target below 50 ft.
  // No change to inner-loop gains, axis limits, endpoint or abort limits.
  if(s.lifted&&app_height()>=50.&&dt>.001&&dt<.2){
    s.speed_trim_deg=clamp_d(s.speed_trim_deg+.04*(ias-80.)*dt,0.,4.);
  }
  if(s.lifted&&app_height()>=50.)pitch_target=clamp_d(pitch_target+s.speed_trim_deg,7.,14.);
  // r87: extend only after the unchanged initial gate. This is a provisional
  // MSFS-specific s.capture experiment, not a portable flight controller.
  double alt_error=1500.-v[plane_alt_ft],vs_target=0.; bool energy_limited=false;
   double downwind_extra_relax_rate=0.;
    double downwind_vs_extra_ft_s=0.;
  if(s.extended&&s.nav_phase<8){
   a.step=s.nav_phase?(s.nav_phase<=2?7:8):(s.capture?6:5);
   if(!s.capture&&alt_error<=150.){s.capture=true;a.step=6;a.capture_seq=a.seq;}
   if(s.capture){
    // Experimental independent transition schedules. Preserve full climb power
    // until within 100 ft of the simulated altitude target.
    s.blend=max_d(s.blend,clamp_d((150.-alt_error)/125.,0.,1.));
    s.power_blend=max_d(s.power_blend,clamp_d((100.-alt_error)/75.,0.,1.));
    const r116_VerticalTarget vertical=r116_vertical_target(alt_error,ias,ias+2.*min_d(s.ias_rate,0.),
                                                 v[vertical_speed_ft_s],s.nav_phase==5);
     vs_target=vertical.target;
     downwind_vs_extra_ft_s=vertical.extra;
    double vs_error=vs_target-v[vertical_speed_ft_s];
    if(fresh_step){s.vs_trim=clamp_d(s.vs_trim+.025*vs_error*dt,-3.,3.);
      if(s.power_blend>0.)s.power_trim=clamp_d(s.power_trim+.003*(80.-ias)*dt,-.15,.25);
    }
    // Near-level climb02 ended with approximately 8.3 deg commanded pitch,
    // not 3 deg. Use a provisional 8 deg offset for this MSFS-only trial.
    double capture_pitch=clamp_d(8.+.30*vs_target+.22*vs_error+s.vs_trim,-2.,14.);
    pitch_target=(1.-s.blend)*pitch_target+s.blend*capture_pitch;
    // r90: simulator-only trial floor, based on observed climb03 RPM margin.
     // Keep the existing 1800 RPM abort; do not treat transient data as a qualified power map.
     // r112: retain the original floor through the accepted climb/turn gates.
      // Downwind only, adjust the floor using measured altitude, airspeed and RPM.
      if(s.nav_phase==5&&fresh_step){
        const r115_Floor floor_update=r115_floor(s.downwind_floor,ias,v[rpm],alt_error,v[vertical_speed_ft_s],dt);
         s.downwind_floor=floor_update.value;
         downwind_extra_relax_rate=floor_update.extra_rate;
        const unsigned warning=r111_quality_warning(alt_error,ias);
        if(warning!=s.downwind_energy_warning){
          (void)0;
          if(a.bad)return false;
          s.downwind_energy_warning=warning;
        }
      }
      const double floor=s.nav_phase==5?s.downwind_floor:.60;
      double desired_power=(1.-s.power_blend)+s.power_blend*clamp_d(.66+.014*(80.-ias)+s.power_trim,floor,1.);
    if(fresh_step)s.power_cmd+=clamp_d(desired_power-s.power_cmd,-.06*dt,.12*dt);
   }
   // Only in the new extension: diagnose and limit a high pitch request when
   // indicated speed is low or trending lower. Do not silently waive an abort.
   const double predicted_ias=ias+2.*min_d(s.ias_rate,0.);
   if(predicted_ias<75.){
    const double cap=clamp_d(7.+.75*(predicted_ias-75.),1.,7.);
    if(pitch_target>cap){pitch_target=cap;energy_limited=true;}
    if(fresh_step){s.speed_trim_deg=max_d(0.,s.speed_trim_deg-.5*dt);s.power_cmd=min_d(1.,s.power_cmd+.12*dt);}
   }
  }
  if(s.nav_phase==8){
    a.step=8;
    if(flap_confirmed97(a.flap_request,v[flaps_index],v[flap_left_rad],v[flap_right_rad]))s.confirmed_flap=a.flap_request;
    if(a.flap_request!=s.confirmed_flap&&v[sim_s]-s.flap_since>8.){fail("approach: flap position/readback timeout");return false;}
    const double target_alt=max_d(r102_elevation+2.,path_altitude(&s.path,s.progress));
    s.slope=(max_d(r102_elevation+2.,path_altitude(&s.path,s.progress+10.))-target_alt)/10.;
    if(!s.land.phase)s.ar=r102_energy(s.ar,s.confirmed_flap,target_alt,s.slope,hypot(s.track_vc,s.track_va),v[plane_alt_ft],ias,s.ias_rate,v[vertical_speed_ft_s],dt);
    alt_error=s.ar.alt-v[plane_alt_ft];vs_target=s.ar.vs;pitch_target=s.ar.pitch;s.power_cmd=s.ar.power;
    energy_limited=s.ar.low;
    if(s.land.phase){
     s.land=r117_update(s.land,&s.roundout,runway_height,v[vertical_speed_ft_s],pitch,dt);
     pitch_target=s.land.pitch;s.power_cmd=s.land.power;energy_limited=false;
    }
  }
  const int power_raw=(int)(lround(16383.*clamp_d(s.power_cmd,0.,1.)));
  if(fabs(v[throttle_pct]-100.*s.prev_power/16383.)<5.)s.last_power_match=a.host_ms;
  if(s.capture&&a.host_ms-s.last_power_match>1000.){fail("throttle readback mismatch");return false;}
  double bank_target=s.lifted?clamp_d(.55*heading+.10*app_cross(),-7.,7.):0.;
  if(s.nav_phase){
   // SDK sign established by navigation01: positive bank is the left turn.
   // Idealized bank feedforward uses actual simulated TAS; existing feedback
   // and inner roll loop remain. Keep the existing 20 degree abort.
   s.nav_bank_ff=atan((v[tas_kt]*.514444)*(s.nav_rate*3.141592653589793/180.)/9.80665)*180./3.141592653589793;
   bank_target=clamp_d(s.nav_bank_ff+.55*heading,-15.,15.);
  }
  // r84 offline-only single-variable elevator polarity hypothesis; no automatic reversal.
  // Existing readback and envelope gates remain unchanged.
  // r113: isolated downwind inner-loop bias. The low-energy response
  // has priority; no physical trim event or envelope change.
  s.downwind_pitch_bias=r113_update(s.downwind_pitch_bias,pitch_target,pitch,s.dp,dt,
                                   s.nav_phase==5,energy_limited||ias+2.*min_d(s.ias_rate,0.)<75.);
  const double effective_pitch_target=s.nav_phase==5
      ?r113_effective_pitch(pitch_target,s.downwind_pitch_bias):pitch_target;
  int raw[3]={axis(clamp_d(-.07+.025*heading+.012*app_cross()+.009*s.dh,-.25,.25)),axis(.045*(bank_target-bank)-.012*s.db),axis(a.step==2?0.:-(.05*(effective_pitch_target-pitch)-.012*s.dp))};
  if(s.lifted)raw[0]=axis(clamp_d(.015*heading+.006*s.dh,-.12,.12));
   r114_Steering steering={0.,0.,0.};
   if(a.rollout){
     // Ground contact only; preserve all airborne feedback and symmetric brakes.
     const double lateral=r114_runway_lateral(s.track_vc,s.track_va,a.base[true_heading_deg]-landing_heading);
     steering=r114_rollout(s.prev_raw[0]/16384.,heading,landing_cross,s.dh,lateral,s.track_valid,dt);
     raw[0]=axis(steering.command);
     raw[1]=axis(-.045*bank-.012*s.db);
   }
  double read[]={v[rudder_input_sdk],v[aileron_input_sdk],v[elevator_input_sdk]};
  for(int i=0;i<3;++i){if(fabs(read[i]+s.prev_raw[i]/16384.)<.10)s.last_match[i]=a.host_ms;if(a.host_ms-s.last_match[i]>600){fail("axis readback mismatch");return false;}}
  (void)downwind_extra_relax_rate;(void)downwind_vs_extra_ft_s;
  /* Capture pre-transition state explicitly. Do not normalize or mask
    * either phase field: a mismatch must remain observable. */
   s.diag.seq=a.seq;
   s.diag.step=a.step;
   s.diag.nav_phase=s.nav_phase;
   s.diag.approach_stage=s.approach_stage;
   s.diag.rudder=raw[0];
   s.diag.aileron=raw[1];
   s.diag.elevator=raw[2];
   s.diag.throttle=power_raw;
   s.diag.pitch=pitch_target;
   s.diag.bank=bank_target;
   s.diag.available=true;
   state_trace[0]=1u;
   state_trace[3]=(uint32_t)s.nav_phase;
   state_trace[4]=(uint32_t)s.approach_stage;
   if(!phase_pair_ok(s.nav_phase,s.approach_stage)){
       state_trace[7]|=2u;
       fail("inconsistent state at diagnostic capture");return false;
   }
  if(!s.extended){
   if(s.lifted&&app_height()>=300&&ias>=65&&ias<=85&&v[vertical_speed_ft_s]>0&&fabs(bank)<10&&fabs(heading)<8){
    if(++s.stable>=10){s.extended=true;a.initial_gate_seq=a.seq;a.step=5;}
   }else s.stable=0;
  }
  if(s.capture&&fresh_step&&!s.nav_phase){
   const bool level_ok=s.blend>=.99&&s.power_blend>=.99&&fabs(alt_error)<=25.&&ias>=75.&&ias<=85.&&fabs(v[vertical_speed_ft_s])<=200./60.&&fabs(bank)<8.&&fabs(heading)<8.;
   if(!level_ok||s.last_level_sim<0.||v[sim_s]-s.last_level_sim>.2)s.level_since=-1.;
   if(level_ok){if(s.level_since<0.)s.level_since=v[sim_s];if(v[sim_s]-s.level_since>=8.&&(!live_ground_straight||live_ground_return)){
      s.nav_phase=1;a.level_gate_seq=a.seq;s.nav_since=v[sim_s];
      s.nav_cross=app_cross();s.nav_along=app_along();a.step=7;
    }}
   s.last_level_sim=v[sim_s];
  }
  if(s.nav_phase&&s.nav_phase<=4&&fresh_step){
   const double goal=s.nav_phase<=2?-90.:-180.;
   const bool at_heading=fabs(s.nav_ref-goal)<.001&&fabs(heading)<5.;
   const bool level_ok=at_heading&&fabs(alt_error)<=25.&&ias>=75.&&ias<=85.&&fabs(v[vertical_speed_ft_s])<=200./60.&&fabs(bank)<5.;
   if(!level_ok||s.nav_last_sim<0.||v[sim_s]-s.nav_last_sim>.2)s.nav_stable_since=-1.;
   if(level_ok){
    if(s.nav_stable_since<0.)s.nav_stable_since=v[sim_s];
    if(s.nav_phase==1)s.nav_phase=2;
    if(s.nav_phase==3)s.nav_phase=4;
    if(v[sim_s]-s.nav_stable_since>=8.){
     if(s.nav_phase==2){a.crosswind_gate_seq=a.seq;s.nav_phase=3;s.nav_stable_since=-1.;}
     else if(s.nav_phase==4){a.downwind_gate_seq=a.seq;s.downwind_cross=app_cross();s.nav_phase=5;s.nav_stable_since=-1.;}
    }
   }
   s.nav_last_sim=v[sim_s];
  }
  if(s.nav_phase==5&&a.seq>a.downwind_gate_seq){
   // Diagnostic continuation along the already acquired reciprocal heading.
   // The spawn is only a coordinate reference, not a verified threshold.
   const unsigned warning=fabs(app_cross()-s.downwind_cross)>100.?1u:0u;
    if(warning!=s.drift_warning_mask){
      s.drift_warning_mask=warning;
    }
    if(fabs(app_cross()-s.downwind_cross)>200.){fail("downwind extension lateral displacement");return false;}
   if(app_along() < -50.){fail("downwind extension missed abeam window");return false;}
   if(fresh_step){
    const bool stable_downwind=s.track_valid&&hypot(s.track_vc,s.track_va)>5.&&fabs(s.track_error)<=100.&&fabs(remainder(s.track_course+180.,360.))<5.&&fabs(heading)<5.&&fabs(bank)<5.&&fabs(alt_error)<=25.&&ias>=75.&&ias<=85.&&fabs(v[vertical_speed_ft_s])<=200./60.;
    if(!stable_downwind||s.abeam_last_sim<0.||v[sim_s]-s.abeam_last_sim>=.2)s.abeam_stable_since=-1.;
    if(stable_downwind&&s.abeam_stable_since<0.)s.abeam_stable_since=v[sim_s];
    s.abeam_last_sim=v[sim_s];
    if(fabs(app_along())<=50.&&s.abeam_stable_since>=0.&&v[sim_s]-s.abeam_stable_since>=8.){a.abeam_gate_seq=a.seq;
      if(!build_approach(s.runway_pos,v[tas_kt],v[plane_alt_ft],live_out!=NULL)){fail("integrated approach: invalid starting geometry");return false;}
      s.nav_phase=8;a.approach_mode=true;s.approach_stage=1;s.approach_since=v[sim_s];s.descent_origin=s.runway_pos.y;
      // Carry the effective pitch reference into the existing slew-limited approach loop.
       s.ar.pitch=effective_pitch_target;s.ar.power=s.power_cmd;s.ar.speed=ias;s.ar.alt=v[plane_alt_ft];s.ar.vs=v[vertical_speed_ft_s];s.ar.raw_vs=s.ar.vs;s.ar.prev_vs=s.ar.vs;s.ar.pred_vs=s.ar.vs;
      (void)0;
      if(a.bad)return false;}

   }
  }
  if(s.nav_phase==8&&a.seq>a.abeam_gate_seq&&fresh_step){
    // Configuration changes use confirmed physical angle, speed, bank, and
    // geometric phase. Descent is already active; no level-flight flap gate.
    const bool flap_ok=s.confirmed_flap==a.flap_request&&flap_confirmed97(a.flap_request,v[flaps_index],v[flap_left_rad],v[flap_right_rad]);
    // Permit full configuration on the straight base segment, only if the
    // original readback, speed, bank, clearance and energy guards pass.
    // Keep the final-stage fallback when no base window is available.
    int desired=r103_desired_flaps(s.approach_stage,s.progress,s.path.base,s.path.final_turn);
    if(flap_ok&&a.flap_request<desired&&(a.flap_request==0||v[sim_s]-s.flap_since>=5.)&&ias>=68.&&ias<=83.&&fabs(bank)<=5.&&v[agl_ft]>=350.&&!s.ar.low){
      a.flap_previous=a.flap_request;++a.flap_request;s.flap_since=v[sim_s];
      if(!check_command((Event)((int)FLAP1+a.flap_request-1),0))return false;
      (void)0;
    }
    if(s.approach_stage>=2&&!a.base_gate_seq){a.base_gate_seq=a.seq;(void)0;}
    if(s.approach_stage==3&&!a.course_gate_seq){a.course_gate_seq=a.seq;(void)0;}
    if(s.confirmed_flap==3&&!a.configured_gate_seq){a.configured_gate_seq=a.seq;(void)0;}
    const unsigned warning=(s.path_error>150.?1u:0u)|(fabs(alt_error)>100.?2u:0u)|(fabs(ias-s.ar.speed)>5.?4u:0u)|(s.ar.low?8u:0u)|(v[vertical_speed_ft_s]<-10.5?16u:0u);
    if(warning!=s.approach_warning_mask){(void)0;s.approach_warning_mask=warning;}
    const bool good=s.approach_stage==3&&s.track_valid&&s.confirmed_flap==3&&flap_ok&&fabs(landing_cross)<=100.&&fabs(s.runway_course)<=10.&&s.runway_pos.y<=-1800.&&s.runway_pos.y>=-3000.&&fabs(alt_error)<=75.&&ias>=65.&&ias<=75.&&fabs(bank)<5.&&v[vertical_speed_ft_s]<-1.&&fabs(v[vertical_speed_ft_s]-vs_target)<=3.&&v[agl_ft]>=325.&&!s.ar.low;
    if(!good||s.approach_last<0.||v[sim_s]-s.approach_last>=.2)s.approach_stable=-1.;
    if(good&&s.approach_stable<0.)s.approach_stable=v[sim_s];
    s.approach_last=v[sim_s];
    if(!a.approach_gate_seq&&s.approach_stable>=0.&&v[sim_s]-s.approach_stable>=5.){a.approach_gate_seq=a.seq;(void)0;}
    // Independent diagnostic qualification windows; missing one does not block flight.
    if(!a.final_gate_seq&&!s.land.phase){
      const bool settled=s.approach_stage==3&&s.track_valid&&s.confirmed_flap==3&&flap_ok&&fabs(landing_cross)<=50.&&fabs(s.runway_course)<=5.&&s.runway_pos.y>=-1550.&&s.runway_pos.y<=-1250.&&fabs(alt_error)<=50.&&ias>=65.&&ias<=75.&&fabs(bank)<5.&&v[vertical_speed_ft_s]<-1.&&fabs(v[vertical_speed_ft_s]-vs_target)<=2.&&v[agl_ft]>=250.&&!s.ar.low;
      if(!settled||s.final_last<0.||v[sim_s]-s.final_last>=.2)s.final_stable=-1.;
      if(settled&&s.final_stable<0.)s.final_stable=v[sim_s];
      s.final_last=v[sim_s];
      if(s.final_stable>=0.&&v[sim_s]-s.final_stable>=5.){a.final_gate_seq=a.seq;(void)0;}
    }
    // Classify lower-final readiness independently of earlier quality outcomes.
    if(s.approach_stage==3&&!a.lower_gate_seq&&!s.land.phase){
      const r106_Sample sample={landing_cross,s.runway_pos.y,s.runway_course,alt_error,ias,bank,v[vertical_speed_ft_s],vs_target,v[agl_ft],s.approach_stage==3,s.track_valid,s.confirmed_flap==3&&flap_ok,s.ar.low,v[on_ground]!=0};
      const unsigned state=r106_state(sample);
      if(state!=s.lower_state){s.lower_state=state;(void)0;}
      const bool ready=r106_qualified(sample);
      if(!ready||s.lower_last<0.||v[sim_s]-s.lower_last>=.2)s.lower_stable=-1.;
      if(ready&&s.lower_stable<0.)s.lower_stable=v[sim_s];
      s.lower_last=v[sim_s];
      if(s.lower_stable>=0.&&v[sim_s]-s.lower_stable>=5.){a.lower_gate_seq=a.seq;(void)0;}
    }
    const unsigned missed=(s.runway_pos.y> -1800.&&!a.approach_gate_seq?1u:0u)|(s.runway_pos.y> -1250.&&!a.final_gate_seq?2u:0u)|(s.runway_pos.y> -450.&&!a.lower_gate_seq?4u:0u);
    if(s.approach_stage==3&&missed!=s.gate_warn){s.gate_warn=missed;(void)0;}
    const unsigned warn=s.land.phase?((fabs(landing_cross)>10.?1u:0u)|(fabs(bank)>5.?2u:0u)|(!ground&&v[vertical_speed_ft_s]<-5.?4u:0u)|(s.runway_pos.y>900.&&!a.touchdown_seq?8u:0u)):0u;
    if(warn!=s.land_warn){s.land_warn=warn;(void)0;}
    if(a.bad)return false;
  }
  int brake_raw=-16383;
  if(a.rollout&&s.ground_since>=0.&&v[sim_s]-s.ground_since>=2.&&power_raw==0&&s.prev_power==0&&v[throttle_pct]<2.){
   brake_raw=r108_brake(v[groundspeed_kt],s.prev_brake,dt);
   if(brake_raw!=s.prev_brake){
    if(!check_command(LEFT,brake_raw)||!check_command(RIGHT,brake_raw))return false;
    if(s.brake_since<0.&&brake_raw>0)s.brake_since=v[sim_s];
    s.prev_brake=brake_raw;
   }
   if(s.brake_since>=0.&&v[sim_s]-s.brake_since>2.&&(v[brake_left_pct]<5.||v[brake_right_pct]<5.)){fail("landing: brake response absent");return false;}
   if(v[groundspeed_kt]<.5&&fabs(v[vertical_speed_ft_s])<1.&&v[throttle_pct]<2.&&v[brake_left_pct]>=5.&&v[brake_right_pct]>=5.){
    if(s.stop_since<0.)s.stop_since=v[sim_s];
   }else s.stop_since=-1.;
  }else s.stop_since=-1.;
  if(s.nav_phase==8){
  }
  if(s.stop_since>=0.&&v[sim_s]-s.stop_since>=3.){
   a.stop_seq=a.seq;(void)0;s.completed=!a.bad;return s.completed;
  }
  if(s.capture&&power_raw!=s.prev_power){if(!check_command(THROTTLE,power_raw))return false;s.prev_power=power_raw;}
  if(!check_command(RUDDER,raw[0])||!check_command(AILERON,raw[1])||!check_command(ELEVATOR,raw[2]))return false;
  for(int i=0;i<3;++i)s.prev_raw[i]=raw[i];
 return !a.bad;
 }

static unsigned input_stage;
static uint32_t last_source, count;
static double last_host, last_elapsed;
static const enum Index indices[]={latitude_deg,longitude_deg,plane_alt_ft,pitch_deg_sdk,bank_deg_sdk,true_heading_deg,ias_kt,groundspeed_kt,vertical_speed_ft_s,on_ground,agl_ft,tas_kt,aileron_input_sdk,elevator_input_sdk,rudder_input_sdk,throttle_pct,elevator_trim_rad,flaps_index,rpm,ap_master,sim_s,sim_rate,parking_brake,combustion,wind_x_kt,wind_y_kt,wind_z_kt,weight_lb,cg_fraction,brake_left_pct,brake_right_pct,mixture_pct,flap_left_rad,flap_right_rad,flap_speed_exceeded,flap_damage_speed};
_Static_assert(sizeof(indices)/sizeof(indices[0])==36,"wire layout");
static uint32_t word(uint32_t h,uint32_t v){
 for(unsigned i=0;i<4;i++){h=(h^(v&255u))*16777619u;v>>=8;}return h;
}
void fcu_reset(void){
 live_out=NULL;
 live_ground_straight=live_ground_return=false;
 memset(&a,0,sizeof a);memset(&s,0,sizeof s);
 a.opened=a.valid=a.active=true;a.running=1;a.step=2;
 input_stage=0;last_source=count=0;last_host=last_elapsed=-1.;
 trace_source=0;memset(state_trace,0,sizeof state_trace);
}
/* Copy each binary64 wire value into an aligned scalar. Validate all
 * values before changing input state. This avoids two large automatic
 * arrays (320 + 464 bytes) in the worker call chain. */
static double sample_double(const uint8_t *data,unsigned i)
{
    double x;
    memcpy(&x,data+8u*i,sizeof x);
    return x;
}
static void decode_observation(double dst[58],const uint8_t *data)
{
    memset(dst,0,58u*sizeof *dst);
    for(unsigned i=0;i<36;i++) dst[indices[i]]=sample_double(data,i);
}
uint32_t fcu_sample(uint32_t type,uint32_t source,const uint8_t data[320],
 uint32_t *digest,uint32_t *completed)
{
    *digest=*completed=0;
    if(!source||type!=input_stage||type>2)return 1;
    for(unsigned i=0;i<40;i++)if(!isfinite(sample_double(data,i)))return 2;
    const double host=sample_double(data,36),elapsed=sample_double(data,37);
    if(sample_double(data,38)!=0.||sample_double(data,39)!=0.||host<0.||elapsed<0.)return 2;
    if(type==0){
        decode_observation(a.base,data);
        input_stage=1;last_source=source;last_host=host;return 0;
    }
    if(type==1){
        if(source<=last_source||host<last_host)return 3;
        decode_observation(a.v,data);a.host_ms=host;a.seq=source;
        init_replay();input_stage=2;last_source=source;last_host=host;return 0;
    }
    if(source<last_source||(count&&source==last_source)||
       host<last_host||elapsed<=last_elapsed||s.completed)return 3;
    trace_source=source;
    for(unsigned i=0;i<8;i++)state_trace[i]=UINT32_MAX;
    state_trace[0]=0u;state_trace[7]=0u;
    s.diag.available=false;
    state_trace[1]=(uint32_t)s.nav_phase;
    state_trace[2]=(uint32_t)s.approach_stage;
    if(!phase_pair_ok(s.nav_phase,s.approach_stage)){
        state_trace[7]|=1u;
        fail("inconsistent state before update");return 5;
    }
    decode_observation(a.v,data);a.seq=source;a.host_ms=host;
    const bool ok=update(elapsed);
    state_trace[5]=(uint32_t)s.nav_phase;
    state_trace[6]=(uint32_t)s.approach_stage;
    if(!phase_pair_ok(s.nav_phase,s.approach_stage))state_trace[7]|=4u;
    if(state_trace[0] &&
       (!s.diag.available||s.diag.seq!=source||
        (uint32_t)s.diag.nav_phase!=state_trace[3]||
        (uint32_t)s.diag.approach_stage!=state_trace[4]))state_trace[7]|=8u;
    if(state_trace[7]){
        fail("inconsistent comparison state");return 5;
    }
    if(!ok||!s.diag.available||state_trace[0]!=1u)return 4;
    const Diagnostic*q=&s.diag;
    const uint32_t values[]={source,(uint32_t)q->step,(uint32_t)q->nav_phase,(uint32_t)q->approach_stage,
      (uint32_t)q->rudder,(uint32_t)q->aileron,(uint32_t)q->elevator,(uint32_t)q->throttle,(uint32_t)s.completed};
    uint32_t h=2166136261u;for(unsigned i=0;i<9;i++)h=word(h,values[i]);
    *digest=h;*completed=s.completed;last_source=source;last_host=host;last_elapsed=elapsed;++count;
    return 0;
}

/* Read-only trace. May be queried after a consistency failure, but never
 * advances the historical sample or clears a fault. An unavailable
 * comparison snapshot is indicated separately, not treated as a match. */
int fcu_last_diagnostic(uint32_t source,uint32_t out[17])
{
    if(!source||source!=trace_source)return 0;
    const Diagnostic *q=&s.diag;
    memset(out,0,17u*sizeof *out);
    out[0]=source;
    const bool available=q->available&&q->seq==source;
    if(available){
        out[1]=(uint32_t)q->step;out[2]=(uint32_t)q->nav_phase;
        out[3]=(uint32_t)q->approach_stage;out[4]=(uint32_t)q->rudder;
        out[5]=(uint32_t)q->aileron;out[6]=(uint32_t)q->elevator;
        out[7]=(uint32_t)q->throttle;out[8]=(uint32_t)s.completed;
    }
    memcpy(out+9,state_trace,sizeof state_trace);
    out[9]=available?1u:0u;
    return 1;
}

/* Simulator-specific startup, using the original r117 qualification conditions.
 * Single owner. No physical actuator interface. A fault cannot be cleared in-session. */
void fcu_live_reset(void){
 fcu_reset(); a.active=false; a.step=0; live_stage=0; live_failed=false;
 live_started=live_since=live_stable=live_last_sim=live_last_host=-1.;
}
void fcu_live_ground_straight_reset(void)
{
 fcu_live_reset();
 live_ground_straight=true;
}
void fcu_live_ground_straight_request_return(void)
{
 if(live_ground_straight)live_ground_return=true;
}
static uint32_t pattern_startup_blockers(void)
{
 const double *v=a.v;
 const double n=(v[latitude_deg]-37.48338077556)*111195.;
 const double e=(v[longitude_deg]-126.44059383481)*111195.*.7935;
 uint32_t blocked=0;
 if(common_failure())blocked|=FCU_STARTUP_COMMON;
 if(v[on_ground]==0||v[parking_brake]==0||fabs(v[groundspeed_kt])>=.2||v[ias_kt]<0)blocked|=FCU_STARTUP_GROUND;
 if(v[throttle_pct]<0||v[throttle_pct]>=2||v[rpm]<=400||v[rpm]>=900)blocked|=FCU_STARTUP_POWER;
 if(hypot(n,e)>5||fabs(remainder(v[true_heading_deg]-144.55729,360.))>=1||
    fabs(v[plane_alt_ft]-25.07247)>=3)blocked|=FCU_STARTUP_SPAWN;
 if(fabs(v[bank_deg_sdk])>=5||fabs(v[pitch_deg_sdk])>=5)blocked|=FCU_STARTUP_ATTITUDE;
 if(fabs(v[rudder_input_sdk])>=.025)blocked|=FCU_STARTUP_RUDDER;
 if(fabs(v[aileron_input_sdk])>=.025)blocked|=FCU_STARTUP_AILERON;
 if(fabs(v[elevator_input_sdk])>=.025)blocked|=FCU_STARTUP_ELEVATOR;
 return blocked;
}
static bool live_hold(bool pred,double duration,double limit){
 if(a.host_ms-live_since>limit){fail("startup readback timeout");return false;}
 if(!pred){live_stable=-1.;return false;}
 if(live_stable<0.)live_stable=a.host_ms;
 return a.host_ms-live_stable>=duration;
}
uint32_t fcu_live_step(uint32_t source,const uint8_t data[320],FcuLiveOutput *out){
 memset(out,0,sizeof *out);out->source=source;
 uint32_t startup_diag=0;
 if(live_failed||a.bad||s.completed||!source||source<=a.seq)goto reject;
 for(unsigned i=0;i<40;i++)if(!isfinite(sample_double(data,i)))goto reject;
 double host=sample_double(data,36), pause=sample_double(data,38), running=sample_double(data,39);
 if(host<0.||host<=live_last_host||sample_double(data,37)!=0.||pause!=0.||running!=1.)goto reject;
 if(live_last_host>=0.&&host-live_last_host>=150.)goto reject;
 if(live_stage<3){decode_observation(a.v,data);a.seq=source;a.host_ms=host;}
 double sim=sample_double(data,20);
 if(sim<0.||(live_last_sim>=0.&&(sim<=live_last_sim||sim-live_last_sim>=.2)))goto reject;
 live_last_sim=sim;live_last_host=host;
 if(live_since<0.)live_since=host;
 live_out=out;
 if(live_stage==0){
   const uint32_t blocked=pattern_startup_blockers();
   const uint32_t axes=FCU_STARTUP_RUDDER|FCU_STARTUP_AILERON|FCU_STARTUP_ELEVATOR;
   startup_diag=FCU_STARTUP_DIAG|blocked;
   if(blocked&&!(blocked&~axes)){
     /* Stay parked if only the axes need centering. A fresh, fully neutral
      * interval is still required before we can release the parking brake. */
     live_since=host;live_stable=-1.;
   }else if(live_hold(!blocked,1500.,12000.)){
     memcpy(a.base,a.v,sizeof a.base);a.active=true;a.step=1;
     if(!check_command(PARK,0))goto reject;
     live_stage=1;live_since=host;live_stable=-1.;
   }
 }else if(live_stage==1||live_stage==2){
   if(common_failure())goto reject;
   double *v=a.v;
   bool released=v[parking_brake]==0&&v[groundspeed_kt]<.3&&v[on_ground]!=0;
   if(live_stage==1)released=released&&v[throttle_pct]<2.;
   else released=released&&v[brake_left_pct]<=2.&&v[brake_right_pct]<=2.&&v[throttle_pct]<2.;
   if(live_hold(released,200.,2000.)){
     if(live_stage==1){if(!check_command(LEFT,-16383)||!check_command(RIGHT,-16383))goto reject;}
     else {a.step=2;if(!check_command(THROTTLE,16383))goto reject;
       init_replay();input_stage=2;last_source=source;last_host=host;last_elapsed=-1.;count=0;live_started=host;}
     live_stage++;live_since=host;live_stable=-1.;
   }
 }else{
   static uint8_t record[320];memcpy(record,data,320);double elapsed=(host-live_started)/1000.,zero=0.;
   memcpy(record+296,&elapsed,8);memcpy(record+304,&zero,8);memcpy(record+312,&zero,8);
   uint32_t digest,done;
   if(fcu_sample(2,source,record,&digest,&done))goto reject;
   out->digest=digest;out->completed=done;if(done){out->mask=0;out->order_lo=out->order_hi=0;memset(out->raw,0,sizeof out->raw);}
 }
 if(a.bad)goto reject;
 out->stage=live_stage;out->step=(uint32_t)a.step;out->nav_phase=(uint32_t)s.nav_phase;out->approach_stage=(uint32_t)s.approach_stage;
 if(live_stage==0)out->digest=startup_diag;
 live_out=NULL;return 0;
reject:
 live_out=NULL;live_failed=true;memset(out,0,sizeof *out);
 out->source=source;out->digest=startup_diag;return 1;
}

/* Straight-flight diversion enters the same landing geometry as pattern mode.
 * Admission must also be qualified by the caller's 8 s live track gate.
 * Only the installed simulator's inherited downwind geometry is admitted. */
uint32_t fcu_live_join_approach(uint32_t source,const uint8_t data[320],double vc,double va){
 if(!source||!isfinite(vc)||!isfinite(va)||hypot(vc,va)<5.||fabs(remainder(atan2(vc,va)*180./PI-180.,360.))>=5.)return 1;
 for(unsigned i=0;i<40;i++)if(!isfinite(sample_double(data,i)))return 1;
 if(sample_double(data,36)<0.||sample_double(data,37)!=0.||sample_double(data,38)!=0.||sample_double(data,39)!=1.)return 1;
 fcu_live_reset();decode_observation(a.v,data);a.seq=source;a.host_ms=sample_double(data,36);double *v=a.v;
 if(common_failure()||v[on_ground]!=0||v[parking_brake]!=0||v[brake_left_pct]>2||v[brake_right_pct]>2||v[agl_ft]<500||v[ias_kt]<75||v[ias_kt]>85||fabs(v[bank_deg_sdk])>5||fabs(v[vertical_speed_ft_s])>200./60.||fabs(remainder(v[true_heading_deg]-r102_heading-180.,360.))>5||v[rpm]<1800||v[flap_speed_exceeded]!=0||v[flap_damage_speed]!=0)goto reject_join;
 r102_Pt pos=r102_position(v[latitude_deg],v[longitude_deg]);if(pos.y< -150.||pos.y>250.)goto reject_join;
 memcpy(a.base,a.v,sizeof a.base);
 a.base[latitude_deg]=37.48338077556;a.base[longitude_deg]=126.44059383481;a.base[plane_alt_ft]=25.07247;a.base[true_heading_deg]=144.55729;
 init_replay();if(!build_approach(pos,v[tas_kt],v[plane_alt_ft],true))goto reject_join;
 a.active=true;a.step=8;a.approach_mode=true;a.abeam_gate_seq=source;s.lifted=s.extended=s.capture=true;s.blend=s.power_blend=1.;s.airborne_since=v[sim_s]-10.;
 s.nav_phase=8;s.approach_stage=1;s.nav_since=s.approach_since=v[sim_s];s.nav_cross=app_cross();s.nav_along=app_along();s.nav_ref=remainder(v[true_heading_deg]-a.base[true_heading_deg],360.);
 s.track_valid=true;s.track_vc=vc;s.track_va=va;s.track_course=atan2(vc,va)*180./PI;s.runway_pos=pos;s.descent_origin=pos.y;
 s.ar.pitch=-v[pitch_deg_sdk];s.ar.power=s.power_cmd=clamp_d(v[throttle_pct]/100.,0.,1.);s.prev_power=(int)lround(16383.*s.power_cmd);s.ar.speed=v[ias_kt];s.ar.alt=v[plane_alt_ft];s.ar.vs=s.ar.raw_vs=s.ar.prev_vs=s.ar.pred_vs=v[vertical_speed_ft_s];
 s.ar.vertical_i=clamp_d(s.ar.pitch-4.5-.5*s.ar.vs,-4.,4.);s.ar.power_i=clamp_d(s.ar.power-.56-.022*s.ar.vs,-.20,.30);
 s.prev_raw[0]=axis(-v[rudder_input_sdk]);s.prev_raw[1]=axis(-v[aileron_input_sdk]);s.prev_raw[2]=axis(-v[elevator_input_sdk]);
 input_stage=2;last_source=source;last_host=a.host_ms;last_elapsed=-1.;count=0;live_stage=3;live_started=live_since=live_last_host=a.host_ms;live_last_sim=v[sim_s];return 0;
reject_join:
 live_failed=true;return 1;
}
