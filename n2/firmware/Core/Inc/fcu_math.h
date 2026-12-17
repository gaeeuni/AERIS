#ifndef FCU_MATH_H
#define FCU_MATH_H
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <float.h>
static inline double min_d(double a,double b){return b<a?b:a;}
static inline double max_d(double a,double b){return a<b?b:a;}
static inline double clamp_d(double x,double lo,double hi){return x<lo?lo:(hi<x?hi:x);}
// Offline MSFS trial helper, in the fixed spawn-relative diagnostic frame.
typedef struct { double intercept_deg, offset_deg; } TrackReference94;
static inline TrackReference94 track_reference94(double cross_error_m,double drift_deg,double previous_deg,double dt){
    const double rad_to_deg=57.2957795130823208768;
    const double intercept=clamp_d(atan2(cross_error_m,400.)*rad_to_deg,-8.,8.);
    const double desired=clamp_d(intercept-clamp_d(drift_deg,-5.,5.),-10.,10.);
    return (TrackReference94){intercept,previous_deg+clamp_d(desired-previous_deg,-1.5*dt,1.5*dt)};
}

// Offline MSFS experiment only. No wind preset or physical I/O.

static inline double r110_drift_reference(double measured_drift_deg,double previous_deg,double dt){
 if(!isfinite(measured_drift_deg)||!isfinite(previous_deg)||!(dt>.001&&dt<.2))return previous_deg;
 const double wanted=-clamp_d(measured_drift_deg,-10.,10.);
 return previous_deg+clamp_d(wanted-previous_deg,-1.5*dt,1.5*dt);
}
typedef struct {unsigned warning;bool hard;} r110_Lateral;
static inline r110_Lateral r110_lateral_check(double cross_m,bool ground,bool extended){
 const double x=fabs(cross_m);
 // Existing quality thresholds; separately bounded experimental airspace.
 return (r110_Lateral){(!ground&&x>(extended?100.:25.))?1u:0u, x>(ground?25.:200.)};
}
// Offline MSFS diagnostic candidate. Preserve r110 minimum until downwind.
// A slow relaxation of the experimental minimum is conditioned on measured
// excess airspeed and engine RPM margin, never on a weather preset.
static inline double r111_downwind_floor(double previous,double ias,double rpm,double dt){
 if(!isfinite(previous)||!isfinite(ias)||!isfinite(rpm)||!(dt>.001&&dt<.2))return previous;
 double rate=0.;
 if(rpm<1925.||ias<79.)rate=.08;
 else if(ias>82.&&rpm>1950.)rate=-.012;
 return clamp_d(previous+rate*dt,.50,.60);
}
static inline unsigned r111_quality_warning(double altitude_error,double ias){
 return (fabs(altitude_error)>25.?1u:0u)|(ias<75.||ias>85.?2u:0u);
}
// PC-side offline MSFS test only; no physical or embedded I/O.

static inline double r112_floor(double previous,double ias,double rpm,double altitude_error,double dt){
 if(!isfinite(previous)||!isfinite(ias)||!isfinite(rpm)||
    !isfinite(altitude_error)||!(dt>.001&&dt<.2))return previous;
 double rate=0.;
 // Retain r111 recovery threshold, limits and maximum relaxation rate.
 // Avoid the all-or-nothing reduction gate when RPM is between the two thresholds.
 if(rpm<1925.||ias<79.)rate=.08;
 else if(ias>82.||(altitude_error< -10.&&ias>=80.))
   rate=-.012*clamp_d((rpm-1925.)/25.,0.,1.);
 return clamp_d(previous+rate*dt,.50,.60);
}
// Offline MSFS PC-side experiment only. No physical trim or board I/O.

static const double max_bias_deg=2.;
static inline double r113_effective_pitch(double nominal,double bias){
 return clamp_d(nominal+bias,-2.,14.);
}
// Slow, bounded inner-loop tracking correction. Preserve existing PD gains,
// axis saturation, low-energy intervention and physical elevator trim.
static inline double r113_update(double previous,double nominal,double actual,double pitch_rate,
                     double dt,bool downwind,bool low_energy){
 if(!downwind||low_energy)return 0.;
 if(!isfinite(previous)||!isfinite(nominal)||!isfinite(actual)||
    !isfinite(pitch_rate))return 0.;
 const double lo=max_d(-max_bias_deg,-2.-nominal);
 const double hi=min_d(max_bias_deg,14.-nominal);
 if(lo>hi)return 0.;
 const double bias=clamp_d(previous,lo,hi);
 if(!(dt>.001&&dt<.2))return bias;
 const double error=nominal-actual;
 const double pd=.05*(nominal+bias-actual)-.012*pitch_rate;
 if((pd>=.5&&error>0.)||(pd<=-.5&&error<0.))return bias;
 const double increment=clamp_d(.10*error,-.25,.25)*dt;
 return clamp_d(bias+increment,lo,hi);
}
// Offline MSFS game experiment only. No aircraft qualification.

static const double limit=.28, slew=.90;
typedef struct {double command, requested, lateral_mps;} r114_Steering;
static inline double r114_runway_lateral(double vc,double va,double delta_deg){
 const double d=delta_deg*3.14159265358979323846/180.;
 return vc*cos(d)+va*sin(d);
}
static inline r114_Steering r114_rollout(double previous,double heading,double cross,double heading_rate,
                        double lateral,bool track_valid,double dt){
 previous=clamp_d(previous,-limit,limit);
 // Same feedback polarity as r113; measured lateral velocity is extra damping.
 const double v=track_valid?lateral:0.;
 const double requested=clamp_d(.025*heading+.008*cross+.006*heading_rate+.035*v,-limit,limit);
 if(!(dt>.001&&dt<.2))return (r114_Steering){previous,requested,v};
 return (r114_Steering){previous+clamp_d(requested-previous,-slew*dt,slew*dt),requested,v};
}
// Offline stock MSFS simulator experiment only. No hardware/board I/O.
// Retain r112 nominal behavior and recovery. Accelerate relaxation only
// when altitude, airspeed and climb rate jointly indicate excess energy.

typedef struct { double value; double extra_rate; } r115_Floor;
static inline r115_Floor r115_floor(double previous,double ias,double rpm,double altitude_error,
                   double vertical_speed,double dt){
 const double base=r112_floor(previous,ias,rpm,altitude_error,dt);
 if(!isfinite(previous)||!isfinite(ias)||!isfinite(rpm)||
    !isfinite(altitude_error)||!isfinite(vertical_speed)||
    !(dt>.001&&dt<.2)||rpm<=1925.||ias<=82.||
    altitude_error>=-15.||vertical_speed<=0.)return (r115_Floor){base,0.};
 const double severity=min_d(min_d(clamp_d((-altitude_error-15.)/25.,0.,1.),clamp_d((ias-82.)/3.,0.,1.)),clamp_d(vertical_speed/2.,0.,1.));
 const double margin=clamp_d((rpm-1925.)/25.,0.,1.);
 const double extra=.024*severity*margin;
 return (r115_Floor){clamp_d(base-extra*dt,.50,.60),extra};
}
// Offline stock MSFS PC-only experiment; not a portable controller.
// Expand the nominal downwind descent request only for sustained altitude
// excess. Taper against speed and measured descent margins. All hard guards,
// power arithmetic, pitch tracking and integrator bounds remain unchanged.

typedef struct { double nominal; double target; double extra; } r116_VerticalTarget;
static inline r116_VerticalTarget r116_vertical_target(double altitude_error, double ias,
                                      double predicted_ias, double measured_vs,
                                      bool downwind) {
 const double nominal=clamp_d(.10*altitude_error,-2.,16.);
 if(!downwind||!isfinite(altitude_error)||!isfinite(ias)||
    !isfinite(predicted_ias)||!isfinite(measured_vs))
   return (r116_VerticalTarget){nominal,nominal,0.};
 const double altitude_weight=clamp_d((-altitude_error-25.)/40.,0.,1.);
 const double low_speed_weight=clamp_d((predicted_ias-77.)/3.,0.,1.);
 const double high_speed_weight=clamp_d((92.-ias)/4.,0.,1.);
 const double descent_weight=clamp_d((measured_vs+3.2)/1.2,0.,1.);
 const double extra=1.2*altitude_weight*min_d(min_d(low_speed_weight,high_speed_weight),descent_weight);
 return (r116_VerticalTarget){nominal,nominal-extra,extra};
}
// PC-only MSFS game experiment. Provisional transition criteria; not aircraft qualified.

typedef struct {unsigned phase; double pitch,power;} r108_Landing;
static inline bool r108_on_pavement(double x,double y){
 return fabs(x)<=23.&&y>=0.&&y<=3500.;
}
// r108: only the upper entry-height bounds change. Existing low-speed and containment guards remain.
static inline bool r108_roundout_allowed(double x,double y,double height,double agl,double hdg,double bank,double ias,int flap,bool low){
 return r108_on_pavement(x,y)&&y<1200.&&height>=20.&&height<=30.&&agl>=15.&&agl<=35.
 &&fabs(hdg)<=8.&&fabs(bank)<=5.&&ias>=60.&&ias<=77.&&flap==3&&!low;
}
static inline r108_Landing r108_update(r108_Landing l,double height,double vs,double pitch,double dt){
 if(!(dt>.001&&dt<.2))return l;
 if(l.phase==1||l.phase==2){
  // Experimental simulator response: reduce sink progressively as runway
  // height decreases; no time-based touchdown command.
  const double sink=-clamp_d(.10*height,.8,4.);
  const double target=clamp_d(pitch+.55*(sink-vs),-1.,8.);
  l.pitch+=clamp_d(target-l.pitch,-1.5*dt,2.*dt);
  l.power=max_d(0.,l.power-.15*dt);
 }else if(l.phase==3){
  l.pitch+=clamp_d(-l.pitch,-1.*dt,1.*dt);
  l.power=0.;
 }
 return l;
}
static inline int r108_brake(double gs,int previous,double dt){
 if(!(dt>.001&&dt<.2))return previous;
 // The event scale is nonlinear in the simulator. Actual brake response
 // must be observed separately; this is not a calibrated brake-force model.
 const int target=gs>20.?4096:8192;
 const int step=(int)(lround(9000.*dt));
 return previous+clamp_d(target-previous,-step,step);
}
// Offline MSFS experiment only. No aircraft-qualified control law.

typedef struct {
 double previous_vs, acceleration;
 bool valid;
} r117_Roundout;
static inline double r117_predicted_vs(r117_Roundout* f,double vs,double dt,bool roundout){
 if(!roundout || !isfinite(vs) || !(dt>.001&&dt<.2)){
   *f=(r117_Roundout){0}; return vs;
 }
 if(!f->valid){f->previous_vs=vs;f->valid=true;return vs;}
 const double measured=clamp_d((vs-f->previous_vs)/dt,-8.,8.);
 f->previous_vs=vs;
 f->acceleration+=(dt/(.35+dt))*(measured-f->acceleration);
 // Only reduce excessive nose-up demand as sink is already recovering.
 return vs+clamp_d(.6*f->acceleration,0.,1.);
}
static inline r108_Landing r117_update(r108_Landing l,r117_Roundout* f,double h,double vs,double pitch,double dt){
 return r108_update(l,h,r117_predicted_vs(f,vs,dt,l.phase==1),pitch,dt);
}
// Airborne deadline unchanged. Permit a separate bounded ground-stop window
// only after first valid contact within the original approach deadline.
static inline bool r117_deadline_exceeded(double now,double start,double first_contact,bool rollout){
 if(!isfinite(now)||!isfinite(start)||now<start)return true;
 if(rollout&&isfinite(first_contact)&&first_contact>=start&&first_contact-start<=260.&&now>=first_contact)
   return now-first_contact>45.;
 return now-start>260.;
}
// Only the offline MSFS configuration scheduler changes; the r102 geometry and energy helper are unchanged.
static inline bool r103_base_full_flap_window(int stage, double progress, double base, double final_turn){
    return stage==2 && isfinite(progress) && isfinite(base) && isfinite(final_turn)
        && progress>=base && final_turn-progress>=150.;
}
static inline int r103_desired_flaps(int stage, double progress, double base, double final_turn){
    if(stage==3 || r103_base_full_flap_window(stage,progress,base,final_turn)) return 3;
    return stage==2?2:1;
}
// Diagnostic lower-airborne gate for the offline MSFS experiment only.

typedef struct {double cross,along,course,alt_error,ias,bank,vs,vs_target,agl;bool final_stage,track,flaps,low,ground;} r106_Sample;
static inline bool r106_in_window(r106_Sample s){return s.along>=-850.&&s.along<=-450.;}
static inline bool r106_qualified(r106_Sample s){return r106_in_window(s)&&s.final_stage&&s.track&&s.flaps&&!s.low&&!s.ground&&fabs(s.cross)<=30.&&fabs(s.course)<=5.&&fabs(s.alt_error)<=40.&&s.ias>=65.&&s.ias<=75.&&fabs(s.bank)<5.&&s.vs< -1.&&fabs(s.vs-s.vs_target)<=2.&&s.agl>=130.&&s.agl<=250.;}
static inline unsigned r106_state(r106_Sample s){return !r106_in_window(s)?1u:r106_qualified(s)?3u:2u;}
static inline bool flap_confirmed97(int requested,double index,double left_rad,double right_rad){
    const double left=fabs(left_rad)*57.29577951308232;
    const double right=fabs(right_rad)*57.29577951308232;
    return fabs(index-requested)<.01 && fabs(left-10.*requested)<=4. &&
           fabs(right-10.*requested)<=4. && fabs(left-right)<=3.;
}

static const double r102_pi=3.14159265358979323846, r102_deg=180./3.14159265358979323846;
static const double r102_heading=144.55679321289062, r102_elevation=23.0;
static const double r102_lat0=37.470200434327126, r102_lon0=126.4523957669735;
static const double r102_half_length=3753.186767578125/2.;
typedef struct {double x,y;} r102_Pt; // x right of runway, y along from approach end
static inline r102_Pt r102_position(double lat,double lon){
 const double p=r102_lat0/r102_deg,h=r102_heading/r102_deg,e2=.00669437999014;
 const double q=sqrt(1-e2*sin(p)*sin(p));
 const double n=(lat-r102_lat0)/r102_deg*6378137.*(1-e2)/(q*q*q);
 const double e=remainder(lon-r102_lon0,360.)/r102_deg*6378137./q*cos(p);
 return (r102_Pt){e*cos(h)-n*sin(h),r102_half_length+e*sin(h)+n*cos(h)};
}
static inline double r102_distance(r102_Pt a,r102_Pt b){return hypot(a.x-b.x,a.y-b.y);}
static inline double r102_angle(double a){return remainder(a,360.);}
typedef struct {r102_Pt p[96]; double s[96]; size_t count; bool overflow; double radius,first_turn,base,final_turn,final,start_alt;} r102_Path;
static inline void path_add(r102_Path *p,r102_Pt v){
 if(p->count>=96){p->overflow=true;return;}
 if(p->count && r102_distance(p->p[p->count-1],v)<1e-6)return;
 p->s[p->count]=p->count?p->s[p->count-1]+r102_distance(p->p[p->count-1],v):0.;
 p->p[p->count++]=v;
}
static inline bool path_build(r102_Path *p,r102_Pt start,double tas,double alt){
  p->count=0;p->overflow=false;p->start_alt=alt;
  // Geometry anchored to runway end; p->radius is selected from observed simulated TAS,
  // not prescribed bank commands. Ground-track feedback follows the curve.
  if(start.x> -1800.||start.x< -2600.||start.y< -150.||start.y>250.||!isfinite(tas)||tas<60.||tas>110.||!isfinite(alt)||alt<1475.||alt>1525.)return false;
  p->radius=clamp_d(pow(tas*.514444,2)/(9.80665*tan(13.5/r102_deg)),650.,min_d(950.,-start.x*.44));
  if(!isfinite(p->radius))return false;
  // Nominal 45-degree abeam-to-turn cue in the installed scenery frame.
  // If projected descent demand is excessive, retain additional approach room.
  double entry=start.x;
  for(int i=0;i<9;++i){
   const double length=start.y-entry+r102_pi*p->radius-start.x-2.*p->radius;
   const double join_alt=r102_elevation+50.-entry*tan(3./r102_deg)/.3048;
   if((alt-join_alt)*tas*.514444/length<=9.)break;
   entry-=100.;
  }
  const double base_y=entry-p->radius;
  const double length=start.y-entry+r102_pi*p->radius-start.x-2.*p->radius;
  if((alt-(r102_elevation+50.-entry*tan(3./r102_deg)/.3048))*tas*.514444/length>9.)return false;
  path_add(p,start);path_add(p,(r102_Pt){start.x,entry});p->first_turn=p->s[p->count-1];
  for(int i=1;i<=45;++i){const double a=i*r102_pi/90.;path_add(p,(r102_Pt){start.x+p->radius*(1-cos(a)),entry-p->radius*sin(a)});}
  p->base=p->s[p->count-1];path_add(p,(r102_Pt){-p->radius,base_y});p->final_turn=p->s[p->count-1];
  for(int i=1;i<=45;++i){const double a=i*r102_pi/90.;path_add(p,(r102_Pt){-p->radius+p->radius*sin(a),base_y+p->radius*(1-cos(a))});}
  p->final=p->s[p->count-1];path_add(p,(r102_Pt){0.,-1000.});return !p->overflow&&p->final_turn>p->base&&p->final>p->final_turn&&p->count>90;
 }
static inline r102_Pt path_at(const r102_Path*p,double d){
 d=clamp_d(d,0.,p->s[p->count-1]);size_t i=0;
 while(i<p->count && p->s[i]<=d)i++;
 if(i==p->count)return p->p[p->count-1];
 i--;double f=(d-p->s[i])/(p->s[i+1]-p->s[i]);
 return (r102_Pt){p->p[i].x+f*(p->p[i+1].x-p->p[i].x),p->p[i].y+f*(p->p[i+1].y-p->p[i].y)};
}
static inline double path_project(const r102_Path*p,r102_Pt q,double previous){
 double best=INFINITY,pos=previous;
 for(size_t i=0;i+1<p->count;i++){
  if(p->s[i+1]<previous-30||p->s[i]>previous+180)continue;
  double dx=p->p[i+1].x-p->p[i].x,dy=p->p[i+1].y-p->p[i].y,l=p->s[i+1]-p->s[i];
  double lo=max_d(0.,(previous-30-p->s[i])/l),hi=min_d(1.,(previous+180-p->s[i])/l);if(lo>hi)continue;
  double f=clamp_d(((q.x-p->p[i].x)*dx+(q.y-p->p[i].y)*dy)/(l*l),lo,hi);
  double d=r102_distance(q,(r102_Pt){p->p[i].x+f*dx,p->p[i].y+f*dy});if(d<best){best=d;pos=p->s[i]+f*l;}
 }
 return max_d(previous,pos);
}
static inline double path_altitude(const r102_Path*p,double d){
 const double final_alt=r102_elevation+50.-path_at(p,p->final).y*tan(3./r102_deg)/.3048;
 if(d<p->final)return p->start_alt+(final_alt-p->start_alt)*d/p->final;
 return r102_elevation+50.-path_at(p,d).y*tan(3./r102_deg)/.3048;
}
typedef struct {double config_bias_release;double pitch,power,speed,alt,vs,power_i,vertical_i,raw_vs,prev_vs,vs_accel,pred_vs;bool low,bias_hold;} r102_Ref;
static inline r102_Ref r102_energy(r102_Ref r,int confirmed,double alt_ref,double slope,double speed_mps,double altitude,double ias,double rate,double vs,double dt){
 r.alt=alt_ref;
 r.config_bias_release=0.;
 if(!(dt>.001&&dt<.2))return r;
 // Establish the descending reference progressively from the observed level-flight state.
 r.raw_vs=clamp_d(slope*speed_mps+.035*(alt_ref-altitude),-9.5,1.5);
 r.vs+=clamp_d(r.raw_vs-r.vs,-.75*dt,1.5*dt);
 // Filter observed vertical acceleration; use a bounded short-horizon estimate
 // to reduce delayed correction while sink is increasing. Not an aircraft model.
 const double accel=clamp_d((vs-r.prev_vs)/dt,-4.,4.);
 r.vs_accel+=dt/(.8+dt)*(accel-r.vs_accel);r.prev_vs=vs;
 r.pred_vs=vs+1.25*r.vs_accel;
 const double target[]={80.,76.,73.,70.};
 r.speed+=clamp_d(target[(int)clamp_d(confirmed,0,3)]-r.speed,-.35*dt,.35*dt);
 const double err=r.speed-ias,pred=ias+2.*min_d(0.,rate);
 r.low=pred<r.speed-5.;
 // One power loop for speed, one pitch loop for vertical path. The low-energy
 // response overrides both together; freeze integration whenever overridden.
 const double verr=r.vs-r.pred_vs;
 const double nominal=4.5+.50*r.vs+.32*verr;
 const double unbounded=nominal+r.vertical_i;
 // Hold the persistent correction during reference ramp, rapid vertical response,
 // or energy intervention; do not integrate deeper into pitch saturation.
 r.bias_hold=r.low||fabs(r.raw_vs-r.vs)>.3||fabs(r.vs_accel)>.6;
 if(!r.bias_hold&&((unbounded>-4.&&unbounded<10.)||(unbounded<=-4.&&verr>0.)||(unbounded>=10.&&verr<0.)))
  r.vertical_i=clamp_d(r.vertical_i+.035*verr*dt,-4.,4.);
 // In full-flap flight, retire inherited positive bias only when the aircraft
 // is high and sink is insufficient. Retain the existing transient/energy hold.
 if(confirmed==3&&!r.bias_hold&&altitude>alt_ref&&verr<0.&&r.vertical_i>0.){
  r.config_bias_release=min_d(r.vertical_i,min_d(.25,r.vertical_i/8.)*dt);
  r.vertical_i-=r.config_bias_release;
 }
 const double pitch_goal=clamp_d(nominal+r.vertical_i,-4.,10.);
 const double base_power=.56+.025*confirmed+.022*r.vs;
 const double proposed=base_power+.018*err-.025*rate+r.power_i;
 if(!r.low&&proposed>.27&&proposed<.90)r.power_i=clamp_d(r.power_i+.002*err*dt,-.15,.20);
 double p=clamp_d(base_power+.018*err-.025*rate+r.power_i,.27,.90), pitch=pitch_goal;
 if(r.low){p=max_d(p,.78);pitch=min_d(pitch,clamp_d(3.+.6*(pred-r.speed+5.),-3.,3.));}
 r.pitch+=clamp_d(pitch-r.pitch,-1.1*dt,1.1*dt);
 r.power+=clamp_d(p-r.power,-.045*dt,.085*dt);
 return r;
}
#endif
