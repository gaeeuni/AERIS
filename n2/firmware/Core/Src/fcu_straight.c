/* Experimental airborne initialization and heading/altitude hold for the
 * inherited stock MSFS C172 HIL only. Never compile into aircraft hardware.
 * Gains from r117 level capture/inner loop; feedforward from wind09 analysis.
 * No prerecorded sample dependency. Single FCU worker owns this state. */
#include "fcu_straight.h"
#include "aeris132.h"
#include "fcu_math.h"
#include <string.h>
static double v(const uint8_t*d,unsigned i){return a132_double(d,i);}
static int common(const uint8_t*d){
 return a132_valid_data(d)&&v(d,36)>=0&&v(d,20)>=0&&v(d,37)==0&&v(d,38)==0&&v(d,39)==1&&
  v(d,0)>=-90&&v(d,0)<=90&&v(d,1)>=-180&&v(d,1)<=180&&v(d,5)>=0&&v(d,5)<=360&&
  v(d,9)==0&&v(d,19)==0&&fabs(v(d,21)-1)<.001&&v(d,22)==0&&v(d,23)!=0&&
  fabs(v(d,27)-2199)<=10&&fabs(v(d,28)-.211)<=.005&&v(d,31)>=99&&v(d,31)<=100.1&&
  v(d,17)==0&&v(d,34)==0&&v(d,35)==0&&v(d,29)>=0&&v(d,29)<=2&&v(d,30)>=0&&v(d,30)<=2&&
  v(d,15)>=0&&v(d,15)<=100&&v(d,18)>=1800&&v(d,6)>=65&&v(d,6)<=100&&
  v(d,7)>=0&&v(d,7)<=110&&v(d,11)>=55&&v(d,11)<=110&&v(d,2)>=900&&v(d,2)<=1600&&v(d,10)>=300&&
  fabs(v(d,4))<=20&&-v(d,3)>=-8&&-v(d,3)<=18&&fabs(v(d,8))<=12;
}
int a137_admit(const uint8_t*d){return common(d)&&v(d,2)>=1000&&v(d,2)<=1575&&v(d,10)>=500&&
 v(d,6)>=70&&v(d,6)<=95&&fabs(v(d,4))<=10&&fabs(v(d,8))<=5&&-v(d,3)>=-3&&-v(d,3)<=12;}
/* Only the inherited MSFS downwind-entry geometry is supported. No
 * arbitrary routing, terrain/traffic assumptions, or direct-to-final shortcut. */
int a137_return_corridor(const uint8_t*d,uint16_t hold10){
 if(!common(d)||hold10>=3600)return 0;
 r102_Pt pos=r102_position(v(d,0),v(d,1));
 return pos.x>=-2600&&pos.x<=-1800&&pos.y>=-150&&pos.y<=3000&&
  fabs(remainder(hold10/10.-r102_heading-180.,360.))<=5.&&
  fabs(remainder(v(d,5)-r102_heading-180.,360.))<=10.;
}
int a137_approach_ready(const A137Straight*s,const uint8_t*d){
 if(!s->started||s->failed||!s->track||s->level_since<0||s->sim-s->level_since<8.||!a137_return_corridor(d,(uint16_t)lround(s->heading*10.)))return 0;
 r102_Pt pos=r102_position(v(d,0),v(d,1));
 return pos.y>=-150&&pos.y<=250&&v(d,2)>=1475&&v(d,2)<=1525&&v(d,6)>=75&&v(d,6)<=85&&fabs(v(d,4))<=5&&fabs(v(d,8))<=200./60.;
}
static int32_t axis137(double x){return (int32_t)lround(16384.*clamp_d(x,-.5,.5));}
static void emit(FcuLiveOutput*out,const int32_t raw[4]){
 out->stage=3;out->step=6;out->mask=0x71;out->order_lo=0x7651; /* throttle, rudder, aileron, elevator */
 out->raw[0]=raw[0];out->raw[4]=raw[1];out->raw[5]=raw[2];out->raw[6]=raw[3];
}
int a137_straight_step(A137Straight*s,uint32_t source,const uint8_t*d,uint16_t hold10,FcuLiveOutput*out){
 memset(out,0,sizeof *out);out->source=source;
 if(s->failed||!source||!common(d)||hold10>=3600)goto reject;
 double host=v(d,36),sim=v(d,20),pitch=-v(d,3),bank=v(d,4),hdg=v(d,5),ias=v(d,6),vs=v(d,8),alt_err=1500.-v(d,2);
 if(!s->started){
  if(!a137_admit(d))goto reject;
  s->heading=hold10/10.;if(fabs(remainder(hdg-s->heading,360.))>12.)goto reject;
  s->started=1;s->host=host;s->sim=sim;s->source=source;s->pitch=pitch;s->bank=bank;s->hdg=hdg;s->ias=ias;s->trim=v(d,16);
  r102_Pt pos=r102_position(v(d,0),v(d,1));s->x=pos.x;s->y=pos.y;s->level_since=-1.;
  s->vsref=clamp_d(vs,-3.2,5.);s->power=v(d,15)/100.;s->floor=clamp_d(s->power,.5,.6);
  /* Seed integrators from measured trim operating point instead of a ground startup. */
  s->vi=clamp_d(pitch-7.23-.30*s->vsref-.22*(s->vsref-vs),-4.,4.);
  s->pi=clamp_d(s->power-.60-.014*(80.-ias),-.20,.30);
  for(unsigned i=0;i<4;i++)s->match[i]=host;
  s->raw[0]=(int32_t)lround(16383.*s->power);
  s->raw[1]=axis137(-v(d,14));s->raw[2]=axis137(-v(d,12));s->raw[3]=axis137(-v(d,13));
  emit(out,s->raw);return 0;
 }
 double dt=sim-s->sim;
 if(source<=s->source||host<=s->host||host-s->host>=150||!(dt>.001&&dt<.2)||fabs(v(d,16)-s->trim)>.01||hold10!=(uint16_t)lround(s->heading*10.))goto reject;
 if(fabs(v(d,15)-100.*s->raw[0]/16383.)<5.)s->match[0]=host;
 const unsigned input[]={14,12,13};
 for(unsigned i=0;i<3;i++)if(fabs(v(d,input[i])+s->raw[i+1]/16384.)<.10)s->match[i+1]=host;
 if(host-s->match[0]>1000||host-s->match[1]>600||host-s->match[2]>600||host-s->match[3]>600)goto reject;
 s->dp=.6*s->dp+.4*(pitch-s->pitch)/dt;s->db=.6*s->db+.4*(bank-s->bank)/dt;
 s->dh=.6*s->dh+.4*remainder(hdg-s->hdg,360.)/dt;s->di=.85*s->di+.15*(ias-s->ias)/dt;
 const double herr=remainder(hdg-s->heading,360.);if(fabs(herr)>12.)goto reject;
 r102_Pt pos=r102_position(v(d,0),v(d,1));double vx=(pos.x-s->x)/dt,vy=(pos.y-s->y)/dt;
 if(s->track){double k=dt/(.7+dt);s->vx+=k*(vx-s->vx);s->vy+=k*(vy-s->vy);}else{s->vx=vx;s->vy=vy;s->track=1;}
 s->x=pos.x;s->y=pos.y;
 int level=a137_return_corridor(d,hold10)&&hypot(s->vx,s->vy)>5.&&fabs(remainder(atan2(s->vx,s->vy)*180./3.14159265358979323846-180.,360.))<5.&&fabs(alt_err)<=25&&ias>=75&&ias<=85&&fabs(bank)<5&&fabs(vs)<=200./60.&&fabs(herr)<5.;
 if(!level)s->level_since=-1.;else if(s->level_since<0.)s->level_since=sim;
 const double predicted=ias+2.*min_d(s->di,0.);
 const r116_VerticalTarget vt=r116_vertical_target(alt_err,ias,predicted,vs,true);
 const double desired_vs=clamp_d(vt.target,-3.2,5.);
 s->vsref+=clamp_d(desired_vs-s->vsref,-.75*dt,1.5*dt);
 const double verr=s->vsref-vs;double pitch_ref=7.23+.30*s->vsref+.22*verr+s->vi;
 if(predicted>=75.&&((pitch_ref>-2.&&pitch_ref<14.)||(pitch_ref<=-2.&&verr>0.)||(pitch_ref>=14.&&verr<0.)))
  s->vi=clamp_d(s->vi+.025*verr*dt,-4.,4.);
 pitch_ref=clamp_d(7.23+.30*s->vsref+.22*verr+s->vi,-2.,14.);
 s->floor=r115_floor(s->floor,ias,v(d,18),alt_err,vs,dt).value;
 double speed_err=80.-ias,power_ref=.60+.014*speed_err+s->pi;
 if((power_ref>s->floor&&power_ref<1.)||(power_ref<=s->floor&&speed_err>0.)||(power_ref>=1.&&speed_err<0.))s->pi=clamp_d(s->pi+.003*speed_err*dt,-.20,.30);
 power_ref=clamp_d(.60+.014*speed_err+s->pi,s->floor,1.);
 if(predicted<75.){pitch_ref=min_d(pitch_ref,clamp_d(7.+.75*(predicted-75.),1.,7.));power_ref=1.;}
 s->power+=clamp_d(power_ref-s->power,-.06*dt,.12*dt);
 double bank_ref=clamp_d(.55*herr,-15.,15.);
 s->raw[0]=(int32_t)lround(16383.*clamp_d(s->power,0.,1.));
 s->raw[1]=axis137(clamp_d(.015*herr+.006*s->dh,-.12,.12));
 s->raw[2]=axis137(.045*(bank_ref-bank)-.012*s->db);
 s->raw[3]=axis137(-(.05*(pitch_ref-pitch)-.012*s->dp));
 s->host=host;s->sim=sim;s->source=source;s->pitch=pitch;s->bank=bank;s->hdg=hdg;s->ias=ias;
 emit(out,s->raw);return 0;
reject:
 s->failed=1;memset(out,0,sizeof *out);out->source=source;return 1;
}
