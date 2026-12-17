/* AERIS r135: read-only HIL integration, no actuator output. C11. */
#ifndef A135_H
#define A135_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#define A135_REV 135u
#define A135_CAP 0x1350u
#define A135_RESULT 60u
#define A135_STREAM_PATTERN 61u
/* B2 status. UART loss is determined by the receiver from frame freshness. */
#define A139_STATE_NO_OBS 4u
#define A135_TH 0x21u
#define A135_ACK 2u
#define A135_HEALTH_LEN 21u
#define A135_ACK_LEN 11u
#define A135_RAW_MAX 41u
#define A135_WIRE_MAX 43u
#define A135_N1 2u
#define A135_N2 3u
#define A135_N3 4u
#define A135_ZYBO 1u /* new L6 extension, agree with team */
#define A135_STALE 350u
static inline uint16_t a135_u16(const uint8_t*p){return (uint16_t)(p[0]|(uint16_t)p[1]<<8);}
static inline uint32_t a135_u32(const uint8_t*p){return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
static inline int32_t a135_i32(const uint8_t*p){uint32_t v=a135_u32(p);return v<=INT32_MAX?(int32_t)v:-1-(int32_t)(UINT32_MAX-v);}
static inline int32_t a135_i16(const uint8_t*p){uint16_t v=a135_u16(p);return v<=32767?(int32_t)v:(int32_t)v-65536;}
static inline void a135_p16(uint8_t*p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static inline void a135_p32(uint8_t*p,uint32_t v){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i));}
static inline uint16_t a135_crc(const uint8_t*p,size_t n){uint16_t c=65535;while(n--){c^=(uint16_t)*p++<<8;for(unsigned i=0;i<8;i++)c=(uint16_t)((c&0x8000)?(c<<1)^0x1021:c<<1);}return c;}
static inline uint16_t a135_sum(const uint8_t*p,size_t n){uint16_t s=0;while(n--)s=(uint16_t)(s+*p++);return s;}
static inline void a135_seal(uint8_t*p,size_t n){a135_p16(p+n-2,a135_sum(p,n-2));}
static inline size_t a135_cobs(const uint8_t*p,size_t n,uint8_t*out){if(n>A135_RAW_MAX)return 0;size_t k=1,at=0;uint8_t code=1;for(size_t i=0;i<n;i++){if(!p[i]){out[at]=code;at=k++;code=1;}else{out[k++]=p[i];code++;}}out[at]=code;out[k++]=0;return k;}
static inline size_t a135_uncobs(const uint8_t*p,size_t n,uint8_t*out){size_t i=0,k=0;while(i<n){unsigned c=p[i++];if(!c||i+c-1>n||k+c-1>A135_RAW_MAX)return 0;for(unsigned j=1;j<c;j++){if(!p[i])return 0;out[k++]=p[i++];}if(i<n&&c!=255){if(k==A135_RAW_MAX)return 0;out[k++]=0;}}return k;}
typedef struct{uint8_t type,src,dst;uint32_t session,tick;uint16_t seq,flags,len;uint8_t p[21];} A135Therm;
static inline size_t a135_raw(const A135Therm*m,uint8_t*b){if((m->type==A135_TH&&m->len!=21)||(m->type==A135_ACK&&m->len!=11)||(m->type!=A135_TH&&m->type!=A135_ACK))return 0;b[0]=1;b[1]=m->type;b[2]=m->src;b[3]=m->dst;a135_p32(b+4,m->session);a135_p16(b+8,m->seq);a135_p32(b+10,m->tick);a135_p16(b+14,m->len);a135_p16(b+16,m->flags);memcpy(b+18,m->p,m->len);a135_p16(b+18+m->len,a135_crc(b,18+m->len));return 20u+m->len;}
static inline int a135_parse_raw(const uint8_t*b,size_t n,A135Therm*m){if(n<20||b[0]!=1||a135_crc(b,n-2)!=a135_u16(b+n-2))return 0;uint16_t len=a135_u16(b+14);if(n!=20u+len||!((b[1]==A135_TH&&len==21)||(b[1]==A135_ACK&&len==11))||!a135_u32(b+4))return 0;memset(m,0,sizeof *m);m->type=b[1];m->src=b[2];m->dst=b[3];m->session=a135_u32(b+4);m->seq=a135_u16(b+8);m->tick=a135_u32(b+10);m->len=len;m->flags=a135_u16(b+16);memcpy(m->p,b+18,len);if(m->type==A135_TH){if(m->p[8]>4||m->p[20]>4||(!a135_u32(m->p)&&(m->p[8]!=4||a135_u32(m->p+4)))||(m->p[8]==3&&!a135_u32(m->p+4)))return 0;}else if(m->p[0]!=A135_N3||m->p[5]!=A135_TH||m->p[10]>2)return 0;return 1;}
static inline int a135_parse_cobs(const uint8_t*b,size_t n,A135Therm*m){uint8_t raw[A135_RAW_MAX];size_t z=a135_uncobs(b,n,raw);return z&&a135_parse_raw(raw,z,m);}
static inline size_t a135_pack_cobs(const A135Therm*m,uint8_t*b){uint8_t r[A135_RAW_MAX];size_t n=a135_raw(m,r);return n?a135_cobs(r,n,b):0;}
/* L6 extension: A5 B4 | raw TH (41) | sum16; A5 5E | raw ACK (31) | sum16. */
static inline size_t a135_wrap(const A135Therm*m,uint8_t*b){size_t n=a135_raw(m,b+2);if(!n)return 0;b[0]=0xA5;b[1]=(m->type==A135_TH)?0xB4:0x5E;a135_seal(b,n+4);return n+4;}
static inline int a135_unwrap(const uint8_t*b,size_t n,A135Therm*m){if(n<4||b[0]!=0xA5||!((b[1]==0xB4&&n==45)||(b[1]==0x5E&&n==35))||a135_sum(b,n-2)!=a135_u16(b+n-2))return 0;return a135_parse_raw(b+2,n-4,m);}
/* Fixed packet parser. Checksum failure discards the candidate; next sync restarts. */
typedef struct{uint8_t b[45];uint8_t n,want;} A135Fixed;
static inline unsigned a135_len(uint8_t t){switch(t){case 0x5C:return 16;case 0x5D:return 10;case 0xB2:return 37;case 0xB3:return 12;case 0xB4:return 45;case 0x5E:return 35;case 0xB5:return 18;case 0x5F:return 16;case 0xB6:return 16;case 0x59:return 24;default:return 0;}}
static inline int a135_feed(A135Fixed*f,uint8_t b){if(!f->n){if(b==0xA5)f->b[f->n++]=b;return 0;}if(f->n==1){unsigned w=a135_len(b);if(!w){if(b!=0xA5)f->n=0;return 0;}f->want=(uint8_t)w;}f->b[f->n++]=b;if(f->n<f->want)return 0;unsigned n=f->n;f->n=0;return a135_sum(f->b,n-2)==a135_u16(f->b+n-2)?(int)n:-1;}
/* Relay state: original boot/event retained, stale severity 3 retained; ACK not mission approval. */
typedef struct{A135Therm last;uint32_t stamp,tx;uint16_t seq,upseq,ackseq;uint8_t have,dirty,tries,acked;} A135Relay;
static inline int a135_relay_rx(A135Relay*r,const A135Therm*m,uint32_t now){if(m->type!=A135_TH)return -1;if(r->have&&m->session==r->last.session){uint16_t delta=(uint16_t)(m->seq-r->upseq);if(!delta||delta>=32768)return 1;}int change=!r->have||m->p[8]!=r->last.p[8]||a135_u32(m->p)!=a135_u32(r->last.p)||a135_u32(m->p+4)!=a135_u32(r->last.p+4);/* do not overwrite a latched event with a normal packet during this test run */
 if(r->have&&r->last.p[8]==3&&m->p[8]!=3){a135_p16(r->last.p+11,0);return 0;}
 r->last=*m;r->upseq=m->seq;r->stamp=now;r->have=1;if(change){r->dirty=1;r->tries=0;r->acked=0;}return 0;}
static inline void a135_ack(A135Therm*a,const A135Therm*m,uint8_t src,uint8_t dst,uint32_t session,uint16_t seq,uint32_t now,uint8_t result){memset(a,0,sizeof *a);a->type=A135_ACK;a->src=src;a->dst=dst;a->session=session;a->seq=seq;a->tick=now;a->flags=1;a->len=11;a->p[0]=A135_N3;memcpy(a->p+1,m->p,4);a->p[5]=A135_TH;memcpy(a->p+6,m->p+4,4);a->p[10]=result;}
static inline void a135_relay_ack(A135Relay*r,const A135Therm*a){if(r->have&&a->type==A135_ACK&&a->p[10]<2&&a135_u32(a->p+1)==a135_u32(r->last.p)&&a135_u32(a->p+6)==a135_u32(r->last.p+4))r->acked=1;}
static inline void a135_snapshot(const A135Relay*r,A135Therm*m,uint32_t now){if(r->have){*m=r->last;uint32_t dt=now-r->stamp;uint32_t age=a135_u16(m->p+18);a135_p16(m->p+18,(uint16_t)(dt>=65535u-age?65535u:age+dt));if(dt>=A135_STALE){a135_p16(m->p+11,0);if(m->p[8]!=3)m->p[8]=4;}}else{memset(m,0,sizeof *m);m->type=A135_TH;m->len=21;m->p[8]=4;m->p[20]=4;}}
static inline int a135_relay_due(A135Relay*r,A135Therm*m,uint8_t src,uint8_t dst,uint32_t session,uint32_t now){unsigned retry=r->have&&r->last.p[8]==3&&!r->acked&&r->tries<4;if(!r->dirty&&now-r->tx<(retry?50u:100u))return 0;a135_snapshot(r,m,now);m->src=src;m->dst=dst;m->session=session;m->seq=r->seq++;m->tick=now;m->flags=(a135_u16(m->p+11)?1u:0u)|((m->p[13]&2)?2u:0u)|(retry?4u:0u);r->tx=now;r->dirty=0;if(retry)r->tries++;return 1;}
/* Live pattern authority: physical L6 session binding, no PC grant. CRC plus existing sum.
 * B6 challenge, 59 response. Counter monotonic within session; no auto rearm after loss. */
typedef struct{uint32_t token,next,challenge[3],stamp[3],counter;uint8_t count,have;} A135Lease;
/* Three slots at a minimum 50 ms interval cover the existing 150 ms
 * validation window, even when MISSION is published early for a panel ACK. */
static inline int a135_challenge_due(const A135Lease *l,uint32_t token,uint32_t now)
{
 return token && (l->token!=token || !l->count || now-l->stamp[0]>=50u);
}
static inline void a135_challenge(A135Lease*l,uint32_t token,uint32_t now,uint8_t flags,uint8_t seq,uint8_t*b){if(l->token!=token){memset(l,0,sizeof *l);l->token=token;}for(unsigned i=2;i>0;i--){l->challenge[i]=l->challenge[i-1];l->stamp[i]=l->stamp[i-1];}l->challenge[0]=++l->next;l->stamp[0]=now;if(l->count<3)l->count++;memset(b,0,16);b[0]=0xA5;b[1]=0xB6;b[2]=seq;b[3]=flags;a135_p32(b+4,token);a135_p32(b+8,l->challenge[0]);a135_p16(b+12,a135_crc(b,12));a135_seal(b,16);}
static inline int a135_bound(A135Lease*l,const uint8_t*b,uint32_t now){if(!l->token||b[0]!=0xA5||b[1]!=0x59||a135_u32(b+8)!=l->token||a135_crc(b,20)!=a135_u16(b+20)||a135_sum(b,22)!=a135_u16(b+22))return 0;uint32_t c=a135_u32(b+12),seq=a135_u32(b+16);int recent=0;for(unsigned i=0;i<l->count;i++)if(c==l->challenge[i]&&now-l->stamp[i]<150)recent=1;if(!recent||!seq||(l->have&&seq<=l->counter))return 0;l->counter=seq;l->have=1;return 1;}
static inline void a135_panel_bound(uint8_t*b,const uint8_t*p,uint32_t token,uint32_t challenge,uint32_t counter){memcpy(b,p,8);b[1]=0x59;a135_p32(b+8,token);a135_p32(b+12,challenge);a135_p32(b+16,counter);a135_p16(b+20,a135_crc(b,20));a135_seal(b,24);}
/* Shadow mission only. No control outputs. PANEL event IDs preserve Uno wire protocol. */
enum{A135_IDLE=0,A135_PATTERN=1,A135_STRAIGHT=2,A135_DIVERT=3};
typedef struct{uint32_t panel_stamp,obs_stamp,vision_stamp;uint8_t panel_have,panel_ok,obs_have,vision_have,pseq,ev,ack,result,page,mode,ready,active,airborne,runway,divert;uint16_t frame,hdg10,hold10;int32_t x,y;int16_t filtered_px10;uint8_t entry;} A135Shadow;
static inline void a135_tick(A135Shadow*s,uint32_t now){if(!s->panel_have||!s->panel_ok||now-s->panel_stamp>=150||!s->obs_have||now-s->obs_stamp>=150){s->ready=s->active=0;}if(!s->obs_have||now-s->obs_stamp>=150||!s->runway||!s->vision_have||now-s->vision_stamp>=150){s->filtered_px10=0;s->vision_have=0;}}
static inline void a135_panel(A135Shadow*s,const uint8_t*b,uint32_t now){a135_tick(s,now);if(s->panel_have&&now-s->panel_stamp<150){uint8_t d=(uint8_t)(b[2]-s->pseq);if(!d||d>=128)return;}int resync=!s->panel_have||!s->panel_ok||now-s->panel_stamp>=150;s->panel_have=1;s->panel_stamp=now;s->pseq=b[2];s->panel_ok=(b[3]&1)!=0;if(!s->panel_ok){s->ready=s->active=0;s->ev=b[5];return;}if(resync){s->ev=b[5];return;}if(!b[5]||b[5]==s->ev)return;s->ev=s->ack=b[5];s->result=2;switch(b[6]){case 1:if(s->active||s->ready){s->active=s->ready=0;s->result=1;}else if(s->obs_have&&now-s->obs_stamp<150){s->mode=s->airborne?A135_STRAIGHT:A135_PATTERN;s->ready=1;s->result=1;}break;case 2:if(!s->active){s->ready=0;s->mode=s->airborne?A135_STRAIGHT:A135_PATTERN;s->result=1;}break;case 3:if(s->ready&&!s->active&&s->obs_have&&now-s->obs_stamp<150){s->active=1;s->hold10=s->hdg10;s->divert=0;s->result=1;}break;case 4:/* stop shadow mission; Zybo may separately request a diversion on thermal event */s->active=s->ready=0;s->result=1;break;case 5:s->page=(s->page+1)&3;s->result=1;break;default:break;}}
static inline void a135_vision(A135Shadow*s,const uint8_t*b,uint32_t now){if(!s->obs_have||now-s->obs_stamp>=150||!s->runway||!(b[3]&1)||b[4]<70||b[4]>100||a135_i16(b+6)==-32768){s->vision_have=0;s->filtered_px10=0;return;}uint16_t frame=a135_u16(b+12);if(s->vision_have){uint16_t d=(uint16_t)(frame-s->frame);if(!d||d>=32768)return;}int32_t px=a135_i16(b+6)*3200/32767;if(px>400)px=400;if(px< -400)px=-400;if(px>=-30&&px<=30)px=0;s->filtered_px10=(int16_t)((3*(int32_t)s->filtered_px10+px)/4);s->frame=frame;s->vision_stamp=now;s->vision_have=1;}
/* Shadow only: distance to three provisional local simulator entry labels. No path or control. */
static inline uint8_t a135_entry(int32_t x,int32_t y){static const int32_t pts[3][2]={{-2200,0},{-1400,-3000},{0,-3000}};uint8_t best=0;int64_t dmin=INT64_MAX;for(unsigned i=0;i<3;i++){int64_t dx=(int64_t)x-pts[i][0],dy=(int64_t)y-pts[i][1];if(dx>2000000||dx< -2000000||dy>2000000||dy< -2000000)return 0;int64_t d=dx*dx+dy*dy;if(d<dmin){dmin=d;best=(uint8_t)(i+1);}}return best;}
#endif
