#ifndef AERIS132_H
#define AERIS132_H
#include "fcu_wire.h"
#include <math.h>
#define A132_REV 132u
#define A132_HELLO 40u
#define A132_ROLE 41u
#define A132_ARM 42u
#define A132_ARM_ACK 43u
#define A132_OBS 44u
#define A132_RESULT 45u
#define A132_STATUS 46u
#define A132_STATUS_REPLY 47u
#define A132_STOP 48u
#define A132_MISSION 1u /* fixed inherited simulator pattern only */
#define A139_REV 139u
#define A139_CAP 0x1390u
#define A139_STREAM_OBSERVE 63u
#define A132_TIMEOUT_MS 150u
#define A132_PARTS 4u
typedef struct {uint32_t token,seq,source,part,last,started,stream_enabled,fault,done;double last_host,last_sim;uint32_t obs_count;uint8_t data[320];} A132Session;
static inline void a132_fault(A132Session*s,uint32_t code){if(!s->fault)s->fault=code;s->stream_enabled=0;}
static inline void a132_expire(A132Session*s,uint32_t now){if(s->stream_enabled&&(now-s->last>=A132_TIMEOUT_MS||(s->part&&now-s->started>=A132_TIMEOUT_MS)))a132_fault(s,1);}
static inline int a132_hello(A132Session*s,const R74Message*m){if(s->token||s->fault||m->kind!=A132_HELLO||!m->token||m->seq||m->len)return 0;s->token=m->token;return 1;}
/* Start the observation transport. Physical command authority is tracked separately. */
static inline int a132_start_stream(A132Session*s,const R74Message*m,uint32_t now){if(!s->token||s->stream_enabled||s->fault||s->seq||s->done||(m->kind!=A132_ARM&&m->kind!=A139_STREAM_OBSERVE)||m->token!=s->token||m->seq||m->len!=4||r73_get(m->data)!=A132_MISSION)return 0;s->stream_enabled=1;s->last=now;return 1;}
/* Source sequence is strictly increasing; all four fragments carry the same identity. */
static inline int a132_accept(A132Session*s,const R74Message*m,uint32_t now){
 a132_expire(s,now);if(!s->stream_enabled||s->fault||s->done)return 0;
 if(m->kind!=A132_OBS||m->token!=s->token||!m->seq||m->seq!=s->seq+1u||m->len!=96u){a132_fault(s,2);return 0;}
 uint32_t source=r73_get(m->data),part=r73_get(m->data+4);
 if(!source||part!=s->part||r73_get(m->data+8)!=4u||r73_get(m->data+12)!=0u||(!part&&source<=s->source)||(part&&source!=s->source)){a132_fault(s,3);return 0;}
 if(!part){s->source=source;s->started=now;}s->seq=m->seq;s->last=now;
 memcpy(s->data+80u*part,m->data+16,80u);
 if(++s->part<4u)return 1;
 s->part=0;return 2;
}
static inline int a132_valid_data(const uint8_t *data){for(unsigned i=0;i<40;i++){double v;memcpy(&v,data+i*8u,8);if(!isfinite(v))return 0;}return 1;}
/* The SDU retains r128 binary64 engineering units without introducing a filter
 * that would change the frozen controller semantics. It validates timestamp and
 * simulator state independently; the FCU revalidates the entire sample. */
static inline double a132_double(const uint8_t*p,unsigned i){double v;memcpy(&v,p+8u*i,8);return v;}
static inline int a132_observation(A132Session*s){
 if(!a132_valid_data(s->data))return 0;
 double h=a132_double(s->data,36),sim=a132_double(s->data,20);
 if(h<0.||sim<0.||a132_double(s->data,37)!=0.||a132_double(s->data,38)!=0.||a132_double(s->data,39)!=1.)return 0;
 if(s->obs_count&&(h<=s->last_host||h-s->last_host>=150.||sim<=s->last_sim||sim-s->last_sim>=.2))return 0;
 s->last_host=h;s->last_sim=sim;s->obs_count++;return 1;
}
#endif
