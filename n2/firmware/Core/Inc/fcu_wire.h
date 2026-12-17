#ifndef FCU_WIRE_H
#define FCU_WIRE_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
static inline uint16_t r73_crc(const uint8_t *p,size_t n){uint16_t c=0xffff;while(n--){c^=(uint16_t)*p++<<8;for(unsigned j=0;j<8;j++)c=(uint16_t)((c&0x8000)?(c<<1)^0x1021:c<<1);}return c;}
static inline uint32_t r73_get(const uint8_t*p){return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
static inline void r73_put(uint8_t*p,uint32_t v){for(unsigned j=0;j<4;j++)p[j]=(uint8_t)(v>>(8*j));}
#define R74_MAGIC 0x34375241u
#define R74_MAX_PAYLOAD 96u
#define R74_MAX_RAW 118u
#define R74_MAX_WIRE 120u
typedef struct {uint32_t kind,token,seq,len;uint8_t data[R74_MAX_PAYLOAD];} R74Message;
static inline size_t r74_pack(uint32_t kind,uint32_t token,uint32_t seq,const uint8_t*p,uint32_t len,uint8_t*out){if(len>R74_MAX_PAYLOAD)return 0;uint8_t raw[R74_MAX_RAW];r73_put(raw,R74_MAGIC);r73_put(raw+4,kind);r73_put(raw+8,token);r73_put(raw+12,seq);r73_put(raw+16,len);if(len)memcpy(raw+20,p,len);uint16_t crc=r73_crc(raw,20+len);raw[20+len]=(uint8_t)crc;raw[21+len]=(uint8_t)(crc>>8);size_t k=1,at=0;uint8_t code=1;for(size_t j=0;j<22u+len;j++){if(!raw[j]){out[at]=code;at=k++;code=1;}else{out[k++]=raw[j];code++;}}out[at]=code;out[k++]=0;return k;}
static inline int r74_unpack(const uint8_t*in,size_t n,R74Message*m){uint8_t raw[R74_MAX_RAW];size_t i=0,k=0;if(n<23||n>=R74_MAX_WIRE)return 0;while(i<n){unsigned code=in[i++];if(!code||i+code-1>n||k+code-1>sizeof raw)return 0;for(unsigned j=1;j<code;j++){if(!in[i])return 0;raw[k++]=in[i++];}if(i<n){if(k>=sizeof raw)return 0;raw[k++]=0;}}if(k<22||r73_get(raw)!=R74_MAGIC)return 0;uint32_t len=r73_get(raw+16);if(len>R74_MAX_PAYLOAD||k!=22u+len||r73_crc(raw,k-2)!=((uint16_t)raw[k-2]|(uint16_t)raw[k-1]<<8))return 0;m->kind=r73_get(raw+4);m->token=r73_get(raw+8);m->seq=r73_get(raw+12);m->len=len;memcpy(m->data,raw+20,len);return 1;}
/* Offline numerical replay. No live command path. */
#define R126_HELLO 24u
#define R126_ROLE 25u
#define R126_FRAGMENT 26u
#define R126_REPLY 27u
#define R126_MODE 7u
#define R126_REV 126u
#define R126_GAP 1500u
typedef struct {
 uint32_t token,seq,last,fault,stage,part,source,last_source,samples;
} R126Wire;
static inline void r126_expire(R126Wire*s,uint32_t now){
 if(s->token&&now-s->last>=R126_GAP&&!s->fault)s->fault=1;
}
static inline int r126_begin(R126Wire*s,const R74Message*m,uint32_t now){
 if(s->token||s->fault||m->kind!=R126_HELLO||!m->token||m->seq||m->len)return 0;
 s->token=m->token;s->last=now;return 1;
}
/* 1 partial, 2 complete, 0 rejected. */
static inline int r126_accept(R126Wire*s,const R74Message*m,uint32_t now){
 r126_expire(s,now);if(s->fault)return 0;
 if(m->kind!=R126_FRAGMENT||!s->token||m->token!=s->token||
    !m->seq||m->seq!=s->seq+1u||m->len!=96u){s->fault=2;return 0;}
 uint32_t source=r73_get(m->data),type=r73_get(m->data+4),part=r73_get(m->data+8);
 if(!source||type!=s->stage||part!=s->part||r73_get(m->data+12)!=4u||
   (part&&source!=s->source)||
   (!part&&(source<s->last_source||
    (source==s->last_source&&(type!=2u||s->samples!=0u))))){
  s->fault=3;return 0;}
 s->seq=m->seq;s->last=now;s->source=source;s->part++;
 if(s->part<4u)return 1;
 s->part=0;s->last_source=source;
 if(s->stage<2u)s->stage++;else s->samples++;
 return 2;
}
#endif
