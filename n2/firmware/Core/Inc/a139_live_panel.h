#ifndef A139_LIVE_PANEL_H
#define A139_LIVE_PANEL_H
#include "a135.h"

static inline void a139_live_panel(A135Shadow *s,const uint8_t *frame,uint32_t now,
                                    uint8_t live_mode,int ground_straight,int airborne_admitted)
{
 const uint8_t previous=s->ack;
 a135_panel(s,frame,now);
 /* Only a fresh accepted ARM/AUTO can prepare or start live control. */
 if(s->ack==previous||s->result!=1||!s->ready||!live_mode||
    (frame[6]!=1&&frame[6]!=3))return;
 if(ground_straight&&frame[6]==1&&!s->airborne)s->mode=A135_STRAIGHT;
 if(s->mode!=live_mode||(s->mode==A135_STRAIGHT&&(ground_straight?s->airborne:!airborne_admitted))){
  s->ready=s->active=0;
  s->result=2;
 }
}
#endif
