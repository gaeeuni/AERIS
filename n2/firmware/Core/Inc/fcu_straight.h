#ifndef FCU_STRAIGHT_H
#define FCU_STRAIGHT_H
#include <stdint.h>
#include "fcu_eval.h"
/* Experimental simulator feedback only, no hardware actuator interface. */
typedef struct {
 double heading,host,sim,pitch,bank,hdg,ias,dp,db,dh,di,trim;
 double vi,pi,power,floor,vsref,match[4];
 double x,y,vx,vy,level_since;
 uint8_t track;
 int32_t raw[4];
 uint32_t source;
 uint8_t started,failed;
} A137Straight;
int a137_return_corridor(const uint8_t *data,uint16_t hold10);
int a137_approach_ready(const A137Straight *s,const uint8_t *data);
int a137_admit(const uint8_t *data);
int a137_straight_step(A137Straight *s,uint32_t source,const uint8_t *data,
                       uint16_t hold10,FcuLiveOutput *out);
#endif
