#ifndef FCU_EVAL_H
#define FCU_EVAL_H
#include <stdint.h>
/* Historical observation input; result is a comparison digest, not control output. */
void fcu_reset(void);
uint32_t fcu_sample(uint32_t type,uint32_t source,const uint8_t data[320],uint32_t *digest,uint32_t *completed);
/* Last attempted historical comparison and state trace, read-only. No actuator output. */
int fcu_last_diagnostic(uint32_t source, uint32_t out[17]);
/* Simulator intents, atomic per observation; never directly applied by the FCU. */
typedef struct {uint32_t source,stage,step,nav_phase,approach_stage,mask,completed,digest; int32_t raw[11]; uint32_t order_lo,order_hi;} FcuLiveOutput;
/* A marked digest word in a pattern stage-0 result carries pending startup
 * checks. Normal live controller digests retain their existing meaning. */
#define FCU_STARTUP_DIAG UINT32_C(0x80000000)
enum {
 FCU_STARTUP_COMMON=1u<<0, FCU_STARTUP_GROUND=1u<<1, FCU_STARTUP_POWER=1u<<2,
 FCU_STARTUP_SPAWN=1u<<3, FCU_STARTUP_ATTITUDE=1u<<4, FCU_STARTUP_RUDDER=1u<<5,
 FCU_STARTUP_AILERON=1u<<6, FCU_STARTUP_ELEVATOR=1u<<7
};
void fcu_live_reset(void);
void fcu_live_ground_straight_reset(void);
void fcu_live_ground_straight_request_return(void);
/* Simulator-only handoff at the inherited, qualified downwind gate. */
uint32_t fcu_live_join_approach(uint32_t source,const uint8_t data[320],double vc,double va);
uint32_t fcu_live_step(uint32_t source,const uint8_t data[320],FcuLiveOutput *out);
#endif
