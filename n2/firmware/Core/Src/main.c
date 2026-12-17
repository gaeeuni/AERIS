#define ROLE_ID 2u
/* r139 simulator-only FCU. FreeRTOS worker is sole UART TX owner. */
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "aeris132.h"
#include "a135.h"
#if ROLE_ID == 2u
#include "fcu_math.h"
#include "fcu_eval.h"
#include "a137.h"
#include "a139_observation.h"
#include "a139_result_retry.h"
#include "a139_live_panel.h"
#include "fcu_straight.h"
#endif
#define RING 1024u
UART_HandleTypeDef huart1, huart2, huart3;
static TaskHandle_t worker;
static A132Session session;
static A135Relay thermal;
static uint32_t tx_errors,diag_errors,relay_session=0x13500000u+ROLE_ID;
static uint16_t ackseq;
typedef struct {uint8_t byte,buf[RING],frame[R74_MAX_WIRE-1];volatile uint16_t head,tail;volatile uint32_t errors;uint32_t used,discard;} Rx;
static Rx rx1,rx2,rx3;
#if ROLE_ID == 2u
static A135Shadow shadow;
static A139Observation instruments;
static A139ResultCache result_cache;
static A135Fixed l6;
static A135Lease lease;
static uint8_t challenge_seq,live_enabled,live_started,ground_straight;
static uint8_t straight_admissible,joined,thermal_pending;
static A137Straight straight;
static uint32_t thermal_started,thermal_boot,thermal_event;
static uint8_t return_requested;
static int mode_matches(void){return live_enabled && live_enabled==shadow.mode;}
static FcuLiveOutput last_out;
static uint8_t state_seq,mission_seq,position_seq;
static uint32_t last_pub;
static uint8_t pub_dirty;
static uint16_t proposed_entry;
static uint32_t proposal_boot,proposal_event;
static uint32_t proposal_stamp;
#endif
void SystemClock_Config(void);static void MX_GPIO_Init(void);
static Rx *which(UART_HandleTypeDef*h){return h->Instance==USART1?&rx1:h->Instance==USART2?&rx2:&rx3;}
static void arm_rx(UART_HandleTypeDef*h,Rx*r){if(HAL_UART_Receive_IT(h,&r->byte,1)!=HAL_OK)r->errors++;}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef*h){Rx*r=which(h);uint16_t n=(r->head+1u)&(RING-1u);if(n==r->tail)r->errors++;else{r->buf[r->head]=r->byte;__DMB();r->head=n;}arm_rx(h,r);}
void HAL_UART_ErrorCallback(UART_HandleTypeDef*h){which(h)->errors++;/* HAL may abort RX on overrun; restart in worker. */}
static void repair(UART_HandleTypeDef*h,Rx*r){if(h->RxState==HAL_UART_STATE_READY){__HAL_UART_CLEAR_OREFLAG(h);arm_rx(h,r);}}
static int tx(UART_HandleTypeDef*h,const uint8_t*p,size_t n){if(!n||HAL_UART_Transmit(h,(uint8_t*)p,(uint16_t)n,10)!=HAL_OK){if(h==&huart2)tx_errors++;else diag_errors++;return 0;}return 1;}
static int send(UART_HandleTypeDef*h,uint32_t kind,uint32_t token,uint32_t seq,const uint8_t*p,uint32_t len){uint8_t frame[R74_MAX_WIRE];return tx(h,frame,r74_pack(kind,token,seq,p,len,frame));}
static void reply_words(uint32_t kind,uint32_t token,uint32_t seq,const uint32_t*w,unsigned n){uint8_t p[96];for(unsigned i=0;i<n;i++)r73_put(p+i*4u,w[i]);(void)send(&huart2,kind,token,seq,p,n*4u);}
#if ROLE_ID == 2u
static void reply_sample(uint32_t kind,const R74Message *m,const uint32_t *w,unsigned n)
{
 uint8_t payload[R74_MAX_PAYLOAD];
 for(unsigned i=0;i<n;i++)r73_put(payload+i*4u,w[i]);
 a139_cache_result(&result_cache,kind,m->token,m->seq,xTaskGetTickCount(),payload,n*4u);
 (void)tx(&huart2,result_cache.wire+1,result_cache.length);
}
#endif
static void thermal_tx(UART_HandleTypeDef*h,const A135Therm*m,int wrapped){uint8_t b[46];size_t n=wrapped?a135_wrap(m,b):a135_pack_cobs(m,b);(void)tx(h,b,n);}
static void thermal_in(const A135Therm*m,unsigned port,uint32_t now){
#if ROLE_ID == 1u
 if(port==3&&m->src==A135_N3&&m->dst==A135_N1&&m->type==A135_TH&&a135_u32(m->p)==m->session){int r=a135_relay_rx(&thermal,m,now);if(r>=0&&(m->flags&4)){A135Therm a;a135_ack(&a,m,A135_N1,A135_N3,relay_session,ackseq++,now,(uint8_t)r);thermal_tx(&huart3,&a,0);}return;}
 if(port==1&&m->src==A135_N2&&m->dst==A135_N1&&m->type==A135_ACK){a135_relay_ack(&thermal,m);return;}
#else
 if(port==1&&m->src==A135_N1&&m->dst==A135_N2&&m->type==A135_TH){int r=a135_relay_rx(&thermal,m,now);if(r>=0&&(m->flags&4)){A135Therm a;a135_ack(&a,m,A135_N2,A135_N1,relay_session,ackseq++,now,(uint8_t)r);thermal_tx(&huart1,&a,0);}if(thermal.dirty)pub_dirty=1;return;}
 if(port==3&&m->src==A135_ZYBO&&m->dst==A135_N2&&m->type==A135_ACK){a135_relay_ack(&thermal,m);return;}
#endif
 diag_errors++;
}
static void guard(uint32_t now){a132_expire(&session,now);if(rx1.errors||rx2.errors||tx_errors)a132_fault(&session,4);
#if ROLE_ID == 2u
 a135_tick(&shadow,now);if(session.fault||!session.stream_enabled){shadow.active=shadow.ready=0;shadow.obs_have=0;shadow.runway=0;shadow.vision_have=0;shadow.filtered_px10=0;}if(rx3.errors){shadow.active=shadow.ready=0;shadow.panel_have=0;shadow.vision_have=0;}if(live_started&&!session.done&&!shadow.active)a132_fault(&session,9);
#endif
}
#if ROLE_ID == 2u
static uint16_t ui16(double x){return (uint16_t)clamp_d(x,0.,65535.);}
static uint16_t si16(double x){return (uint16_t)(int16_t)clamp_d(x,-32768.,32767.);}
static uint32_t si32(double x){return (uint32_t)(int32_t)clamp_d(x,-2147483648.,2147483647.);}
static void observe(uint32_t now){double lat=a132_double(session.data,0),lon=a132_double(session.data,1),h=a132_double(session.data,5);r102_Pt pos=r102_position(lat,lon);
 shadow.x=(int32_t)clamp_d(pos.x,-1000000.,1000000.);shadow.y=(int32_t)clamp_d(pos.y,-1000000.,1000000.);
 shadow.hdg10=(uint16_t)((unsigned)lround(fmod(fmod(h,360.)+360.,360.)*10.)%3600u);straight_admissible=(uint8_t)a137_admit(session.data);shadow.airborne=a132_double(session.data,9)==0.;
 shadow.runway=!shadow.airborne&&a132_double(session.data,9)==1.&&a132_double(session.data,10)>=-5.&&a132_double(session.data,10)<=10.&&r108_on_pavement(pos.x,pos.y);
 shadow.obs_have=1;shadow.obs_stamp=now;a135_tick(&shadow,now);
}
static void fixed_in(const uint8_t*b,unsigned n,uint32_t now){if(b[1]==0x5C&&n==16){a135_vision(&shadow,b,now);return;}
 if(b[1]==0x5D&&n==10)return; /* legacy panel is never authority */
 if(b[1]==0x59&&n==24){if(a135_bound(&lease,b,now)){
 a139_live_panel(&shadow,b,now,live_enabled,ground_straight,straight_admissible);
 pub_dirty=1;}else diag_errors++;return;}
 if(b[1]==0x5E&&n==35){A135Therm m;if(a135_unwrap(b,n,&m))thermal_in(&m,3,now);else diag_errors++;return;}
 /* 5F diagnostic diversion proposal: only match original cooling event; no authority or command. */
 if(b[1]==0x5F&&n==16){A135Therm m;a135_snapshot(&thermal,&m,now);if(b[3]>=1&&b[3]<=3&&m.p[8]==3&&a135_u32(b+4)==a135_u32(m.p)&&a135_u32(b+8)==a135_u32(m.p+4)){proposed_entry=b[3];proposal_boot=a135_u32(b+4);proposal_event=a135_u32(b+8);proposal_stamp=now;if(!live_enabled&&shadow.active&&shadow.mode==A135_STRAIGHT)shadow.divert=1;pub_dirty=1;}return;}
}
static void publish(uint32_t now){if(!pub_dirty&&now-last_pub<50u)return;last_pub=now;pub_dirty=0;A135Therm t;a135_snapshot(&thermal,&t,now);uint8_t b[37]={0xA5,0xB2,state_seq++};int valid=a139_observation_fresh(&instruments,&session,now);
 /* HIL bit means observation transport, never actuator authority. 0x80 marks temp valid (new optional bit). */
 b[3]=(valid?7u:0u)|(t.p[8]==3?8u:0u)|((a135_u16(t.p+11)&1)?0x80u:0u);
 if(valid){a135_p16(b+4,ui16(a132_double(instruments.data,6)*10));a135_p32(b+6,si32(a132_double(instruments.data,2)));a135_p16(b+10,shadow.hdg10);a135_p16(b+12,ui16(a132_double(instruments.data,7)*10));a135_p16(b+14,si16(a132_double(instruments.data,8)*60));a135_p32(b+16,1500);a135_p16(b+20,si16(-a132_double(instruments.data,3)*10));a135_p16(b+22,si16(-a132_double(instruments.data,4)*10));a135_p16(b+24,ui16(a132_double(instruments.data,18)));b[34]=(uint8_t)clamp_d((a132_double(instruments.data,32)+a132_double(instruments.data,33))*0.5*57.2957795,0,30);}
 a135_p16(b+26,(a135_u16(t.p+11)&1)?(uint16_t)(int16_t)(a135_i16(t.p+14)/10):0x8000u);b[28]=live_started&&shadow.active&&!session.fault?3u:(mode_matches()&&shadow.ready?2u:1u);if(b[28]==3){b[29]=last_out.nav_phase==8?3u:1u;b[30]=last_out.nav_phase==8?3u:1u;}b[31]=shadow.divert?1u:0u;b[32]=shadow.divert?1u:0u;b[33]=t.p[8]==3?1u:!valid?A139_STATE_NO_OBS:0u;a135_seal(b,sizeof b);(void)tx(&huart3,b,sizeof b);
 uint8_t m[12]={0xA5,0xB3,mission_seq++,0,0,0,0,0,0,0,0,0};m[3]=valid&&shadow.panel_have&&shadow.panel_ok&&now-shadow.panel_stamp<150u&&!session.fault?(live_started&&shadow.active?3u:(mode_matches()&&shadow.ready?2u:1u)):0u;/* actual authority only, never shadow ready/active */m[4]=shadow.divert?7u:(live_started?(uint8_t)(last_out.step>7?6:last_out.step):0u);m[5]=t.p[8]==3?2u:t.p[8]==2||t.p[8]==4?1u:0u;m[6]=t.p[8];m[7]=shadow.page;m[8]=shadow.ack;m[9]=shadow.result;a135_seal(m,sizeof m);(void)tx(&huart3,m,sizeof m);
 /* B5 diagnostic local simulator coordinates, not operational navigation. */
 uint8_t p[18]={0xA5,0xB5,position_seq++,0};p[3]=(valid?1u:0u)|(shadow.airborne?2u:0u)|(shadow.runway?4u:0u)|(shadow.active?8u:0u)|((shadow.mode==A135_STRAIGHT)?16u:0u)|(shadow.divert?32u:0u);a135_p32(p+4,(uint32_t)shadow.x);a135_p32(p+8,(uint32_t)shadow.y);a135_p16(p+12,shadow.hold10);a135_p16(p+14,(uint16_t)shadow.filtered_px10);a135_seal(p,sizeof p);(void)tx(&huart3,p,sizeof p);
}
static void publish_challenge(uint32_t now)
{
 if(!a135_challenge_due(&lease,session.token,now))return;
 uint8_t ch[16];
 uint8_t flags=(uint8_t)((a139_observation_fresh(&instruments,&session,now)?1u:0u)|
                        (live_enabled==A137_MODE_PATTERN?2u:0u)|
                        (live_enabled==A137_MODE_STRAIGHT?4u:0u));
 a135_challenge(&lease,session.token,now,flags,challenge_seq++,ch);
 (void)tx(&huart3,ch,sizeof ch);
}
#endif
static void dispatch(const R74Message*m,unsigned port,uint32_t now){guard(now);
#if ROLE_ID == 2u
 if(port==2&&m->kind==A139_RETRY_RESULT){
  if(a139_take_cached_result(&result_cache,&session,m,now))
   (void)tx(&huart2,result_cache.wire,result_cache.length+1);
  return;
 }
#endif
 if(port==2&&m->kind==A132_STATUS&&m->token&&m->len==0){uint32_t w[]={ROLE_ID,A139_REV,session.token,session.seq,session.source,session.stream_enabled,session.fault,session.done,rx1.errors,rx2.errors,tx_errors,rx3.errors,uxTaskGetStackHighWaterMark(worker),xPortGetMinimumEverFreeHeapSize(),A139_GROUND_STRAIGHT_CAP};reply_words(A132_STATUS_REPLY,m->token,m->seq,w,15);return;}
 if(port==2&&m->kind==A132_STOP&&m->token==session.token&&m->len==0){a132_fault(&session,8);return;}
 if(port==2&&m->kind==A132_HELLO){if(!a132_hello(&session,m)){a132_fault(&session,2);return;}relay_session=m->token;uint32_t w[]={ROLE_ID,A139_REV,64000000u,460800u,230400u};reply_words(A132_ROLE,m->token,0,w,5);return;}
 /* Legacy ARM and OBSERVE open transport only. */
 if(port==2&&(m->kind==A132_ARM||m->kind==A139_STREAM_OBSERVE||m->kind==A135_STREAM_PATTERN||m->kind==A137_STREAM_STRAIGHT||m->kind==A139_STREAM_STRAIGHT_GROUND)){R74Message req=*m;req.kind=A139_STREAM_OBSERVE;if(!a132_start_stream(&session,&req,now)){a132_fault(&session,5);return;}ground_straight=m->kind==A139_STREAM_STRAIGHT_GROUND;live_enabled=(m->kind==A135_STREAM_PATTERN)?A137_MODE_PATTERN:(m->kind==A137_STREAM_STRAIGHT||ground_straight)?A137_MODE_STRAIGHT:0;uint32_t w[]={ROLE_ID,A132_MISSION};reply_words(A132_ARM_ACK,m->token,0,w,2);return;}
 if(port!=(ROLE_ID==1u?2u:1u)){a132_fault(&session,2);return;}
 int r=a132_accept(&session,m,now);if(!r)return;
#if ROLE_ID == 1u
 if(r==2&&!a132_observation(&session)){a132_fault(&session,6);return;}(void)send(&huart1,A132_OBS,m->token,m->seq,m->data,m->len);
#else
 if(r==2){if(!a132_observation(&session)){a132_fault(&session,6);return;}a139_commit_observation(&instruments,&session,now);observe(now);guard(now);
 if(mode_matches()&&shadow.active&&!session.fault){
 if(!live_started){live_started=1;if(ground_straight)fcu_live_ground_straight_reset();else if(live_enabled==A137_MODE_PATTERN)fcu_live_reset();else memset(&straight,0,sizeof straight);}
 uint32_t start=DWT->CYCCNT,code=0;
 if(ground_straight){
  A135Therm t;a135_snapshot(&thermal,&t,now);
  if(!thermal_pending&&t.p[8]==3){
   if(!shadow.airborne)code=10;
   else {thermal_pending=1;thermal_started=now;thermal_boot=a135_u32(t.p);thermal_event=a135_u32(t.p+4);}
  }
  if(thermal_pending&&!return_requested){
   if(!thermal_boot||!thermal_event)code=10;
   else if(proposal_boot==thermal_boot&&proposal_event==thermal_event&&now-proposal_stamp<350u){
    if(proposed_entry==1){return_requested=1;shadow.divert=1;fcu_live_ground_straight_request_return();}
    else code=10;
   }else if(now-thermal_started>=350u)code=10;
  }
  if(!code)code=fcu_live_step(session.source,session.data,&last_out);
  else {memset(&last_out,0,sizeof last_out);last_out.source=session.source;}
 }
 else if(live_enabled==A137_MODE_PATTERN||joined)code=fcu_live_step(session.source,session.data,&last_out);
 else {
  code=a137_straight_step(&straight,session.source,session.data,shadow.hold10,&last_out);
  A135Therm t;a135_snapshot(&thermal,&t,now);
  if(!thermal_pending&&t.p[8]==3){thermal_pending=1;thermal_started=now;thermal_boot=a135_u32(t.p);thermal_event=a135_u32(t.p+4);}
  if(!code&&thermal_pending){
   /* N3 declares the event; Zybo decides. Do not treat a checksum-valid but
    * unmatched or out-of-corridor proposal as an authorized route. */
   if(!thermal_boot||!thermal_event||!a137_return_corridor(session.data,shadow.hold10))code=10;
   else if(!return_requested&&proposal_boot==thermal_boot&&proposal_event==thermal_event&&now-proposal_stamp<350u){
    if(proposed_entry==1){return_requested=1;shadow.divert=1;}else code=10;
   }else if(!return_requested&&now-thermal_started>=350u)code=10;
   if(!code&&return_requested&&a137_approach_ready(&straight,session.data)){
    if(fcu_live_join_approach(session.source,session.data,straight.vx,straight.vy))code=10;
    else joined=1;
   }else if(!code&&return_requested&&(straight.y< -150.||now-thermal_started>=120000u))code=10;
  }
 }
 uint32_t cycles=DWT->CYCCNT-start;guard(xTaskGetTickCount());if(code)a132_fault(&session,code==10?10:6);if(session.fault){shadow.ready=shadow.active=0;last_out.mask=0;last_out.completed=0;}
 uint32_t w[24]={last_out.source,session.fault,last_out.stage,last_out.step,last_out.nav_phase,last_out.approach_stage,last_out.mask,last_out.completed,last_out.digest,cycles,session.stream_enabled};for(unsigned i=0;i<11;i++)w[11+i]=(uint32_t)last_out.raw[i];w[22]=last_out.order_lo;w[23]=last_out.order_hi;if(session.fault){w[6]=w[10]=0;memset(w+11,0,52);}if(last_out.completed){session.done=1;session.stream_enabled=0;shadow.ready=shadow.active=0;w[10]=0;}
 reply_sample(live_enabled==A137_MODE_STRAIGHT?A137_RESULT:A132_RESULT,m,w,24);return;
 }
 A135Therm t;a135_snapshot(&thermal,&t,now);uint32_t w[12]={session.source,session.fault,shadow.mode,shadow.active,shadow.hold10,shadow.runway,(uint32_t)(int32_t)shadow.filtered_px10,t.p[8],a135_u32(t.p),a135_u32(t.p+4),shadow.divert,(proposal_boot==a135_u32(t.p)&&proposal_event==a135_u32(t.p+4)&&now-proposal_stamp<350u)?proposed_entry:0u};reply_sample(A135_RESULT,m,w,12);}
#endif
}
static void drain(Rx*r,unsigned port){for(unsigned i=0;i<RING&&r->tail!=r->head;i++){uint8_t b=r->buf[r->tail];r->tail=(r->tail+1u)&(RING-1u);
#if ROLE_ID == 2u
 if(port==3){int n=a135_feed(&l6,b);if(n>0)fixed_in(l6.b,(unsigned)n,xTaskGetTickCount());else if(n<0)diag_errors++;continue;}
#endif
 if(!b){if(r->used&&!r->discard){R74Message m;A135Therm t;if(port!=2&&a135_parse_cobs(r->frame,r->used,&t))thermal_in(&t,port,xTaskGetTickCount());else if(port!=3&&r74_unpack(r->frame,r->used,&m))dispatch(&m,port,xTaskGetTickCount());else {if(port==2)a132_fault(&session,2);else diag_errors++;}}else if(r->discard&&port==2)a132_fault(&session,2);r->used=r->discard=0;}else if(!r->discard){if(r->used<sizeof r->frame)r->frame[r->used++]=b;else r->discard=1;}}}
static void task(void*arg){(void)arg;vTaskDelay(pdMS_TO_TICKS(100));__HAL_UART_CLEAR_OREFLAG(&huart1);__HAL_UART_CLEAR_OREFLAG(&huart2);__HAL_UART_CLEAR_OREFLAG(&huart3);arm_rx(&huart1,&rx1);arm_rx(&huart2,&rx2);arm_rx(&huart3,&rx3);TickType_t heartbeat=xTaskGetTickCount();for(;;){uint32_t now=xTaskGetTickCount();guard(now);repair(&huart1,&rx1);repair(&huart2,&rx2);repair(&huart3,&rx3);drain(&rx3,3);drain(&rx1,1);drain(&rx2,2);now=xTaskGetTickCount();guard(now);A135Therm m;
#if ROLE_ID == 1u
 if(a135_relay_due(&thermal,&m,A135_N1,A135_N2,relay_session,now))thermal_tx(&huart1,&m,0);
#else
 if(a135_relay_due(&thermal,&m,A135_N2,A135_ZYBO,relay_session,now))thermal_tx(&huart3,&m,1);publish(now);publish_challenge(xTaskGetTickCount());
#endif
 if(now-heartbeat>=500u){HAL_GPIO_TogglePin(LD2_GPIO_Port,LD2_Pin);heartbeat=now;}vTaskDelay(pdMS_TO_TICKS(1));}}
void AERIS_Assert(const char *file,unsigned long line){(void)file;(void)line;Error_Handler();}
void vApplicationMallocFailedHook(void){Error_Handler();}
void vApplicationStackOverflowHook(TaskHandle_t t,char*n){(void)t;(void)n;Error_Handler();}
static void init_uart(UART_HandleTypeDef*h,USART_TypeDef*instance,uint32_t baud){h->Instance=instance;h->Init.BaudRate=baud;h->Init.WordLength=UART_WORDLENGTH_8B;h->Init.StopBits=UART_STOPBITS_1;h->Init.Parity=UART_PARITY_NONE;h->Init.Mode=UART_MODE_TX_RX;h->Init.HwFlowCtl=UART_HWCONTROL_NONE;h->Init.OverSampling=UART_OVERSAMPLING_16;if(HAL_UART_Init(h)!=HAL_OK)Error_Handler();}
int main(void){HAL_Init();SystemClock_Config();MX_GPIO_Init();init_uart(&huart2,USART2,460800);init_uart(&huart1,USART1,230400);init_uart(&huart3,USART3,ROLE_ID==1u?115200u:230400u);CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;configASSERT(xTaskCreate(task,"A135",896,NULL,3,&worker)==pdPASS);vTaskStartScheduler();Error_Handler();}
void Error_Handler(void){__disable_irq();while(1){}}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}


static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio={0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(LD2_GPIO_Port,LD2_Pin,GPIO_PIN_RESET);
    gpio.Pin=LD2_Pin;
    gpio.Mode=GPIO_MODE_OUTPUT_PP;
    gpio.Pull=GPIO_NOPULL;
    gpio.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LD2_GPIO_Port,&gpio);
}
