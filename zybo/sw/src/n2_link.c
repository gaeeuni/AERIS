#include "n2_link.h"
#include "n2_state.h"
#include "xuartlite.h"
#include "xparameters.h"
#include "xuartlite_l.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "a135.h"
#include "xtime_l.h"

#define MIN_PIX      16      /* below this a half is treated as "not found" */
#define IMG_CENTER10 3200    /* 320.0 px * 10 */

static XUartLite uart;
static u8 seq, pseq;
static SemaphoreHandle_t tx_mtx;
static volatile u32 sent_pkts, drop_pkts;
static n2_tx_stats_t tx_stats;
/* Sole writer is panel task; snapshot copied under a short critical section. */
static n2_panel_tx_diag_t panel_diag;
void n2_link_panel_diag(n2_panel_tx_diag_t *out) {
    taskENTER_CRITICAL(); *out=panel_diag; taskEXIT_CRITICAL();
}
#define TX_FIFO_TIMEOUT_US 4000u

static void tx_record(int result, u32 us)
{
    taskENTER_CRITICAL();
    if (result == 0) tx_stats.sent++;
    else if (result == -1) tx_stats.lock_drops++;
    else tx_stats.fifo_timeouts++;
    if (us > tx_stats.max_hold_us) tx_stats.max_hold_us = us;
    taskEXIT_CRITICAL();
}

void n2_link_tx_stats(n2_tx_stats_t *out)
{
    taskENTER_CRITICAL();
    *out = tx_stats;
    taskEXIT_CRITICAL();
}

int n2_link_init(void)
{
    tx_mtx = xSemaphoreCreateMutex();
    if(!tx_mtx)return -1;
    return XUartLite_Initialize(&uart, XPAR_AXI_UARTLITE_0_DEVICE_ID);
}

/* Task context only. One mutex owner; no sleep while holding the UART.
 * At 230400 8N1 a byte takes ~43.4 us. Poll with a packet-wide hardware
 * timer deadline independent of the FreeRTOS tick. Never spin forever. */
static int n2_tx(const u8 *b, int n)
{
    TickType_t lock_ticks = pdMS_TO_TICKS(10);
    if (!lock_ticks) lock_ticks = 1;
    if (!tx_mtx || xSemaphoreTake(tx_mtx, lock_ticks) != pdTRUE) {
        tx_record(-1, 0); return -1;
    }
    XTime start, now;
    const XTime budget = ((XTime)COUNTS_PER_SECOND * TX_FIFO_TIMEOUT_US) / 1000000u;
    XTime_GetTime(&start);
    int result = 0;
    for (int i = 0; i < n; i++) {
        do {
            XTime_GetTime(&now);
            if (now - start >= budget) { result = -2; break; }
        } while (XUartLite_IsTransmitFull(XPAR_AXI_UARTLITE_0_BASEADDR));
        if (result) break;
        /* Only this task writes the FIFO while the mutex is held. */
        XUartLite_SendByte(XPAR_AXI_UARTLITE_0_BASEADDR, b[i]);
    }
    XTime_GetTime(&now);
    XTime elapsed = ((now - start) * 1000000u) / COUNTS_PER_SECOND;
    tx_record(result, elapsed > UINT32_MAX ? UINT32_MAX : (u32)elapsed);
    xSemaphoreGive(tx_mtx);
    return result;
}

static void put16(u8 *p, u16 v) { p[0] = v & 0xFF; p[1] = v >> 8; }

void n2_link_send(const runway_result_t *r, const cnn_result_t *cn, u16 frame_id)
{
    u8 b[N2_PKT_LEN];
    int tv = r->top_cnt >= MIN_PIX, bv = r->bot_cnt >= MIN_PIX;
    int t10 = tv ? (int)(((unsigned long long)r->top_sum_x * 10) / r->top_cnt) : 0;
    int b10 = bv ? (int)(((unsigned long long)r->bot_sum_x * 10) / r->bot_cnt) : 0;
    int c10 = (tv && bv) ? (t10 + b10) / 2 : (tv ? t10 : (bv ? b10 : IMG_CENTER10));
    int dev = (tv || bv) ? c10 - IMG_CENTER10 : 0;
    int det = cn->valid && cn->detected;

    b[0] = 0xA5; b[1] = 0x5C; b[2] = seq++;
    b[3] = (det ? 1 : 0) | ((tv || bv) ? 2 : 0);
    b[4] = det ? cn->conf_pct : 0; b[5] = 0;
    put16(&b[6], det ? (u16)cn->lateral_q15 : 0);
    put16(&b[8], det ? (u16)cn->tilt_x100 : 0);
    put16(&b[10], (u16)(s16)dev);
    put16(&b[12], frame_id);
    u16 sum = 0; for (int i = 0; i < 14; i++) sum += b[i];
    put16(&b[14], sum);

    if (n2_tx(b, N2_PKT_LEN) == 0) sent_pkts++; else drop_pkts++;
}

void n2_link_send_panel(u8 uno_link_ok, u8 btn, u8 evt_seq, u8 evt_id, u8 page)
{
    u8 b[10];
    b[0] = 0xA5; b[1] = 0x5D; b[2] = pseq++;
    b[3] = uno_link_ok ? 1 : 0;
    b[4] = btn; b[5] = evt_seq; b[6] = evt_id; b[7] = page;
    u16 sum = 0; for (int i = 0; i < 8; i++) sum += b[i];
    put16(&b[8], sum);
    int legacy=n2_tx(b, 10); /* never grants authority */
    static u32 prior_token, counter;u32 token,challenge,age=UINT32_MAX;
    int have=n2_challenge_get(&token,&challenge,&age);
    /* N2 accepts a bound panel frame only if its counter is greater than the last one it accepted for this
     * session token. After a Zybo reboot (or token change) our counter can be BELOW N2's, and then every
     * frame is silently rejected (N2 stays INHIBIT). Detect that and jump forward until accepted. */
    {
        static u32 stuck_since;
        n2_state_t st; n2_mission_t mm; u32 sa = 0, ma = 0;
        int obs = n2_state_get(&st, &sa) && sa < 500 && (st.flags & 5u) == 5u;
        int stuck = uno_link_ok && have && age < 150 && obs && n2_mission_get(&mm, &ma) && ma < 150 && mm.auth == 0;
        u32 nowt = (u32)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (!stuck) stuck_since = 0;
        else if (!stuck_since) stuck_since = nowt ? nowt : 1;
        else if (nowt - stuck_since >= 1500u && counter < 0xF0000000u) { counter += 0x10000u; stuck_since = nowt; panel_diag.counter_jumps++; }
    }
    int sent=0, failed=0;
    if(have&&age<150){if(token!=prior_token){prior_token=token;counter=0;}if(counter!=UINT32_MAX){u8 bound[24];a135_panel_bound(bound,b,token,challenge,++counter);if(n2_tx(bound,24)==0)sent=1;else failed=1;}}
    taskENTER_CRITICAL();
    panel_diag.calls++; if(!uno_link_ok)panel_diag.uno_bad++;
    if(legacy==0)panel_diag.legacy_ok++;else panel_diag.legacy_fail++;
    if(!have)panel_diag.challenge_missing++;else if(age>=150)panel_diag.challenge_stale++;
    panel_diag.bound_ok+=(u32)sent;panel_diag.bound_fail+=(u32)failed;
    panel_diag.last_challenge_age_ms=have?age:UINT32_MAX;
    panel_diag.last_event_seq=evt_seq;panel_diag.last_event_id=evt_id;
    panel_diag.last_counter=counter;
    taskEXIT_CRITICAL();
}

u32 n2_link_sent(void) { return sent_pkts; }
u32 n2_link_dropped(void) { return drop_pkts; }

/* Called from panel task, not ISR. N2 remains command authority. */
void n2_link_thermal_ack(const A135Therm*m){static uint16_t seq;A135Therm ack;u8 b[35];a135_ack(&ack,m,A135_ZYBO,A135_N2,m->session,seq++,(u32)(xTaskGetTickCount()*portTICK_PERIOD_MS),0);size_t n=a135_wrap(&ack,b);if(n)n2_tx(b,(int)n);}
void n2_link_preview(u8 entry,u32 boot,u32 event){static u8 seq;u8 b[16]={0xA5,0x5F,seq++,entry};a135_p32(b+4,boot);a135_p32(b+8,event);a135_seal(b,sizeof b);n2_tx(b,sizeof b);}
