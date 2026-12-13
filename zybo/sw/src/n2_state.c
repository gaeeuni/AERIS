#include "n2_state.h"
#include "n2_link.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "xuartlite_l.h"
#include "FreeRTOS.h"
#include "task.h"

#define UART_BASE XPAR_AXI_UARTLITE_0_BASEADDR

#include "a135.h"
static volatile u8 raw[N2S_LEN], mraw[12], thraw[45], praw[18], craw[16];
static volatile u32 stamp_tick, mstamp, thstamp, pstamp,cstamp;
static volatile u32 good,bad,have,mhave,thhave,phave,chave;
static volatile u32 mission_count,challenge_count,challenge_crc_bad;
static A135Fixed parser;
static int s16v(const u8 *p){return a135_i16(p);}
static int s32v(const u8 *p){return a135_i32(p);}
static int u16v(const u8 *p){return a135_u16(p);}
static void feed(u8 c){int n=a135_feed(&parser,c);if(n<0){bad++;return;}if(!n)return;u32 now=xTaskGetTickCountFromISR();
    volatile u8 *dst=0;switch(parser.b[1]){case 0xB2:dst=raw;stamp_tick=now;have=1;good++;break;case 0xB3:mission_count++;dst=mraw;mstamp=now;mhave=1;break;case 0xB4:dst=thraw;thstamp=now;thhave=1;break;case 0xB5:dst=praw;pstamp=now;phave=1;break;case 0xB6:challenge_count++;if(a135_crc(parser.b,12)!=a135_u16(parser.b+12))challenge_crc_bad++;dst=craw;cstamp=now;chave=1;break;default:return;}for(int i=0;i<n;i++)dst[i]=parser.b[i];
}
int n2_thermal_get(A135Therm *m,u32 *age_ms){u8 b[45];u32 t;taskENTER_CRITICAL();if(!thhave){taskEXIT_CRITICAL();return 0;}for(unsigned i=0;i<sizeof b;i++)b[i]=thraw[i];t=thstamp;taskEXIT_CRITICAL();*age_ms=(u32)((xTaskGetTickCount()-t)*portTICK_PERIOD_MS);return a135_unwrap(b,sizeof b,m)&&m->src==A135_N2&&m->dst==A135_ZYBO&&m->type==A135_TH;}
int n2_preview_get(n2_preview_t *o,u32 *age_ms){u8 b[18];u32 t;taskENTER_CRITICAL();if(!phave){taskEXIT_CRITICAL();return 0;}for(unsigned i=0;i<sizeof b;i++)b[i]=praw[i];t=pstamp;taskEXIT_CRITICAL();*age_ms=(u32)((xTaskGetTickCount()-t)*portTICK_PERIOD_MS);o->flags=b[3];o->x=a135_i32(b+4);o->y=a135_i32(b+8);o->heading_x10=a135_u16(b+12);o->vision_px_x10=a135_i16(b+14);return 1;}
#define N2M_LEN 12
int n2_mission_get(n2_mission_t *o, u32 *age_ms)
{
    u8 p[N2M_LEN]; u32 t;
    taskENTER_CRITICAL();
    if (!mhave) { taskEXIT_CRITICAL(); return 0; }
    for (int i = 0; i < N2M_LEN; i++) p[i] = mraw[i];
    t = mstamp;
    taskEXIT_CRITICAL();
    *age_ms = (u32)((xTaskGetTickCount() - t) * portTICK_PERIOD_MS);
    o->auth = p[3]; o->phase = p[4]; o->alert = p[5]; o->therm = p[6];
    o->page = p[7]; o->ack = p[8]; o->result = p[9];
    return 1;
}

/* raw RX diagnostics: bytes reaching the UART, line errors, last bytes, polled rescue */
static volatile u32 rx_bytes, rx_a5, rx_ovr, rx_frm, rx_par, rx_isr, rx_poll;
static volatile u8 rx_last[16]; static volatile u32 rx_li;

static void rx_drain(int from_isr)
{
    u32 st = XUartLite_GetStatusReg(UART_BASE);
    if (st & 0x20u) rx_ovr++;
    if (st & 0x40u) rx_frm++;
    if (st & 0x80u) rx_par++;
    while (!XUartLite_IsReceiveEmpty(UART_BASE)) {
        u8 c = XUartLite_RecvByte(UART_BASE);
        rx_bytes++; if (c == 0xA5) rx_a5++;
        rx_last[rx_li++ & 15u] = c;
        if (!from_isr) rx_poll++;
        feed(c);
    }
}

static void uart_isr(void *ctx)
{
    (void)ctx;
    rx_isr++;
    rx_drain(1);
}

int n2_state_init(void)
{
#ifdef XPAR_FABRIC_AXI_UARTLITE_0_INTERRUPT_INTR
    /* AXI UART Lite raises a short rising-edge pulse; the GIC reset default for this PL
     * interrupt is level-sensitive, which misses it. Make ID 63 rising-edge (cfg bits 31:30 = 11). */
    {
        volatile u32 *cfg = (volatile u32 *)(XPAR_PS7_SCUGIC_0_DIST_BASEADDR + 0xC00u + 4u * (XPAR_FABRIC_AXI_UARTLITE_0_INTERRUPT_INTR / 16u));
        u32 sh = 2u * (XPAR_FABRIC_AXI_UARTLITE_0_INTERRUPT_INTR % 16u);
        *cfg = (*cfg & ~(3u << sh)) | (3u << sh);
    }
    xPortInstallInterruptHandler(XPAR_FABRIC_AXI_UARTLITE_0_INTERRUPT_INTR, uart_isr, 0);
    vPortEnableInterrupt(XPAR_FABRIC_AXI_UARTLITE_0_INTERRUPT_INTR);
    XUartLite_EnableIntr(UART_BASE);
    return 0;
#else
    return -1;   /* hardware has no UART interrupt line */
#endif
}

int n2_state_get(n2_state_t *o, u32 *age_ms)
{
    u8 p[N2S_LEN];
    u32 t;
    taskENTER_CRITICAL();
    if (!have) { taskEXIT_CRITICAL(); return 0; }
    for (int i = 0; i < N2S_LEN; i++) p[i] = raw[i];
    t = stamp_tick;
    taskEXIT_CRITICAL();
    *age_ms = (u32)((xTaskGetTickCount() - t) * portTICK_PERIOD_MS);
    o->flags = p[3];
    o->ias_x10 = u16v(p + 4);  o->alt_ft = s32v(p + 6);  o->hdg_x10 = u16v(p + 10);
    o->gs_x10 = u16v(p + 12);  o->vs_fpm = s16v(p + 14); o->tgt_alt_ft = s32v(p + 16);
    o->pitch_x10 = s16v(p + 20); o->roll_x10 = s16v(p + 22);
    o->rpm = u16v(p + 24);     o->temp_x10 = s16v(p + 26); o->temp_valid = (p[3] & 0x80u) != 0 && o->temp_x10 != -32768;
    o->flap_deg = p[34];
    o->ap_state = p[28]; o->lat_mode = p[29]; o->vert_mode = p[30];
    o->extra_mode = p[31]; o->dest_id = p[32]; o->alert_code = p[33];
    return 1;
}
u32 n2_state_good(void) { return good; }
u32 n2_state_bad(void)  { return bad; }

int n2_challenge_get(u32 *token,u32 *challenge,u32 *age_ms){u8 b[16];u32 t;taskENTER_CRITICAL();if(!chave){taskEXIT_CRITICAL();return 0;}for(unsigned i=0;i<16;i++)b[i]=craw[i];t=cstamp;taskEXIT_CRITICAL();*age_ms=(u32)((xTaskGetTickCount()-t)*portTICK_PERIOD_MS);if(a135_crc(b,12)!=a135_u16(b+12))return 0;*token=a135_u32(b+4);*challenge=a135_u32(b+8);return *token!=0;}

/* Compatibility symbol used by udp_rx.c. No floating-point formatting. */
void n2_state_print(void)
{
    u32 st0 = XUartLite_GetStatusReg(UART_BASE);
    xil_printf("N2RX: bytes=%u A5=%u isr=%u poll=%u err ovr=%u frm=%u par=%u stat=0x%02x last16=", rx_bytes, rx_a5, rx_isr, rx_poll, rx_ovr, rx_frm, rx_par, st0);
    { u32 n = rx_li; for (u32 i = 0; i < 16; i++) { u32 k = n < 16 ? i : n - 16 + i; if (k < n) xil_printf("%02x ", rx_last[k & 15u]); } }
    xil_printf("\r\n");
    taskENTER_CRITICAL(); rx_drain(0); taskEXIT_CRITICAL(); /* if the interrupt is dead, this drains (and counts) what is in the FIFO */
    n2_state_t s; n2_mission_t m; u32 age = 0, ma = 0;
    n2_tx_stats_t tx;
    n2_link_tx_stats(&tx);
    int have_state = n2_state_get(&s, &age);
    int have_mission = n2_mission_get(&m, &ma);
    xil_printf("N2: STATE good=%u bad=%u age_ms=%d MISSION age_ms=%d auth=%d TX ok=%u lock_drop=%u fifo_timeout=%u hold_us_max=%u RW drop=%u\r\n",
        n2_state_good(), n2_state_bad(), have_state ? (int)age : -1,
        have_mission ? (int)ma : -1, have_mission && ma < 150u ? (int)m.auth : 0,
        tx.sent, tx.lock_drops, tx.fifo_timeouts, tx.max_hold_us, n2_link_dropped());
    u32 token=0,challenge=0,ca=0;int hc=n2_challenge_get(&token,&challenge,&ca);
    n2_panel_tx_diag_t pd;n2_link_panel_diag(&pd);
    if (have_state)
        xil_printf("L6 STATE: flags=0x%x alert=%u ap=%u\r\n", s.flags, s.alert_code, s.ap_state);
    xil_printf("L6 RX: B3=%u B6=%u B6_crc_bad=%u challenge_age_ms=%d challenge=%u ack=%d result=%d therm=%d\r\n",mission_count,challenge_count,challenge_crc_bad,hc?(int)ca:-1,challenge,have_mission?(int)m.ack:-1,have_mission?(int)m.result:-1,have_mission?(int)m.therm:-1);
    xil_printf("L6 PANEL: calls=%u uno_bad=%u legacy_ok=%u legacy_fail=%u no_B6=%u stale_B6=%u bound_ok=%u bound_fail=%u evt_seq=%u evt_id=%u counter=%u\r\n",pd.calls,pd.uno_bad,pd.legacy_ok,pd.legacy_fail,pd.challenge_missing,pd.challenge_stale,pd.bound_ok,pd.bound_fail,pd.last_event_seq,pd.last_event_id,pd.last_counter,pd.counter_jumps);

}

/* One display snapshot, invalid values are never presented as measurements.
 * Raw values are retained for diagnostics; renderer must honor validity. */
void n2_display_get(n2_display_t *d)
{
    memset(d, 0, sizeof *d);
    d->state_age_ms = d->mission_age_ms = d->preview_age_ms = UINT32_MAX;
    d->state_fresh = n2_state_get(&d->state, &d->state_age_ms) && d->state_age_ms < N2_DISPLAY_STALE_MS;
    d->instruments_valid = d->state_fresh && (d->state.flags & 5u) == 5u;
    d->temperature_valid = d->state_fresh && d->state.temp_valid;
    d->mission_fresh = n2_mission_get(&d->mission, &d->mission_age_ms) && d->mission_age_ms < N2_MISSION_STALE_MS && d->mission.auth <= 3 && d->mission.phase <= 7 && d->mission.alert <= 2 && d->mission.therm <= 4 && d->mission.page <= 3 && d->mission.result <= 2;
    if (!d->mission_fresh) {
        memset(&d->mission, 0, sizeof d->mission);
        d->mission.alert = 2; d->mission.therm = 4;
    }
    d->preview_fresh = n2_preview_get(&d->preview, &d->preview_age_ms) && d->preview_age_ms < N2_MISSION_STALE_MS && (d->preview.flags & 1u);
    d->straight_preview = d->instruments_valid && d->preview_fresh && (d->preview.flags & 0x1Bu) == 0x1Bu && d->mission_fresh && d->mission.auth != 3;
    d->diversion_preview = d->straight_preview && (d->preview.flags & 0x20u) != 0;
}

void n2_display_temperature(const n2_display_t *d, char out[16])
{
    if (!d->temperature_valid || d->state.temp_x10 == -32768) { memcpy(out, "--.- C", 7); return; }
    int v = d->state.temp_x10;
    unsigned a = (unsigned)(v < 0 ? -v : v);
    unsigned whole = a / 10u, n = 0, k = 0; char digits[6];
    if (v < 0) out[n++] = '-';
    do { digits[k++] = (char)('0' + whole % 10u); whole /= 10u; } while (whole);
    while (k) out[n++] = digits[--k];
    out[n++] = '.'; out[n++] = (char)('0' + a % 10u); out[n++] = ' '; out[n++] = 'C'; out[n] = 0;
}

const char *n2_display_mode(const n2_display_t *d)
{
    if (!d->state_fresh) return "N2 LINK LOST";
    if (!d->instruments_valid) return "NO SIM OBSERVATION";
    if (!d->mission_fresh) return "MISSION STALE / INHIBIT";
    if (d->diversion_preview) return "DIVERSION PREVIEW";
    if (d->straight_preview) return "STRAIGHT PREVIEW";
    if (d->mission.auth == 3 && d->state.ap_state == 3) {
        if (!d->preview_fresh) return "ACTIVE / MODE UNKNOWN";
        if (d->preview.flags & 0x10u)
            return (d->preview.flags & 0x20u) ? (d->state.lat_mode == 3 ? "DIVERSION ACTIVE" : "RETURN PENDING") : "STRAIGHT ACTIVE";
        return "PATTERN ACTIVE";
    }
    if (d->mission.auth == 3 || d->state.ap_state == 3) return "AUTH TRANSITION";
    if (d->mission.auth == 2) return "READY";
    return d->mission.auth == 1 ? "STANDBY" : "INHIBIT";
}
