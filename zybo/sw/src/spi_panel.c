#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "xtime_l.h"
#include "xparameters.h"
#include "spi_panel.h"
#include "n2_link.h"
#include "n2_state.h"

#define NL "\015\012"

#ifndef XPAR_AXI_GPIO_0_BASEADDR
#define XPAR_AXI_GPIO_0_BASEADDR 0x41200000u
#endif
#define GPIO_BASE   XPAR_AXI_GPIO_0_BASEADDR
#define GPIO_DATA   0x00      /* ch1 out: bit0 CS_n (JE1), bit1 SCK (JE2), bit2 MOSI (JE3) */
#define GPIO2_DATA  0x08      /* ch2 in : bit0 MISO (JE4) */

#define HALF_US      5        /* 5 us high + 5 us low = 100 kHz */
#define CS_SETUP_US  20       /* CS low -> first clock */
#define BYTE_GAP_US  100      /* lets the Uno ISR reload SPDR */
#define RETRY_GAP_US  2000    /* CS idle between attempts: lets the Uno end the previous transaction */
#define PANEL_MAX_ATTEMPTS 4  /* attempts per 50 ms cycle (the 150 ms freshness limit is unchanged) */

/* ---- frame layout (must match the Uno sketch) ---- */
#define SYNC_BYTE   0xA5
#define TYPE_STATUS 0x01
#define TYPE_PANEL  0x81
#define CRC_OFS     30
enum { ST_SYNC = 0, ST_TYPE, ST_SEQ, ST_AUTH, ST_PHASE, ST_ALERT, ST_THERM, ST_EVT_ACK, ST_EVT_RESULT, ST_PAGE, ST_FLAGS };
enum { PN_SYNC = 0, PN_TYPE, PN_SEQ, PN_EVT_SEQ, PN_EVT_ID, PN_BTN, PN_LAST_ST_SEQ, PN_LINK,
       PN_RXOK_L, PN_RXOK_H, PN_RXERR_L, PN_RXERR_H, PN_RETX_L, PN_RETX_H,
       PN_HWM_SCAN, PN_HWM_SPI, PN_HWM_ALARM, PN_FREE_L, PN_FREE_H, PN_QDROP, PN_SHORT };
enum { EVT_NONE = 0, EVT_ARM, EVT_ALIGN, EVT_AUTO, EVT_RTB, EVT_PAGE };
enum { AUTH_INHIBIT = 0, AUTH_STANDBY, AUTH_READY, AUTH_ACTIVE };
enum { ALERT_NORMAL = 0, ALERT_CAUTION, ALERT_WARNING };
enum { RES_NONE = 0, RES_ACCEPT, RES_REJECT };

/* Placeholder mission state: the real values come from N2 (authority), N3/N4 (thermal), mission logic. */
static struct { u8 auth, phase, alert, therm, page, ack, result; } mis = {
    AUTH_INHIBIT, 0, ALERT_CAUTION, 4 /* UNKNOWN until N3 data exists */, 0, 0, RES_NONE };

static volatile panel_stats_t st;
static volatile u32 xfers, last_us;
static u8 bad_streak;
static volatile u32 longest_bad_streak, mission_stale_cycles;
static volatile u32 retry_attempts, retry_recovered, n2_inhibit_cycles;

static u16 crc16(const u8 *d, u8 n)    /* CRC-16/CCITT-FALSE */
{
    u16 c = 0xFFFF;
    while (n--) {
        c ^= (u16)(*d++) << 8;
        for (u8 i = 0; i < 8; i++) c = (c & 0x8000) ? (u16)((c << 1) ^ 0x1021) : (u16)(c << 1);
    }
    return c;
}
static void put_crc(u8 *f) { u16 c = crc16(f, CRC_OFS); f[CRC_OFS] = (u8)c; f[CRC_OFS + 1] = (u8)(c >> 8); }
static int  crc_ok(const u8 *f) { u16 c = crc16(f, CRC_OFS); return f[CRC_OFS] == (u8)c && f[CRC_OFS + 1] == (u8)(c >> 8); }

static void delay_us(u32 us)
{
    XTime t0, t;
    XTime_GetTime(&t0);
    XTime wait = (XTime)us * (COUNTS_PER_SECOND / 1000000u);
    do { XTime_GetTime(&t); } while (t - t0 < wait);
}
static inline void gpio_out(u32 cs, u32 sck, u32 mosi) { Xil_Out32(GPIO_BASE + GPIO_DATA, (mosi << 2) | (sck << 1) | cs); }

static void spi_xfer(const u8 *tx, u8 *rx)
{
    gpio_out(0, 0, 0);                               /* CS low */
    delay_us(CS_SETUP_US);
    for (int i = 0; i < PANEL_FRAME_LEN; i++) {
        u8 in = 0;
        for (int b = 7; b >= 0; b--) {
            u32 m = (tx[i] >> b) & 1;
            gpio_out(0, 0, m);  delay_us(HALF_US);   /* data changes while SCK low */
            gpio_out(0, 1, m);  delay_us(3);         /* rising edge: slave samples */
            in = (u8)((in << 1) | (Xil_In32(GPIO_BASE + GPIO2_DATA) & 1));
            delay_us(HALF_US - 3);
        }
        gpio_out(0, 0, 0);
        rx[i] = in;
        delay_us(BYTE_GAP_US);
    }
    gpio_out(1, 0, 0);                               /* CS high: frame end */
}

/* No local authority fallback. State is copied from a fresh N2 MISSION every cycle. */
static void refresh_mission(void)
{
    n2_mission_t m;
    u32 age;
    if (n2_mission_get(&m,&age) && age < N2_MISSION_STALE_MS &&
        m.auth <= 3 && m.phase <= 7 && m.alert <= 2 && m.therm <= 4 &&
        m.result <= 2 && m.page <= 3) {
        if (m.auth == AUTH_INHIBIT) n2_inhibit_cycles++;
        mis.auth = m.auth;
        mis.phase = m.phase;
        mis.alert = m.alert;
        mis.therm = m.therm;
        mis.page = m.page;
        mis.ack = m.ack;
        mis.result = m.result;
    } else {
        mission_stale_cycles++;
        mis.auth = AUTH_INHIBIT;
        mis.phase = 0;
        mis.alert = ALERT_WARNING;
        mis.therm = 4;
        mis.ack = 0;
        mis.result = RES_NONE;
    }
}
static void preview_task_step(void){static u32 boot,event;static u8 entry;A135Therm th;n2_preview_t p;u32 ta,pa;if(!n2_thermal_get(&th,&ta)||ta>=350)return;if(th.flags&4)n2_link_thermal_ack(&th);if(th.p[8]!=3||!n2_preview_get(&p,&pa)||pa>=150||(p.flags&0x1Bu)!=0x1Bu)return;/* valid+airborne+active+straight */u32 b=a135_u32(th.p),e=a135_u32(th.p+4);if(b!=boot||e!=event||!entry){entry=a135_entry(p.x,p.y);boot=b;event=e;}if(entry)n2_link_preview(entry,boot,event);}
/* N2 treats the first panel frame after a gap (>=150 ms, or panel link 0) as a RESYNC and only
 * records its event number without acting on it. If an Uno event rides in that frame it is swallowed
 * and, because the Uno keeps resending the same number, never executed or ACKed. So the first relayed
 * frame after any gap carries no event; the real event follows 50 ms later. */
static u8 need_resync = 1;
static u32 last_relay_tick;
static volatile u32 resync_frames;
static int parse_panel(const u8 *r)
{
    if (r[PN_SYNC] != SYNC_BYTE || r[PN_TYPE] != TYPE_PANEL) { st.bad_fmt++; return 0; }
    if (!crc_ok(r)) { st.crc_err++; return 0; }
    st.ok++;
    st.uno_link_lost = r[PN_LINK];
    st.btn = r[PN_BTN];
    st.evt_seq = r[PN_EVT_SEQ]; st.evt_id = r[PN_EVT_ID];
    st.uno_rx_ok  = r[PN_RXOK_L]  | (r[PN_RXOK_H]  << 8);
    st.uno_rx_err = r[PN_RXERR_L] | (r[PN_RXERR_H] << 8);
    st.uno_retx   = r[PN_RETX_L]  | (r[PN_RETX_H]  << 8);
    st.hwm_scan = r[PN_HWM_SCAN]; st.hwm_spi = r[PN_HWM_SPI]; st.hwm_alarm = r[PN_HWM_ALARM];
    st.uno_free_ram = r[PN_FREE_L] | (r[PN_FREE_H] << 8);
    st.qdrop = r[PN_QDROP]; st.shortfr = r[PN_SHORT];
    /* relay the Uno panel state to N2 (authority) */
    {
        u32 now = (u32)xTaskGetTickCount();
        u8 es = r[PN_EVT_SEQ], ei = r[PN_EVT_ID];
        if (r[PN_LINK]) need_resync = 1;                      /* Uno reports its own link lost: N2 will resync */
        if (need_resync || (now - last_relay_tick) >= pdMS_TO_TICKS(120)) {
            if (!r[PN_LINK]) { es = 0; ei = 0; need_resync = 0; resync_frames++; }
        }
        last_relay_tick = now;
        n2_link_send_panel(!r[PN_LINK], r[PN_BTN], es, ei, mis.page);
    }
    return 1;
}

static int poll_panel(u8 *seq)
{
    u8 tx[PANEL_FRAME_LEN] = {0}, rx[PANEL_FRAME_LEN];
    refresh_mission();
    tx[ST_SYNC] = SYNC_BYTE; tx[ST_TYPE] = TYPE_STATUS; tx[ST_SEQ] = (*seq)++;
    tx[ST_AUTH] = mis.auth; tx[ST_PHASE] = mis.phase; tx[ST_ALERT] = mis.alert; tx[ST_THERM] = mis.therm;
    tx[ST_EVT_ACK] = mis.ack; tx[ST_EVT_RESULT] = mis.result; tx[ST_PAGE] = mis.page;
    put_crc(tx);

    XTime t0, t1;
    XTime_GetTime(&t0);
    spi_xfer(tx, rx);
    XTime_GetTime(&t1);
    last_us = (u32)(((t1 - t0) * 1000000u) / COUNTS_PER_SECOND);
    xfers++;
    return parse_panel(rx);
}

static void panel_cycle(u8 *seq)
{
    int received = poll_panel(seq);
    for (int a = 1; !received && a < PANEL_MAX_ATTEMPTS; a++) {   /* more tries inside the same 50 ms cycle */
        retry_attempts++;
        delay_us(RETRY_GAP_US);
        received = poll_panel(seq);
        if (received) retry_recovered++;
    }
    /* Count missed poll cycles, with up to PANEL_MAX_ATTEMPTS tries in a cycle. The FCU
     * still expires the last valid panel sample after 150 ms on its own. */
    if (received) bad_streak = 0;
    else {
        if (bad_streak < 255) bad_streak++;
        if (bad_streak > longest_bad_streak) longest_bad_streak = bad_streak;
        if (bad_streak >= 3) { need_resync = 1; n2_link_send_panel(0,0,0,0,mis.page); }
    }
}

static void panel_task(void *arg)
{
    (void)arg;
    u8 seq = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        panel_cycle(&seq);
        preview_task_step();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));   /* 20 Hz */
    }
}

int spi_panel_start(void)
{
    static const u8 chk[9] = { '1','2','3','4','5','6','7','8','9' };
    u16 c = crc16(chk, 9);
    xil_printf("spi_panel: CRC16 self test 0x%04x (expect 0x29B1) %s" NL, c, c == 0x29B1 ? "OK" : "FAIL");
    gpio_out(1, 0, 0);                               /* CS idle high, SCK low */
    if (xTaskCreate(panel_task, "panel", 1024, NULL, tskIDLE_PRIORITY + 2, NULL) != pdPASS) return -1;
    return c == 0x29B1 ? 0 : -2;
}

void spi_panel_print(void)
{
    panel_stats_t s = st;
    xil_printf("SPI: xfers=%d ok=%d crc_err=%d bad_fmt=%d | uno link_lost=%d btn=0x%x evt(seq=%d id=%d) uno_rx ok/err/retx=%d/%d/%d hwm=%d/%d/%d free=%d qdrop=%d short=%d | mis auth=%d phase=%d alert=%d page=%d ack=%d res=%d xfer_us~%d" NL,
               xfers, s.ok, s.crc_err, s.bad_fmt, s.uno_link_lost, s.btn, s.evt_seq, s.evt_id,
               s.uno_rx_ok, s.uno_rx_err, s.uno_retx, s.hwm_scan, s.hwm_spi, s.hwm_alarm, s.uno_free_ram,
               s.qdrop, s.shortfr, mis.auth, mis.phase, mis.alert, mis.page, mis.ack, mis.result, last_us);
    xil_printf("SPI freshness: bad_streak=%u max_bad_streak=%u mission_stale_cycles=%u" NL, (u32)bad_streak, longest_bad_streak, mission_stale_cycles);
    xil_printf("Panel diagnostics: retry_attempts=%u retry_recovered=%u fresh_B3_inhibit=%u resync_frames=%u" NL,
               retry_attempts, retry_recovered, n2_inhibit_cycles, resync_frames);
}
