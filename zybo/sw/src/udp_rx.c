/* UDP video receiver (ICD: port 5005, 12-byte header + 2 rows/packet).
 * Uses the lwIP raw UDP callback (runs inside the tcpip thread): no socket layer,
 * no mailbox, no extra task switch per packet. */
#include <string.h>
#include "lwip/udp.h"
#include "lwip/tcpip.h"
#include "lwip/pbuf.h"
#include "FreeRTOS.h"
#include "task.h"
#include "xil_printf.h"
#include "xil_types.h"
#include "xil_io.h"
#include "aeris_zybo_icd.h"
#include "runway_dma.h"
#include "spi_panel.h"
#include "gcdu.h"
#include "n2_state.h"

#define W AERIS_IMG_WIDTH
#define H AERIS_IMG_HEIGHT
#define HDR_SIZE 12
#define NL "\015\012"

static u8  frame_buf[AERIS_FRAME_BYTES] __attribute__((aligned(64)));
static u8  pkt_copy[1600];          /* only used if a packet arrives as a pbuf chain */
static u8  seen[H];
static int cur = -1, got = 0, dma_kicked = 0;
static volatile u32 pkts, bytes, frames_ok, frames_bad, rows_lost, bad_pkts;
static struct udp_pcb *pcb;

static void udp_video_cb(void *arg, struct udp_pcb *upcb, struct pbuf *p,
                         const ip_addr_t *addr, u16_t port)
{
    const u8 *d;
    int n = p->tot_len;
    if (p->len == p->tot_len) d = (const u8 *)p->payload;
    else if (n <= (int)sizeof(pkt_copy)) { pbuf_copy_partial(p, pkt_copy, n, 0); d = pkt_copy; }
    else { bad_pkts++; pbuf_free(p); return; }

    const aeris_video_pkt_t *v = (const aeris_video_pkt_t *)d;
    int rows = (n >= HDR_SIZE) ? v->row_count : 0;
    if (n < HDR_SIZE + W || v->magic != AERIS_VIDEO_MAGIC || rows < 1 || rows > 2 ||
        n != HDR_SIZE + rows * W || v->row_start + rows > H) {
        bad_pkts++; pbuf_free(p); return;
    }

    if ((int)v->frame_id != cur) {                 /* new frame: settle the previous one */
        if (cur >= 0) { if (got == H) frames_ok++; else { frames_bad++; rows_lost += H - got; } }
        cur = v->frame_id; got = 0; dma_kicked = 0; memset(seen, 0, sizeof(seen));
    }
    memcpy(&frame_buf[v->row_start * W], v->pixels, rows * W);
    for (int i = 0; i < rows; i++) if (!seen[v->row_start + i]) { seen[v->row_start + i] = 1; got++; }
    pkts++; bytes += n;
    if (got == H && !dma_kicked) { dma_kicked = 1; runway_frame_ready(); }
    pbuf_free(p);
}

static void udp_init_in_tcpip(void *arg)
{
    pcb = udp_new();
    err_t e = pcb ? udp_bind(pcb, IP_ADDR_ANY, AERIS_ZYBO_UDP_PORT) : ERR_MEM;
    if (e == ERR_OK) udp_recv(pcb, udp_video_cb, NULL);
    xil_printf("udp_rx: raw udp bind port %d -> err=%d (0=OK)" NL, AERIS_ZYBO_UDP_PORT, (int)e);
}

static void stat_thread(void *arg)
{
    u32 p0 = 0, b0 = 0, ok0 = 0, bad0 = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        xil_printf("pkt/s=%d KB/s=%d frames_ok=%d bad=%d rows_lost=%d bad_pkt=%d" NL,
                   pkts - p0, (bytes - b0) / 1024, frames_ok - ok0, frames_bad - bad0, rows_lost, bad_pkts);
        runway_print_last();
        spi_panel_print();
        gcdu_print();
        n2_state_print();
        p0 = pkts; b0 = bytes; ok0 = frames_ok; bad0 = frames_bad;
    }
}

void udp_rx_start(void)
{
    xil_printf("runway_proc: VERSION=0x%08x THRESH=%d CTRL=0x%x" NL,
               Xil_In32(RUNWAY_BASE + 0x3C), Xil_In32(RUNWAY_BASE + 0x08), Xil_In32(RUNWAY_BASE + 0x00));
    xil_printf("runway_dma_init=%d (0=OK)" NL, runway_dma_init(frame_buf, AERIS_FRAME_BYTES));
    xil_printf("n2_state_init=%d (0=OK)" NL, n2_state_init());
    xil_printf("spi_panel_start=%d (0=OK)" NL, spi_panel_start());
    xil_printf("gcdu_start=%d (0=OK)" NL, gcdu_start());
    err_t e = tcpip_callback(udp_init_in_tcpip, NULL);
    BaseType_t r2 = xTaskCreate(stat_thread, "stat", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
    xil_printf("udp_rx_start: tcpip_callback=%d stat task=%d (1=OK)" NL, (int)e, (int)r2);
}
