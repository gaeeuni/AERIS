#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "xil_cache.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "xaxidma.h"
#include "xparameters.h"
#include "runway_dma.h"
#include "n2_link.h"
#include "gcdu.h"

#define NL "\015\012"

/* ROI / split chosen for the MSFS test image (excludes sky and the left edge line) */
#define CFG_THRESH   200
#define CFG_X0       200
#define CFG_X1       440
#define CFG_Y0       190
#define CFG_Y1       360
#define CFG_SPLIT    275

static XAxiDma dma;
static SemaphoreHandle_t frame_sem;
static const u8 *fbuf;
static u32 flen;
static volatile runway_result_t last;
static volatile cnn_result_t cnn;
static volatile u32 n_cnn_timeout, frame_id;
static u8 pl_prev_valid;
static volatile u32 n_ok, n_dma_err, n_dma_timeout, n_rw_timeout, n_rw_err, last_us;

static inline void rw_w(u32 off, u32 v) { Xil_Out32(RUNWAY_BASE + off, v); }
static inline u32  rw_r(u32 off)        { return Xil_In32(RUNWAY_BASE + off); }

static void dma_task(void *arg)
{
    for (;;) {
        xSemaphoreTake(frame_sem, portMAX_DELAY);
        TickType_t t0 = xTaskGetTickCount();

        Xil_Out32(CNN_BASE + 0x00, 0x1);                   /* ap_start: CNN must be running before the stream */
        rw_w(RW_STATUS, 0x5);                              /* clear DONE, ERR (W1C) */
        Xil_DCacheFlushRange((UINTPTR)fbuf, flen);         /* PS cache -> DDR before DMA reads */
        if (XAxiDma_SimpleTransfer(&dma, (UINTPTR)fbuf, flen, XAXIDMA_DMA_TO_DEVICE) != XST_SUCCESS) {
            n_dma_err++; continue;
        }
        while (XAxiDma_Busy(&dma, XAXIDMA_DMA_TO_DEVICE)) {
            if (xTaskGetTickCount() - t0 > pdMS_TO_TICKS(50)) { n_dma_timeout++; XAxiDma_Reset(&dma); break; }
        }
        u32 st = 0, spin = 0;
        while (!((st = rw_r(RW_STATUS)) & 0x1) && ++spin < 100000) { }
        if (!(st & 0x1)) { n_rw_timeout++; continue; }
        if (st & 0x4) n_rw_err++;

        last.status     = st;
        last.frame_cnt  = rw_r(RW_FRAME_CNT);
        last.top_cnt    = rw_r(RW_TOP_CNT);
        last.top_sum_x  = rw_r(RW_TOP_SUM_X);
        last.bot_cnt    = rw_r(RW_BOT_CNT);
        last.bot_sum_x  = rw_r(RW_BOT_SUM_X);
        last.pix_minmax = rw_r(RW_PIX_MINMAX);
        last.pix_sum    = rw_r(RW_PIX_SUM);
        /* CNN: wait for ap_done (bit1), then read the four outputs */
        {
            u32 sp = 0, cs = 0;
            while (!((cs = Xil_In32(CNN_BASE + 0x00)) & 0x2) && ++sp < 2000000) { }
            if (cs & 0x2) {
                cnn.detected    = Xil_In32(CNN_BASE + 0x10) & 1;
                cnn.conf_pct    = (u8)Xil_In32(CNN_BASE + 0x20);
                cnn.lateral_q15 = (s16)Xil_In32(CNN_BASE + 0x30);
                cnn.tilt_x100   = (s16)Xil_In32(CNN_BASE + 0x40);
                cnn.valid = 1;
            } else { n_cnn_timeout++; cnn.valid = 0; }
        }
        frame_id++;
        n2_link_send((const runway_result_t *)&last, (const cnn_result_t *)&cnn, (u16)frame_id);
        if (cnn.valid) {
            if (cnn.detected) { pl_prev_valid = 1; gcdu_set_runway(1, (int)cnn.lateral_q15 * 3200 / 32767); }
            else gcdu_set_runway(pl_prev_valid ? 2 : 0, 0);
        }
        last_us = (xTaskGetTickCount() - t0) * (1000000u / configTICK_RATE_HZ);
        n_ok++;
    }
}

int runway_dma_init(const u8 *frame, u32 len)
{
    fbuf = frame; flen = len;
    XAxiDma_Config *c = XAxiDma_LookupConfig(XPAR_AXI_DMA_0_DEVICE_ID);
    if (!c) return -1;
    if (XAxiDma_CfgInitialize(&dma, c) != XST_SUCCESS) return -2;
    if (XAxiDma_HasSg(&dma)) return -3;
    XAxiDma_IntrDisable(&dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DMA_TO_DEVICE);   /* polled mode */

    rw_w(RW_CTRL, 0x1);
    rw_w(RW_THRESH, CFG_THRESH);
    rw_w(RW_ROI_X, ((u32)CFG_X1 << 16) | CFG_X0);
    rw_w(RW_ROI_Y, ((u32)CFG_Y1 << 16) | CFG_Y0);
    rw_w(RW_SPLIT_Y, CFG_SPLIT);

    if (n2_link_init() != XST_SUCCESS) return -6;
    frame_sem = xSemaphoreCreateBinary();
    if (!frame_sem) return -4;
    if (xTaskCreate(dma_task, "dma", 1024, NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS) return -5;
    return 0;
}

void runway_frame_ready(void) { xSemaphoreGive(frame_sem); }

void runway_print_last(void)
{
    runway_result_t r = last;
    u32 tx10 = r.top_cnt ? (u32)(((unsigned long long)r.top_sum_x * 10) / r.top_cnt) : 0;
    u32 bx10 = r.bot_cnt ? (u32)(((unsigned long long)r.bot_sum_x * 10) / r.bot_cnt) : 0;
    xil_printf("PL: ok=%d frame_cnt=%d st=0x%x top_cnt=%d top_sum=%d bot_cnt=%d bot_sum=%d" NL,
               n_ok, r.frame_cnt, r.status, r.top_cnt, r.top_sum_x, r.bot_cnt, r.bot_sum_x);
    xil_printf("CNN: valid=%d det=%d conf=%d%% lat_q15=%d tilt_x100=%d timeouts=%d" NL,
               cnn.valid, cnn.detected, cnn.conf_pct, cnn.lateral_q15, cnn.tilt_x100, n_cnn_timeout);
    xil_printf("PL: top_x=%d.%d bot_x=%d.%d minmax=0x%x pixsum=%d dma_us~%d err(dma/to/rwto/rwerr)=%d/%d/%d/%d n2_pkts=%d" NL,
               tx10 / 10, tx10 % 10, bx10 / 10, bx10 % 10, r.pix_minmax, r.pix_sum, last_us,
               n_dma_err, n_dma_timeout, n_rw_timeout, n_rw_err, n2_link_sent());
}
