#include <string.h>
#include "xil_cache.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "hdmi.h"

#define NL "\015\012"
#define W 800
#define H 600
#define VDMA_BASE XPAR_VDMA_0_BASEADDR

/* AXI VDMA MM2S register map (PG020) */
#define MM2S_CR      0x00
#define MM2S_SR      0x04
#define MM2S_VSIZE   0x50
#define MM2S_HSIZE   0x54
#define MM2S_STRIDE  0x58
#define MM2S_ADDR1   0x5C

/* Memory byte order is B,G,R (pixel word 0x00RRGGBB, little endian). If the colours on the
 * monitor come out swapped (red <-> blue) set HDMI_SWAP_RB to 1. */
#ifndef HDMI_SWAP_RB
#define HDMI_SWAP_RB 0
#endif

static uint8_t fb[W * H * 3] __attribute__((aligned(64)));
static int ready;

int hdmi_init(void)
{
    memset(fb, 0x20, sizeof(fb));
    Xil_DCacheFlushRange((UINTPTR)fb, sizeof(fb));

    Xil_Out32(VDMA_BASE + MM2S_CR, 0x4);                        /* reset */
    for (int i = 0; i < 100000 && (Xil_In32(VDMA_BASE + MM2S_CR) & 0x4); i++) { }
    Xil_Out32(VDMA_BASE + MM2S_ADDR1, (uint32_t)(UINTPTR)fb);
    Xil_Out32(VDMA_BASE + MM2S_CR, 0x3);                        /* RS=1, circular park */
    Xil_Out32(VDMA_BASE + MM2S_STRIDE, W * 3);
    Xil_Out32(VDMA_BASE + MM2S_HSIZE, W * 3);
    Xil_Out32(VDMA_BASE + MM2S_VSIZE, H);                       /* writing VSIZE starts the transfer */
    ready = 1;
    return (Xil_In32(VDMA_BASE + MM2S_SR) & 0x1) ? -1 : 0;      /* halted = error */
}

void hdmi_present(const uint16_t *src, int w, int h)
{
    if (!ready || w != W || h != H) return;
    uint8_t *d = fb;
    for (int i = 0; i < W * H; i++) {
        uint16_t p = src[i];
        uint8_t r = (p >> 11) & 31, g = (p >> 5) & 63, b = p & 31;
        r = (r << 3) | (r >> 2); g = (g << 2) | (g >> 4); b = (b << 3) | (b >> 2);
#if HDMI_SWAP_RB
        d[0] = r; d[1] = g; d[2] = b;
#else
        d[0] = b; d[1] = g; d[2] = r;
#endif
        d += 3;
    }
    Xil_DCacheFlushRange((UINTPTR)fb, sizeof(fb));
}

void hdmi_print(void)
{
    xil_printf("HDMI: vdma sr=0x%x cr=0x%x" NL, Xil_In32(VDMA_BASE + MM2S_SR), Xil_In32(VDMA_BASE + MM2S_CR));
}
