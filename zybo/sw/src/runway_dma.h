#ifndef RUNWAY_DMA_H
#define RUNWAY_DMA_H
#include "xil_types.h"

#define RUNWAY_BASE   0x40000000u
#define RW_CTRL       0x00
#define RW_STATUS     0x04
#define RW_THRESH     0x08
#define RW_ROI_X      0x0C
#define RW_ROI_Y      0x10
#define RW_SPLIT_Y    0x14
#define RW_RUN_LEN    0x18
#define RW_MIN_CNT    0x1C
#define RW_FRAME_CNT  0x20
#define RW_TOP_CNT    0x24
#define RW_TOP_SUM_X  0x28
#define RW_BOT_CNT    0x2C
#define RW_BOT_SUM_X  0x30
#define RW_PIX_MINMAX 0x34
#define RW_PIX_SUM    0x38
#define RW_VERSION    0x3C

typedef struct {
    u32 frame_cnt, status;
    u32 top_cnt, top_sum_x, bot_cnt, bot_sum_x;
    u32 pix_minmax, pix_sum;
} runway_result_t;

/* CNN (HLS IP aeris_cnn_accel) outputs, base 0x40010000 */
#define CNN_BASE          0x40010000u
typedef struct {
    u8  detected;       /* 0/1 */
    u8  conf_pct;       /* 0..100 */
    s16 lateral_q15;    /* +-32767 = +-320 px */
    s16 tilt_x100;      /* deg*100 */
    u8  valid;          /* 1 = result read this frame */
} cnn_result_t;

int  runway_dma_init(const u8 *frame, u32 len);   /* 0 = OK; also creates the DMA task */
void runway_frame_ready(void);                    /* call when a full frame is in the buffer */
void runway_print_last(void);                     /* prints last result (for stat task) */
#endif
