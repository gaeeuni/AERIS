#ifndef AERIS_CNN_ACCEL_H
#define AERIS_CNN_ACCEL_H
#include <hls_stream.h>
#include <ap_axi_sdata.h>
#include <stdint.h>

/* 8-bit mono pixel stream (AXI DMA MM2S compatible: TDATA/TKEEP/TSTRB/TLAST, no TUSER/TID) */
typedef ap_axiu<8, 0, 0, 0> axis_px_t;

void aeris_cnn_accel(
    hls::stream<axis_px_t> &s_axis,
    uint8_t *out_detected,
    uint8_t *out_conf_pct,
    int16_t *out_lateral_q15,
    int16_t *out_tilt_deg_x100);
#endif
