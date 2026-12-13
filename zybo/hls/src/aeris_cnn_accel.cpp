#include <stdint.h>
#include <math.h>
#include "cnn_weights.h"

#include "aeris_cnn_accel.h"

// ReLU + 고정소수점 스케일 조정 (수식은 원본과 동일)
static inline int8_t act_quantize(int32_t acc, int shift) {
    if (acc <= 0) return 0; // ReLU
    int32_t val = acc >> shift;
    if (val > 127) val = 127;
    return (int8_t)val;
}

// 3x3 Stride=2 Padding=1 Convolution.
// 원본과 계산 결과는 같고(정수 덧셈), 하드웨어 구조만 바꿈:
//  - 한 클록에 3x3 = 9개 곱셈만 수행(입력 채널 루프를 파이프라인)
//  - 곱셈기 수: 레이어당 9개 -> 4개 레이어 합계 36 DSP 수준
//  - 입력 버퍼는 (h,w) 방향 3-way 순환 분할(9 뱅크)로 3x3 창을 동시에 읽음
//  - 가중치도 9 뱅크로 분할해 커널 9개 값을 동시에 읽음
template<int IN_C, int IN_H, int IN_W, int OUT_C, int OUT_H, int OUT_W>
void conv3x3_s2_relu(
    const int8_t in_buf[IN_C][IN_H][IN_W],
    int8_t out_buf[OUT_C][OUT_H][OUT_W],
    const int8_t weights[OUT_C * IN_C * 9],
    const int32_t bias[OUT_C],
    int right_shift
) {
    #pragma HLS ARRAY_PARTITION variable=weights cyclic factor=9 dim=1

    for (int oc = 0; oc < OUT_C; oc++) {
        for (int oh = 0; oh < OUT_H; oh++) {
            for (int ow = 0; ow < OUT_W; ow++) {
                int32_t sum = bias[oc];
                int ih_base = oh * 2 - 1;
                int iw_base = ow * 2 - 1;

                for (int ic = 0; ic < IN_C; ic++) {
                    #pragma HLS PIPELINE II=1
                    for (int kh = 0; kh < 3; kh++) {
                        for (int kw = 0; kw < 3; kw++) {
                            int ih = ih_base + kh;
                            int iw = iw_base + kw;
                            int8_t px = 0;
                            if (ih >= 0 && ih < IN_H && iw >= 0 && iw < IN_W) {
                                px = in_buf[ic][ih][iw];
                            }
                            int w_idx = ((oc * IN_C + ic) * 3 + kh) * 3 + kw;
                            sum += (int32_t)px * (int32_t)weights[w_idx];
                        }
                    }
                }
                out_buf[oc][oh][ow] = act_quantize(sum, right_shift);
            }
        }
    }
}

// 최상위(Top) 가속기 함수
void aeris_cnn_accel(
    hls::stream<axis_px_t> &s_axis,
    uint8_t *out_detected,
    uint8_t *out_conf_pct,
    int16_t *out_lateral_q15,
    int16_t *out_tilt_deg_x100
) {
    #pragma HLS INTERFACE axis port=s_axis
    #pragma HLS INTERFACE s_axilite port=out_detected      bundle=CTRL
    #pragma HLS INTERFACE s_axilite port=out_conf_pct      bundle=CTRL
    #pragma HLS INTERFACE s_axilite port=out_lateral_q15   bundle=CTRL
    #pragma HLS INTERFACE s_axilite port=out_tilt_deg_x100 bundle=CTRL
    #pragma HLS INTERFACE s_axilite port=return            bundle=CTRL

    // 온칩 피처맵 버퍼
    static int8_t feat0[1][96][160];
    static int8_t feat1[8][48][80];
    static int8_t feat2[16][24][40];
    static int8_t feat3[32][12][20];
    static int8_t feat4[32][6][10];
    #pragma HLS ARRAY_PARTITION variable=feat0 cyclic factor=3 dim=2
    #pragma HLS ARRAY_PARTITION variable=feat0 cyclic factor=3 dim=3
    #pragma HLS ARRAY_PARTITION variable=feat1 cyclic factor=3 dim=2
    #pragma HLS ARRAY_PARTITION variable=feat1 cyclic factor=3 dim=3
    #pragma HLS ARRAY_PARTITION variable=feat2 cyclic factor=3 dim=2
    #pragma HLS ARRAY_PARTITION variable=feat2 cyclic factor=3 dim=3
    #pragma HLS ARRAY_PARTITION variable=feat3 cyclic factor=3 dim=2
    #pragma HLS ARRAY_PARTITION variable=feat3 cyclic factor=3 dim=3

    // 1단계: 640x360 스트림 수신 -> y[144..335] 크롭 & 4x2 평균 풀링 -> 160x96 INT8
    // 4개 가로 픽셀을 레지스터(grp)에 먼저 합산하고, 4픽셀마다 한 번만 row_acc에 접근한다.
    // (계산 결과는 원본과 동일: 8픽셀 합 >> 3)
    uint16_t row_acc[160];
    #pragma HLS DEPENDENCE variable=row_acc inter false
    uint16_t grp = 0;

    for (int y = 0; y < 360; y++) {
        for (int x = 0; x < 640; x++) {
            #pragma HLS PIPELINE II=1
            axis_px_t pkt = s_axis.read();
            uint8_t px = pkt.data;

            if (y >= 144 && y < 336) {
                int cy = y - 144;
                grp = ((x & 3) == 0) ? (uint16_t)px : (uint16_t)(grp + px);
                if ((x & 3) == 3) {
                    int bx = x >> 2; // 0..159
                    if ((cy & 1) == 0) {
                        row_acc[bx] = grp;
                    } else {
                        int by = cy >> 1; // 0..95
                        uint16_t total = (uint16_t)(row_acc[bx] + grp);
                        int16_t avg = (int16_t)(total >> 3) - 128; // [0,255] -> [-128,127]
                        if (avg < -128) avg = -128;
                        if (avg >  127) avg =  127;
                        feat0[0][by][bx] = (int8_t)avg;
                    }
                }
            }
        }
    }

    // 2단계: 4단 Conv3x3 Stride=2 백본 추론 (원본과 동일한 크기/시프트)
    conv3x3_s2_relu<1,  96, 160, 8,  48, 80>(feat0, feat1, CONV1_W, CONV1_B, CONV1_SHIFT);
    conv3x3_s2_relu<8,  48, 80,  16, 24, 40>(feat1, feat2, CONV2_W, CONV2_B, CONV2_SHIFT);
    conv3x3_s2_relu<16, 24, 40,  32, 12, 20>(feat2, feat3, CONV3_W, CONV3_B, CONV3_SHIFT);
    conv3x3_s2_relu<32, 12, 20,  32, 6,  10>(feat3, feat4, CONV4_W, CONV4_B, CONV4_SHIFT);

    // 3단계 (v3): 세로 2칸씩 평균(6 -> 3), 가로 10칸 유지 (32채널 x 3 x 10 = 960차원, 순서 [c][h][w])
    int32_t gap[960];
    for (int c = 0; c < 32; c++) {
        for (int h = 0; h < 3; h++) {
            for (int w = 0; w < 10; w++) {
                #pragma HLS PIPELINE II=1
                gap[(c * 3 + h) * 10 + w] = ((int32_t)feat4[c][2 * h][w] + (int32_t)feat4[c][2 * h + 1][w]) >> 1;
            }
        }
    }

    // 4단계 (v3): Head Fully-Connected (960 -> 3)
    float logits[3];
    for (int o = 0; o < 3; o++) {
        int32_t acc = FC_LINE_B[o];
        for (int i = 0; i < 960; i++) {
            #pragma HLS PIPELINE II=1
            acc += gap[i] * (int32_t)FC_LINE_W[o * 960 + i];
        }
        logits[o] = (float)acc * FC_LINE_INV_SCALE;
    }

    // 5단계: Sigmoid / Tanh 후처리
    float prob = 1.0f / (1.0f + expf(-logits[0]));
    uint8_t conf_pct = (uint8_t)(prob * 100.0f);
    uint8_t detected = (conf_pct >= 50) ? 1 : 0;

    float lat_norm  = tanhf(logits[1]);          // -1.0 ~ +1.0
    float tilt_norm = tanhf(logits[2]);          // -1.0 ~ +1.0
    float tilt_deg  = tilt_norm * 75.0f;         // -75.0 ~ +75.0 deg (v3)

    *out_detected      = detected;
    *out_conf_pct      = conf_pct;
    *out_lateral_q15   = detected ? (int16_t)(lat_norm * 32767.0f) : 0;
    *out_tilt_deg_x100 = detected ? (int16_t)(tilt_deg * 100.0f)   : 0;
}
