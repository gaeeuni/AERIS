#ifndef N2_LINK_H
#define N2_LINK_H
#include "xil_types.h"
#include "runway_dma.h"
#include "a135.h"
/* Zybo -> N2 (L6): AXI UART Lite, Pmod JC1 TX, 230400 8N1. Spec: tools/N2_RUNWAY_CNN_spec.md (v0.2)
 * 16-byte packet, little endian:
 *  0-1 A5 5C | 2 seq | 3 flags (b0 CNN detected, b1 PL line valid) | 4 conf_pct | 5 0
 *  6-7 lateral_q15 | 8-9 tilt_x100 | 10-11 PL deviation*10 (signed) | 12-13 frame_id | 14-15 sum of bytes 0..13 */
#define N2_PKT_LEN 16
int  n2_link_init(void);                      /* 0 = OK */
void n2_link_send(const runway_result_t *r, const cnn_result_t *c, u16 frame_id);
void n2_link_send_panel(u8 uno_link_ok, u8 btn, u8 evt_seq, u8 evt_id, u8 page);  /* PANEL 0xA5 0x5D, 10 bytes */
u32  n2_link_sent(void); /* RUNWAY packets only */
u32  n2_link_dropped(void);
typedef struct { u32 sent, lock_drops, fifo_timeouts, max_hold_us; } n2_tx_stats_t;
void n2_link_tx_stats(n2_tx_stats_t *out);
/* Diagnostic counters only: no change to authority or freshness. */
typedef struct { u32 calls, uno_bad, legacy_ok, legacy_fail, challenge_missing,
    challenge_stale, bound_ok, bound_fail, last_challenge_age_ms, last_event_seq,
    last_event_id, last_counter, counter_jumps; } n2_panel_tx_diag_t;
void n2_link_panel_diag(n2_panel_tx_diag_t *out);
void n2_link_thermal_ack(const A135Therm *m);
void n2_link_preview(u8 entry,u32 boot,u32 event);
#endif
