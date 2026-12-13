/*
 * therm_health.h - cooling-failure decision and the THERM_HEALTH message N3 -> N1 (-> N2 -> Zybo: divert).
 * Pure C, no RTOS/HAL: N1 can reuse this file pair as the reference encoder / decoder.
 * Usage: th_eval() once per second; th_frame() builds the bytes for USART3; received bytes go to th_rx_feed().
 *
 * Decision (flight scenario):
 *   NORMAL         fan not needed, or needed and turning
 *   WARNING        fan needed but not turning for FAIL_WARN_S (or fan slow, or heater cut off)
 *   LIMIT_REACHED  latched divert event, sent less than 10 s after the fault:
 *                    test fault (button, 'x', 'v') for FAIL_LIMIT_S, at any temperature, heater on or off
 *                    real fault: heater on, fan needed, N4 measures 0 rpm for FAIL_LIMIT_S
 *                  N4 really silent (rpm unknown): the case did not cool down by COOL_DROP_K within SILENT_LIMIT_S
 *                  case >= TEMP_LIMIT_C for TEMP_LIMIT_S
 *   UNKNOWN        no case temperature, or N4 silent while nothing above applies
 * The event stays latched until an explicit test reset AND the cooling is healthy again.
 *
 * Frame (team ICD): COBS( header 18 B | payload | CRC16 LE ) 00, little endian, CRC-16/CCITT-FALSE over header+payload
 *   header: ver u8, type u8, src u8, dst u8, session u32, seq u16, tick_ms u32, len u16, flags u16
 */
#ifndef THERM_HEALTH_H
#define THERM_HEALTH_H

#include <stdbool.h>
#include <stdint.h>

/* decision parameters (demo values, not engine limits). One evaluation per second: the 9th one after a fault is
 * 8-9 s later, so N1 has the divert event within 10 s. The case temperature changes too little in that time to
 * confirm the failure (2026-12-12 rig log: 0.9-1.3 K in 30 s), so a broken tacho wire also leads to a divert */
#define FAIL_WARN_S     5U        /* spin-up takes about 2 s */
#define FAIL_LIMIT_S    9U
#define SILENT_LIMIT_S  60U       /* N4 silent: the fan may still turn (N4 goes to 100 %), so watch the case longer */
#define COOL_DROP_K     0.3f
#define HOT_C           34.5f     /* about the fan-on temperature or above: 'did not cool down' is enough */
#define WARM_UP_K       0.3f      /* below HOT_C the case must really have warmed up since the cooling went missing */
#define TEMP_LIMIT_C    40.0f
#define TEMP_LIMIT_S    5U

enum { TH_INIT = 0, TH_NORMAL = 1, TH_WARNING = 2, TH_LIMIT = 3, TH_UNKNOWN = 4 };   /* severity */

#define TH_RSN_TEMP_LIMIT   0x0001U
#define TH_RSN_COOL_FAIL    0x0002U   /* cooling requested but the fan does not turn / is slow */
#define TH_RSN_PROBE        0x0004U   /* case sensor invalid */
#define TH_RSN_N4_EXPIRED   0x0008U
#define TH_RSN_INJECTED     0x0010U   /* test injection */
#define TH_RSN_HW_CUTOFF    0x0020U   /* N3 switched the motor driver off */

#define TH_VAL_CASE   0x0001U
#define TH_VAL_AMB    0x0002U
#define TH_VAL_N4     0x0004U
#define TH_VAL_EVAL   0x0008U
#define TH_VAL_AGE    0x0010U

#define TH_FLG_LATCHED        0x01U
#define TH_FLG_TEST           0x02U
#define TH_FLG_RESET_PENDING  0x04U

typedef struct {                  /* inputs of one evaluation */
    bool    twin_ok, case_ok, amb_ok, n4_ok;
    bool    heater, want_fan, fan_turning, injected, hw_cutoff;
    uint8_t n4_state;             /* COOL_* */
    float   t_case, t_amb;
} th_in_t;

typedef struct {                  /* THERM_HEALTH content */
    uint32_t event;               /* 0 = none */
    uint8_t  severity, flags, n4_state;
    uint16_t reason, valid;
    int16_t  case_c100, amb_c100;
} th_msg_t;

typedef struct {                  /* zero-initialise */
    uint32_t events;
    uint16_t latched_reason;
    uint8_t  latched_flags;
    bool     latched, reset_req;
    uint16_t fail_s, stop_s, nodrop_s, hot_s, ok_s;
    float    t_ref;
} th_state_t;

void th_eval(th_state_t *s, const th_in_t *in, th_msg_t *out);   /* call once per second */
void th_reset(th_state_t *s);                                     /* explicit test reset request */

/* ---- frames ---- */
#define TH_VERSION      1U
#define TH_TYPE_HELLO   0x01U
#define TH_TYPE_ACK     0x02U
#define TH_TYPE_HEALTH  0x21U
#define TH_NODE_N1      2U
#define TH_NODE_N3      4U
#define TH_HFLG_VALID   0x0001U   /* header flags (bit order proposed by the cooling team) */
#define TH_HFLG_TEST    0x0002U
#define TH_HFLG_ACK_REQ 0x0004U
#define TH_HEADER       18U
#define TH_PAYLOAD      21U
#define TH_ACK_PAYLOAD  11U       /* node u8, boot u32, type u8, event u32, result u8 (0 accepted 1 duplicate 2 rejected) */
#define TH_MAX_PAYLOAD  96U
#define TH_FRAME_MAX    (TH_HEADER + TH_PAYLOAD + 2U + 2U)   /* longest frame N3 sends, COBS code and 00 included */

void    th_pack(uint8_t p[TH_PAYLOAD], const th_msg_t *m, uint32_t boot, uint16_t age_ms);
/* returns the number of bytes written to out (at most TH_HEADER + len + 4); len <= TH_PAYLOAD */
uint8_t th_frame(uint8_t *out, uint8_t type, uint32_t session, uint16_t seq, uint32_t tick_ms, uint16_t flags,
                 const uint8_t *payload, uint8_t len);

typedef struct { uint8_t buf[TH_HEADER + TH_MAX_PAYLOAD + 2U]; uint8_t n, code, left; bool bad; } th_rx_t;   /* zero-initialise */
typedef struct { uint8_t type, src, dst; uint32_t session; uint16_t seq, flags, len; const uint8_t *payload; } th_hdr_t;
/* 1 = valid frame in *h (payload points into r->buf until the next byte is fed), 0 = nothing yet, -1 = damaged frame */
int     th_rx_feed(th_rx_t *r, uint8_t b, th_hdr_t *h);

#endif
