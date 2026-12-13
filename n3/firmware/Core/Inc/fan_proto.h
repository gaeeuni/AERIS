/*
 * fan_proto.h - frames of the N3 <-> N4 (teammate's Fan firmware, fan_app.c) UART link. Pure C, no RTOS/HAL.
 * Usage: fan_proto_build_req() on N3 TX; feed every RX byte to fan_proto_feed() and, on 1, read the status.
 *
 * Frame:  A5 5A | LEN u8 | TYPE u8 | PAYLOAD[LEN] | CRC16 LE      little endian, 115200 8N1
 *   CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over LEN, TYPE, PAYLOAD  (same CRC as the team ICD)
 *   TYPE 0x21 N3 -> N4 request:  duty % u8 | flags u8 (bit0 clear fault latch, bit1 test: cut the fan) | seq u8 | case temp u8
 *     case temp = twin's case temperature x 2 [0.5 C], 0 = unknown; N4 only uses it for the fan LED colour
 *   TYPE 0x11 N4 -> N3 COOL_STATUS (team ICD, 16 bytes, unaligned fields):
 *     0 boot u32, 4 state u8, 5 reason u16, 7 valid u16, 9 rpm u16, 11 duct u16, 13 command u16 (duty x100), 15 flags u8
 */
#ifndef FAN_PROTO_H
#define FAN_PROTO_H

#include <stdint.h>

#define FAN_TYPE_STATUS   0x11U
#define FAN_TYPE_REQ      0x21U
#define FAN_STATUS_LEN    16U
#define FAN_REQ_FRAME     10U
#define FAN_REQ_CLEAR     0x01U
#define FAN_REQ_CUT       0x02U     /* test: cut the fan power while this bit is set (level, not edge) */

/* state: same values as fan_app.c */
enum { COOL_INIT = 0, COOL_NORMAL = 1, COOL_DEGRADED = 2, COOL_FAULT = 3, COOL_UNKNOWN = 4 };

/* automatic fan thresholds on the twin's case temperature (NTC-corrected) [C] */
#define FAN_ON_C          35.0f
#define FAN_OFF_C         32.0f

#define FAN_VAL_RPM       0x0001U
#define FAN_FLG_LATCHED   0x01U
#define FAN_FLG_INJECTED  0x02U
#define FAN_FLG_WD        0x04U
#define FAN_FLG_LINKLOST  0x08U
#define FAN_FLG_MANUAL    0x10U

typedef struct {
    uint32_t boot_id;
    uint8_t  state;         /* COOL_* */
    uint16_t reason;
    uint16_t valid;
    uint16_t rpm;
    uint16_t cmd_x100;      /* commanded duty, 0..10000 */
    uint8_t  flags;         /* FAN_FLG_* */
} fan_status_t;

typedef struct {
    uint8_t st, len, idx;
    uint8_t buf[2 + FAN_STATUS_LEN + 2];   /* LEN TYPE payload CRC */
} fan_parser_t;

uint16_t fan_proto_crc16(const uint8_t *d, uint16_t n);
uint8_t  fan_proto_build_req(uint8_t *f, uint8_t duty_pct, uint8_t flags, uint8_t seq, uint8_t temp_x2);   /* returns FAN_REQ_FRAME */
uint8_t  fan_proto_temp(float t_case);      /* C -> 0.5 C steps for the request, 0 = unknown */
/* 1 = COOL_STATUS decoded into *out, 0 = nothing yet, -1 = bad CRC / length */
int      fan_proto_feed(fan_parser_t *p, uint8_t b, fan_status_t *out);
/* automatic fan demand 0/1/2: OFF until the case reaches FAN_ON_C, then at least 50 % until it is below FAN_OFF_C.
 * rec = twin recommendation, which picks 50 or 100 % while the fan is on. prev = last demand. */
uint8_t  fan_demand(float t_case, uint8_t rec, uint8_t prev);
/* twin fan mode 0/1/2 from the real fan state: 0 = not turning, one step lower when degraded */
uint8_t  fan_proto_mode(const fan_status_t *s);

#endif
