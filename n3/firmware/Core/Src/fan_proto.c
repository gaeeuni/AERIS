/* fan_proto.c - see fan_proto.h. Frame builder / parser for the N3 <-> N4 fan link (no RTOS, no HAL). */
#include "fan_proto.h"

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }

uint16_t fan_proto_crc16(const uint8_t *d, uint16_t n)
{
    uint16_t c = 0xFFFFU;
    while (n--) {
        c ^= (uint16_t)((uint16_t)*d++ << 8);
        for (int i = 0; i < 8; i++) c = (c & 0x8000U) ? (uint16_t)((c << 1) ^ 0x1021U) : (uint16_t)(c << 1);
    }
    return c;
}

uint8_t fan_proto_build_req(uint8_t *f, uint8_t duty_pct, uint8_t flags, uint8_t seq, uint8_t temp_x2)
{
    f[0] = 0xA5U; f[1] = 0x5AU;
    f[2] = 4U;    f[3] = FAN_TYPE_REQ;
    f[4] = (duty_pct > 100U) ? 100U : duty_pct;
    f[5] = flags;
    f[6] = seq;
    f[7] = temp_x2;
    uint16_t c = fan_proto_crc16(&f[2], 6U);
    f[8] = (uint8_t)c; f[9] = (uint8_t)(c >> 8);
    return FAN_REQ_FRAME;
}

int fan_proto_feed(fan_parser_t *p, uint8_t b, fan_status_t *out)
{
    switch (p->st) {
    case 0: p->st = (b == 0xA5U) ? 1U : 0U; return 0;
    case 1: p->st = (b == 0x5AU) ? 2U : (b == 0xA5U) ? 1U : 0U; return 0;
    case 2:
        if (b != FAN_STATUS_LEN) { p->st = (b == 0xA5U) ? 1U : 0U; return -1; }   /* the only frame N4 sends */
        p->len = b; p->buf[0] = b; p->idx = 1U; p->st = 3U;
        return 0;
    default: break;
    }
    p->buf[p->idx++] = b;
    if (p->idx < (uint8_t)(p->len + 4U)) return 0;
    p->st = 0U;
    if (rd16(&p->buf[p->len + 2U]) != fan_proto_crc16(p->buf, (uint16_t)(p->len + 2U))) return -1;
    if (p->buf[1] != FAN_TYPE_STATUS) return 0;

    const uint8_t *q = &p->buf[2];
    out->boot_id  = (uint32_t)rd16(q) | ((uint32_t)rd16(q + 2) << 16);
    out->state    = q[4];
    out->reason   = rd16(q + 5);
    out->valid    = rd16(q + 7);
    out->rpm      = rd16(q + 9);
    out->cmd_x100 = rd16(q + 13);
    out->flags    = q[15];
    return 1;
}

uint8_t fan_proto_temp(float t_case)
{
    if (!(t_case > 0.0f)) return 0U;                     /* also NaN */
    return (t_case >= 127.0f) ? 254U : (uint8_t)(t_case * 2.0f + 0.5f);
}

uint8_t fan_demand(float t_case, uint8_t rec, uint8_t prev)
{
    uint8_t on = (prev > 0U) ? (t_case >= FAN_OFF_C) : (t_case >= FAN_ON_C);
    if (!on) return 0U;
    return (rec >= 2U) ? 2U : 1U;
}

uint8_t fan_proto_mode(const fan_status_t *s)
{
    if (!(s->valid & FAN_VAL_RPM) || s->rpm == 0U) return 0U;      /* no tach pulse: no cooling to count on */
    uint8_t m = (s->cmd_x100 >= 7500U) ? 2U : 1U;                  /* many 4-pin fans keep turning at 0 % -> 1 */
    if (s->state == COOL_DEGRADED && m > 0U) m--;
    return m;
}
