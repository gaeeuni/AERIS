/* therm_health.c - see therm_health.h */
#include "therm_health.h"
#include "fan_proto.h"      /* fan_proto_crc16, COOL_* */

#include <math.h>
#include <string.h>

static void up(uint16_t *c) { if (*c < 0xFFFFU) (*c)++; }

static int16_t c100(float t)
{
    float v = t * 100.0f;
    return (int16_t)(v > 32767.0f ? 32767.0f : v < -32768.0f ? -32768.0f : v < 0.0f ? v - 0.5f : v + 0.5f);
}

void th_reset(th_state_t *s)
{
    s->reset_req = s->latched;
    s->ok_s = 0;
    s->fail_s = s->stop_s = s->nodrop_s = 0;
}

void th_eval(th_state_t *s, const th_in_t *in, th_msg_t *out)
{
    bool case_ok = in->twin_ok && in->case_ok;
    bool turning = in->n4_ok && in->fan_turning;
    bool missing = in->want_fan && !turning;
    bool fail    = missing || in->injected;             /* a test fault (button) counts at any temperature */
    uint16_t rsn = 0;

    if (!fail) s->fail_s = 0; else up(&s->fail_s);
    /* confirmed fan failure: N4 measures 0 rpm while the heated motor needs the fan, or a test fault */
    if (in->injected || (missing && in->n4_ok && in->heater && case_ok && in->t_case >= FAN_OFF_C)) up(&s->stop_s);
    else s->stop_s = 0;
    /* N4 silent, rpm unknown: did the case cool down anyway? */
    if (!missing || !case_ok || !in->heater) s->nodrop_s = 0;
    else if (s->nodrop_s == 0U || in->t_case < s->t_ref - COOL_DROP_K) { s->t_ref = in->t_case; s->nodrop_s = 1U; }
    else up(&s->nodrop_s);
    if (case_ok && in->t_case >= TEMP_LIMIT_C) up(&s->hot_s); else s->hot_s = 0;

    bool slow = in->n4_ok && in->n4_state == COOL_DEGRADED;
    if (s->hot_s >= TEMP_LIMIT_S)            rsn |= TH_RSN_TEMP_LIMIT;
    if (s->fail_s >= FAIL_WARN_S || slow)    rsn |= TH_RSN_COOL_FAIL;
    if (!in->case_ok)                        rsn |= TH_RSN_PROBE;
    if (!in->n4_ok)                          rsn |= TH_RSN_N4_EXPIRED;
    if (in->injected)                        rsn |= TH_RSN_INJECTED;
    if (in->hw_cutoff)                       rsn |= TH_RSN_HW_CUTOFF;

    /* hot, or (fan stopped later, on the cool plateau) measurably warming up again */
    bool warm  = in->t_case >= HOT_C || (in->t_case >= FAN_OFF_C && in->t_case >= s->t_ref + WARM_UP_K);
    bool limit = (rsn & TH_RSN_TEMP_LIMIT) || s->stop_s >= FAIL_LIMIT_S ||
                 (!in->n4_ok && case_ok && warm && s->nodrop_s > SILENT_LIMIT_S);
    if (limit && !s->latched) {
        s->latched = true;
        s->reset_req = false;
        s->latched_reason = 0;
        s->latched_flags = in->injected ? TH_FLG_TEST : 0U;
        s->events++;
    }
    if (s->latched) s->latched_reason |= rsn & (uint16_t)(TH_RSN_TEMP_LIMIT | TH_RSN_COOL_FAIL | TH_RSN_N4_EXPIRED |
                                                          TH_RSN_INJECTED);

    /* explicit reset: released only after 3 healthy seconds */
    bool healthy = case_ok && in->t_case < TEMP_LIMIT_C && in->n4_ok && in->n4_state == COOL_NORMAL &&
                   !fail && !in->injected && !in->hw_cutoff;
    if (s->reset_req && healthy) up(&s->ok_s); else s->ok_s = 0;
    if (s->ok_s >= 3U) { s->latched = false; s->reset_req = false; s->ok_s = 0; }

    memset(out, 0, sizeof *out);
    if (s->latched) {
        out->severity = TH_LIMIT;
        out->event    = s->events;
        out->flags    = (uint8_t)(TH_FLG_LATCHED | s->latched_flags | (s->reset_req ? TH_FLG_RESET_PENDING : 0U));
        rsn |= s->latched_reason;
    } else if (!in->case_ok)                                        out->severity = TH_UNKNOWN;
    else if (!in->twin_ok)                                          out->severity = TH_INIT;
    else if (rsn & (TH_RSN_COOL_FAIL | TH_RSN_HW_CUTOFF))           out->severity = TH_WARNING;
    else if (!in->n4_ok)                                            out->severity = TH_UNKNOWN;
    else                                                            out->severity = TH_NORMAL;
    if (in->injected) out->flags |= TH_FLG_TEST;

    out->reason   = rsn;
    out->n4_state = in->n4_ok ? in->n4_state : (uint8_t)COOL_UNKNOWN;
    out->valid    = TH_VAL_EVAL;
    if (case_ok)                          { out->valid |= TH_VAL_CASE; out->case_c100 = c100(in->t_case); }
    if (in->amb_ok && !isnan(in->t_amb))  { out->valid |= TH_VAL_AMB;  out->amb_c100  = c100(in->t_amb); }
    if (in->n4_ok)                          out->valid |= TH_VAL_N4;
}

/* ------------------------------ frames ------------------------------ */
static uint8_t *w16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *w32(uint8_t *p, uint32_t v) { return w16(w16(p, (uint16_t)v), (uint16_t)(v >> 16)); }
static uint16_t r16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t r32(const uint8_t *p) { return r16(p) | ((uint32_t)r16(p + 2) << 16); }

void th_pack(uint8_t p[TH_PAYLOAD], const th_msg_t *m, uint32_t boot, uint16_t age_ms)
{
    w32(p, boot);
    w32(p + 4, m->event);
    p[8] = m->severity;
    w16(p + 9, m->reason);
    w16(p + 11, (uint16_t)(m->valid | TH_VAL_AGE));
    p[13] = m->flags;
    w16(p + 14, (uint16_t)m->case_c100);
    w16(p + 16, (uint16_t)m->amb_c100);
    w16(p + 18, age_ms);
    p[20] = m->n4_state;
}

uint8_t th_frame(uint8_t *out, uint8_t type, uint32_t session, uint16_t seq, uint32_t tick_ms, uint16_t flags,
                 const uint8_t *payload, uint8_t len)
{
    uint8_t raw[TH_HEADER + TH_PAYLOAD + 2U], *p = raw;
    *p++ = TH_VERSION; *p++ = type; *p++ = TH_NODE_N3; *p++ = TH_NODE_N1;
    p = w32(p, session);
    p = w16(p, seq);
    p = w32(p, tick_ms);
    p = w16(p, len);
    p = w16(p, flags);
    memcpy(p, payload, len);
    p += len;
    p = w16(p, fan_proto_crc16(raw, (uint16_t)(p - raw)));

    uint8_t n = (uint8_t)(p - raw), o = 1U, code_at = 0U, code = 1U;      /* COBS; n < 254, so no long blocks */
    for (uint8_t i = 0; i < n; i++) {
        if (raw[i]) { out[o++] = raw[i]; code++; }
        else        { out[code_at] = code; code_at = o++; code = 1U; }
    }
    out[code_at] = code;
    out[o++] = 0U;
    return o;
}

int th_rx_feed(th_rx_t *r, uint8_t b, th_hdr_t *h)
{
    if (b != 0U) {                                                         /* undo COBS on the fly */
        if (r->bad) return 0;
        if (r->left == 0U) {
            if (r->code != 0U && r->code != 0xFFU) {                       /* a finished block stands for a zero */
                if (r->n >= sizeof r->buf) { r->bad = true; return 0; }
                r->buf[r->n++] = 0U;
            }
            r->code = b;
            r->left = (uint8_t)(b - 1U);
        } else {
            if (r->n >= sizeof r->buf) { r->bad = true; return 0; }
            r->buf[r->n++] = b;
            r->left--;
        }
        return 0;
    }
    uint8_t n = r->n;
    bool bad = r->bad || r->left != 0U, empty = (r->code == 0U);
    r->n = r->code = r->left = 0U;
    r->bad = false;
    if (empty) return 0;
    const uint8_t *q = r->buf;
    if (bad || n < TH_HEADER + 2U || q[0] != TH_VERSION || r16(q + 14) != n - TH_HEADER - 2U ||
        r16(q + n - 2U) != fan_proto_crc16(q, (uint16_t)(n - 2U))) return -1;
    h->type = q[1]; h->src = q[2]; h->dst = q[3];
    h->session = r32(q + 4);
    h->seq   = r16(q + 8);
    h->len   = r16(q + 14);
    h->flags = r16(q + 16);
    h->payload = q + TH_HEADER;
    return 1;
}
