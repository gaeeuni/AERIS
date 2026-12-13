/* test_flight_link.c - does the flight side understand N3? Runs N3's real encoder and divert decision (therm_health.c)
 * against the team's shared protocol header zybo/sw/src/a135.h: N3 -> N1 relay -> N2 relay -> Zybo, and the ACK back.
 * Usage: sh run.sh */
#include <stdio.h>
#include <string.h>
#include "../../../zybo/sw/src/a135.h"
#include "fan_proto.h"
#include "therm_health.h"

static int fails;
#define CHECK(c) do { int ok_ = (c); printf("%s  %s\n", ok_ ? "PASS" : "FAIL", #c); fails += !ok_; } while (0)

#define BOOT3 0xB0070001U
static uint32_t now, faultAt, divertAt;
static th_state_t st; static th_in_t in; static th_msg_t msg; static uint16_t seq;
static A135Relay n1, n2; static A135Fixed l6; static A135Therm z;      /* z = last message the Zybo got */
static int frames, bad;

static void step(void)                                                 /* 10 ms of the whole chain */
{
    uint8_t p[TH_PAYLOAD], f[TH_FRAME_MAX], w[64]; A135Therm m;
    now += 10;
    if (now % 1000 == 0) th_eval(&st, &in, &msg);                      /* TwinTask: 1 Hz */
    if (now % 100 == 0) {                                              /* GwTask: 10 Hz */
        th_pack(p, &msg, BOOT3, 20);
        int n = th_frame(f, TH_TYPE_HEALTH, BOOT3, seq++, now, (uint16_t)(TH_HFLG_VALID | (msg.event ? TH_HFLG_ACK_REQ : 0)), p, TH_PAYLOAD);
        if (a135_parse_cobs(f, (size_t)n - 1, &m) && m.src == A135_N3 && m.dst == A135_N1) a135_relay_rx(&n1, &m, now); else bad++;
    }
    if (a135_relay_due(&n1, &m, A135_N1, A135_N2, 11, now)) {          /* L3: same COBS frame */
        size_t n = a135_pack_cobs(&m, w);
        if (n && a135_parse_cobs(w, n - 1, &m)) a135_relay_rx(&n2, &m, now); else bad++;
    }
    if (a135_relay_due(&n2, &m, A135_N2, A135_ZYBO, 12, now)) {        /* L6: A5 B4 envelope */
        size_t n = a135_wrap(&m, w);
        for (size_t i = 0; i < n; i++) {
            int r = a135_feed(&l6, w[i]);
            if (r > 0 && a135_unwrap(l6.b, (size_t)r, &z)) frames++; else if (r < 0) bad++;
        }
    }
    if (!divertAt && frames && z.p[8] == TH_LIMIT) divertAt = now;
}
static void run(uint32_t ms) { for (uint32_t e = 0; e < ms; e += 10) step(); }
static uint32_t event(void) { return a135_u32(z.p + 4); }
static int caseC100(void) { return a135_i16(z.p + 14); }

int main(void)
{
    in = (th_in_t){ .twin_ok = 1, .case_ok = 1, .amb_ok = 1, .n4_ok = 1, .heater = 1, .n4_state = COOL_NORMAL, .t_case = 33.12f, .t_amb = 26.5f };
    puts("-- normal flight");
    run(5000);
    CHECK(frames > 40 && bad == 0 && z.p[8] == TH_NORMAL && event() == 0);
    CHECK(a135_u32(z.p) == BOOT3 && caseC100() == 3312 && a135_i16(z.p + 16) == 2650 && (a135_u16(z.p + 11) & 1));

    puts("-- fault button: severity 3 at the Zybo within 10 s, for every phase of the 1 s decision");
    uint32_t lo = 99999, hi = 0;
    for (int k = 0; k < 5; k++) {
        in.injected = 0; memset(&st, 0, sizeof st); run(1500);         /* N3 normal again, then restart the relays */
        memset(&n1, 0, sizeof n1); memset(&n2, 0, sizeof n2); memset(&z, 0, sizeof z);
        run(2000 + 210 * k); divertAt = 0;
        int before = z.p[8];
        in.injected = 1; faultAt = now; run(12000);
        uint32_t t = divertAt ? divertAt - faultAt : 99999;
        if (before != TH_NORMAL) { puts("FAIL  not normal before the fault"); fails++; }
        if (t < lo) lo = t;
        if (t > hi) hi = t;
    }
    printf("button -> severity 3 at the Zybo: %lu to %lu ms\n", (unsigned long)lo, (unsigned long)hi);
    CHECK(lo > 7000 && hi < 10000);
    CHECK(z.p[8] == TH_LIMIT && event() == 1 && (a135_u16(z.p + 9) & TH_RSN_INJECTED) && (z.p[13] & TH_FLG_TEST));

    puts("-- ACK built by the team code is accepted by N3's parser");
    { A135Therm a; uint8_t w[A135_WIRE_MAX]; th_rx_t rx; th_hdr_t h; int got = 0; memset(&rx, 0, sizeof rx);
      a135_ack(&a, &n1.last, A135_N1, A135_N3, 11, 1, now, 0);
      size_t n = a135_pack_cobs(&a, w); for (size_t i = 0; i < n; i++) got += th_rx_feed(&rx, w[i], &h) == 1;
      CHECK(got == 1 && h.type == TH_TYPE_ACK && h.src == TH_NODE_N1 && h.dst == TH_NODE_N3 && h.len == TH_ACK_PAYLOAD
            && a135_u32(h.payload + 1) == BOOT3 && a135_u32(h.payload + 6) == 1); }

    puts("-- 'c' on N3: N3 is normal again, but the relay keeps severity 3 until it restarts (a135_relay_rx)");
    in.injected = 0; th_reset(&st); run(6000);
    CHECK(msg.severity == TH_NORMAL && msg.event == 0);
    CHECK(z.p[8] == TH_LIMIT && event() == 1);
    puts("-- a new fault still gets through as a new event");
    in.injected = 1; run(12000);
    CHECK(msg.event == 2 && event() == 2 && z.p[8] == TH_LIMIT);

    puts(fails ? "FAILED" : "ALL PASSED");
    return fails;
}
