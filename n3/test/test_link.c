/*
 * test_link.c - PC test of the N3 <-> N4 fan link using the REAL source files of both boards
 * (N3 fan_proto.c and the N4 fan_app.c with a fake HAL/RTOS). Usage: sh run.sh
 */
#include <stdio.h>
#include <string.h>
#include "stub.h"
#include "fan_proto.h"
#include "therm_health.h"
#define crc16 n4_crc16
#define COOL_INIT N4_INIT
#define COOL_NORMAL N4_NORMAL
#define COOL_DEGRADED N4_DEGRADED
#define COOL_FAULT N4_FAULT
#define COOL_UNKNOWN N4_UNKNOWN
#include "fan_app.c"

static int fails;
static uint8_t led[3];
void FanLed_Init(void) { }
int FanLed_Show(uint8_t r, uint8_t g, uint8_t b) { led[0] = r; led[1] = g; led[2] = b; return 1; }
int relay;
#define CHECK(c) do { int ok_ = (c); printf("%s  %s\n", ok_ ? "PASS" : "FAIL", #c); fails += !ok_; } while (0)

typedef struct { uint8_t d[512]; int size, n; } Q;
static Q qs[8]; static int nq;
TIM_TypeDef tim1 = { 2559, 0 }, tim4; TIM_HandleTypeDef htim1 = { &tim1, 0 }, htim4 = { &tim4, 0 };
UART_HandleTypeDef huart1 = { 1 }, huart2 = { 2 };
static SysTick_T st; SysTick_T *SysTick = &st;
static jmp_buf back; static int loops, held, timerOn; static TickType_t now;
static uint8_t wire[64]; static int wireN;

void stub_assert(const char *s) { printf("FAIL  assert %s\n", s); fails++; }
int stub_take(void *m) { (void)m; held++; return 1; }
int stub_give(void *m) { (void)m; held--; return 1; }
QueueHandle_t xQueueCreate(int n, int size) { (void)n; qs[nq].size = size; qs[nq].n = 0; return &qs[nq++]; }
int xQueueSend(QueueHandle_t h, const void *p, TickType_t t) { Q *q = h; (void)t; memcpy(q->d + q->n, p, q->size); q->n += q->size; return 1; }
int xQueueReceive(QueueHandle_t h, void *p, TickType_t t)
{
    Q *q = h;
    if (!q->n) { if (t != portMAX_DELAY && loops-- > 0) return 0; longjmp(back, 1); }
    memcpy(p, q->d, q->size); q->n -= q->size; memmove(q->d, q->d + q->size, q->n); return 1;
}
EventBits_t xEventGroupWaitBits(void *e, EventBits_t b, int c, int a, TickType_t t) { (void)e; (void)b; (void)c; (void)a; (void)t; if (loops-- > 0) return 0; longjmp(back, 1); }
void *stub_timer(void (*cb)(void *)) { (void)cb; return (void *)1; }
int xTimerReset(void *t, TickType_t w) { (void)t; (void)w; timerOn++; return 1; }
TickType_t xTaskGetTickCount(void) { return now; }
void vTaskDelayUntil(TickType_t *w, TickType_t d) { *w += d; now += d; if (loops-- <= 0) longjmp(back, 1); }
int xTaskCreate(void (*f)(void *), const char *n, int s, void *a, int p, TaskHandle_t *h) { (void)f; (void)n; (void)s; (void)a; (void)p; (void)h; return 1; }
int HAL_UART_Transmit(UART_HandleTypeDef *u, uint8_t *d, uint16_t n, uint32_t t) { (void)t; if (u->Instance == 1) { memcpy(wire, d, n); wireN = n; } return 0; }

static void run(void (*task)(void *), int n) { loops = n; if (!setjmp(back)) task(NULL); }
static void toN4(const uint8_t *f, int n) { for (int i = 0; i < n; i++) xQueueSend(qLinkRx, &f[i], 0); run(TaskLink, 0); run(TaskControl, 1); }
static float tCase;
static void request(uint8_t duty, uint8_t fl, uint8_t seq) { uint8_t f[FAN_REQ_FRAME]; fan_proto_build_req(f, duty, fl, seq, fan_proto_temp(tCase)); toN4(f, sizeof f); }
static fan_parser_t ps;
static int feedAll(const uint8_t *d, int n, fan_status_t *s, int *bad) { int got = 0; for (int i = 0; i < n; i++) { int r = fan_proto_feed(&ps, d[i], s); got += r > 0; *bad += r < 0; } return got; }
static fan_status_t status(void) { fan_status_t s; int bad = 0; memset(&s, 0xFF, sizeof s); run(TaskDiag, 1); run(TaskStatus, 1); CHECK(feedAll(wire, wireN, &s, &bad) == 1 && !bad); return s; }
/* TaskDiag restarts on every run(), i.e. with a fresh spin-up allowance */
static void diagStart(int n) { gSt.dutyCmd = 50; run(TaskDiag, n); }
static void console(const char *c) { for (; *c; c++) xQueueSend(qConRx, c, 0); run(TaskConsole, 0); run(TaskControl, 1); }

/* ---- N3 divert decision: n evaluations with the same inputs, temperature moves by slope per second ---- */
static th_state_t ths; static th_msg_t tm; static th_in_t ti;
static int evalN(int n, float slope) { for (int i = 1; i <= n; i++) { th_eval(&ths, &ti, &tm); ti.t_case += slope; if (tm.severity == TH_LIMIT) return i; } return 0; }
static void healthyIn(float t) { memset(&ths, 0, sizeof ths); ti = (th_in_t){ .twin_ok = 1, .case_ok = 1, .amb_ok = 1, .n4_ok = 1, .heater = 1, .n4_state = COOL_NORMAL, .t_case = t, .t_amb = 28.0f }; }

static void testHealth(void)
{
    puts("-- divert decision (THERM_HEALTH)");
    healthyIn(34.0f); evalN(60, 0.003f); CHECK(tm.severity == TH_NORMAL && tm.event == 0);
    ti.t_case = 35.0f; ti.want_fan = 1; evalN(2, 0); CHECK(tm.severity == TH_NORMAL);             /* spin-up */
    ti.fan_turning = 1; CHECK(evalN(600, -0.005f) == 0 && tm.severity == TH_NORMAL);               /* normal flight */
    healthyIn(35.0f); ti.want_fan = 1; evalN(4, 0); CHECK(tm.severity == TH_NORMAL);
    evalN(1, 0); CHECK(tm.severity == TH_WARNING && (tm.reason & TH_RSN_COOL_FAIL));
    { int k = evalN(60, 0.002f); CHECK(k == 4 && tm.event == 1 && (tm.flags & TH_FLG_LATCHED)); }   /* 9th evaluation: 8-9 s after the fault */
    ti.want_fan = 0; ti.t_case = 30.0f; evalN(100, 0); CHECK(tm.severity == TH_LIMIT);             /* cooling down alone does not clear */
    th_reset(&ths); for (int i = 0; i < 3; i++) th_eval(&ths, &ti, &tm); CHECK(tm.severity == TH_NORMAL && tm.event == 0);
    healthyIn(36.0f); ti.want_fan = 1; ti.injected = 1; evalN(40, 0.002f); CHECK(tm.severity == TH_LIMIT && (tm.flags & TH_FLG_TEST));
    th_reset(&ths); evalN(1, 0); CHECK(tm.flags & TH_FLG_RESET_PENDING); for (int i = 0; i < 20; i++) th_eval(&ths, &ti, &tm);
    CHECK(tm.severity == TH_LIMIT);                                                                 /* reset refused while broken */
    ti.injected = 0; ti.fan_turning = 1; for (int i = 0; i < 3; i++) th_eval(&ths, &ti, &tm); CHECK(tm.severity == TH_NORMAL);
    ti.fan_turning = 0; evalN(60, 0.002f); CHECK(tm.event == 2);                                    /* new failure, new ID */
    healthyIn(32.3f); ti.want_fan = 1; CHECK(evalN(300, 0) == 9 && !(tm.flags & TH_FLG_TEST));       /* fan dies on the plateau: same 9 s */
    healthyIn(35.0f); ti.want_fan = 1; CHECK(evalN(8, 0) == 0); ti.fan_turning = 1; CHECK(evalN(60, 0) == 0 && tm.severity == TH_NORMAL); /* back in time */
    ti.fan_turning = 0; CHECK(evalN(8, 0) == 0);                                                     /* the count starts again */
    healthyIn(35.0f); ti.want_fan = 1; ti.n4_ok = 0; evalN(30, 0); ti.n4_ok = 1; CHECK(evalN(3, 0) == 0); /* N4 comes back, fan still spinning up */
    for (int hot = 0; hot < 2; hot++) for (int htr = 0; htr < 2; htr++) for (int n4 = 0; n4 < 2; n4++) {  /* button: any temperature, heater, N4 */
        healthyIn(hot ? 35.0f : 25.0f); ti.heater = htr; ti.n4_ok = n4; ti.want_fan = hot; ti.injected = 1;
        CHECK(evalN(60, 0) == 9 && tm.event == 1 && (tm.flags & TH_FLG_TEST) && (tm.reason & (TH_RSN_INJECTED | TH_RSN_COOL_FAIL)) == 0x12); }
    healthyIn(25.0f); ti.injected = 1; evalN(8, 0); CHECK(tm.severity == TH_WARNING); ti.injected = 0; CHECK(evalN(60, 0) == 0 && tm.severity == TH_NORMAL); /* ended by 'c' in time */
    healthyIn(32.3f); ti.want_fan = 1; ti.n4_ok = 0; CHECK(evalN(600, 0) == 0);                      /* N4 silent, fan holds the plateau */
    healthyIn(25.0f); ti.want_fan = 1; CHECK(evalN(300, 0.01f) == 0);                                /* manual fan on a cold motor */
    healthyIn(35.0f); ti.want_fan = 1; ti.n4_ok = 0; CHECK(evalN(300, -0.011f) == 0);               /* N4 silent but fan at 100 %: cools */
    healthyIn(35.0f); ti.want_fan = 1; ti.n4_ok = 0; { int k = evalN(300, 0.002f); CHECK(k == 61 && (tm.reason & TH_RSN_N4_EXPIRED)); }
    healthyIn(30.0f); ti.n4_ok = 0; evalN(30, 0); CHECK(tm.severity == TH_UNKNOWN && !(tm.valid & TH_VAL_N4));
    healthyIn(30.0f); ti.case_ok = 0; evalN(30, 0); CHECK(tm.severity == TH_UNKNOWN && !(tm.valid & TH_VAL_CASE) && tm.case_c100 == 0);
    healthyIn(35.0f); ti.want_fan = 1; ti.heater = 0; CHECK(evalN(300, 0) == 0);                    /* motor off: no divert */
    healthyIn(40.5f); ti.want_fan = 1; ti.fan_turning = 1; CHECK(evalN(60, 0) == 5 && (tm.reason & TH_RSN_TEMP_LIMIT));   /* airflow blocked */

    puts("-- THERM_HEALTH frame");
    { static th_rx_t rx; th_hdr_t h; uint8_t p[TH_PAYLOAD], f[TH_FRAME_MAX];
      th_msg_t m = { .event = 1, .severity = TH_LIMIT, .flags = 3, .n4_state = COOL_FAULT, .reason = 0x12, .valid = 0x0F, .case_c100 = 3562, .amb_c100 = -105 };
      th_pack(p, &m, 0x11223344U, 100); int n = th_frame(f, TH_TYPE_HEALTH, 0x11223344U, 5, 1000, 7, p, TH_PAYLOAD), z = 0, got = 0;
      printf("VECTOR "); for (int i = 0; i < n; i++) { printf("%02X", f[i]); z += !f[i]; } puts("");
      CHECK(n == TH_FRAME_MAX && z == 1 && f[n - 1] == 0);
      uint8_t j[3] = { 0x55, 0x01, 0 }; int e = 0; for (int i = 0; i < 3; i++) e += th_rx_feed(&rx, j[i], &h) < 0; CHECK(e == 1);   /* noise, then resync */
      for (int i = 0; i < n; i++) got += th_rx_feed(&rx, f[i], &h) == 1;
      CHECK(got == 1 && h.type == TH_TYPE_HEALTH && h.seq == 5 && h.len == 21 && !memcmp(h.payload, p, 21));
      f[10] ^= 4; e = 0; for (int i = 0; i < n; i++) e += th_rx_feed(&rx, f[i], &h); CHECK(e == -1);
      for (int i = 0; i < 400; i++) (void)th_rx_feed(&rx, 0x7F, &h);                                   /* endless garbage: no overflow */
      CHECK(th_rx_feed(&rx, 0, &h) == -1); }
}

int main(void)
{
    fan_status_t s; int bad = 0;
    CHECK(fan_proto_crc16((const uint8_t *)"123456789", 9) == 0x29B1);      /* standard check value */
    CHECK(n4_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
    FanApp_Start();
    CHECK(tim1.CCR1 == 1280);                                               /* boot 50 % of 2560 */

    puts("-- N3 request -> N4 PWM");
    request(100, 0, 7); CHECK(gSt.dutyOut == 100 && tim1.CCR1 == 2560 && gSt.lastReqSeq == 7 && timerOn == 1);
    request(0, 0, 8);   CHECK(tim1.CCR1 == 0 && relay == 0);
    request(50, 0, 9);  CHECK(tim1.CCR1 == 1280 && relay == 1);

    puts("-- N4 status -> N3");
    gSt.rpm = 1234; gSt.rpmValid = 1;
    s = status();
    CHECK(s.boot_id == gBootId && s.rpm == 1234 && s.cmd_x100 == 5000 && s.state == COOL_NORMAL && (s.valid & FAN_VAL_RPM));
    CHECK(fan_proto_mode(&s) == 1);
    request(100, 0, 10); gSt.rpm = 1500; s = status(); CHECK(fan_proto_mode(&s) == 2);

    puts("-- bad bytes: noise, corrupted frame, then a good one");
    { uint8_t g[70] = { 0x00, 0xA5, 0xA5 }; memcpy(g + 3, wire, 22); g[3 + 10] ^= 0x10; memcpy(g + 25, wire, 22); memcpy(g + 47, wire, 22);
      int got = feedAll(g, 69, &s, &bad); CHECK(bad >= 1 && got >= 1); }
    { uint8_t f[10]; fan_proto_build_req(f, 0, 0, 1, 0); f[4] = 77; uint32_t e = gSt.linkCrcErr; toN4(f, 10); CHECK(gSt.linkCrcErr == e + 1 && gSt.dutyOut == 100); }

    puts("-- fan stopped: fault, twin sees no cooling, clear from N3");
    gSt.rpm = 0; run(TaskDiag, 45); s = status();
    CHECK(s.state == COOL_FAULT && (s.flags & FAN_FLG_LATCHED) && fan_proto_mode(&s) == 0);
    gSt.rpm = 1500; request(100, FAN_REQ_CLEAR, 11); s = status(); CHECK(s.state == COOL_NORMAL && s.reason == 0);

    puts("-- start from 0 %: 2 s without pulses is spin-up, 5 s is a fault");
    request(0, 0, 20); run(TaskDiag, 2); gSt.rpm = 0;
    diagStart(20); CHECK(gSt.state == COOL_NORMAL);
    diagStart(50); CHECK(gSt.state == COOL_FAULT);
    gSt.rpm = 1500; request(100, FAN_REQ_CLEAR, 21); s = status(); CHECK(s.state == COOL_NORMAL);

    puts("-- N3 silent 1 s: 100 %, back to N3 value on the next request");
    request(0, 0, 12); linkTimeoutCb(NULL); run(TaskControl, 1); s = status();
    CHECK(relay == 1 && tim1.CCR1 == 2560 && s.cmd_x100 == 10000 && (s.flags & FAN_FLG_LINKLOST) && (s.reason & RSN_LINK_LOST));
    request(0, 0, 13); s = status(); CHECK(tim1.CCR1 == 0 && !(s.flags & FAN_FLG_LINKLOST) && !(s.reason & RSN_LINK_LOST));

    puts("-- console manual mode");
    console("d30\r"); request(100, 0, 14); s = status(); CHECK(gSt.dutyOut == 30 && (s.flags & FAN_FLG_MANUAL));
    console("a\r");   request(100, 0, 15); s = status(); CHECK(gSt.dutyOut == 100 && !(s.flags & FAN_FLG_MANUAL));

    puts("-- task stall: safety gives a real 100 %");
    request(0, 0, 16); CHECK(relay == 0); run(TaskSafety, 1); CHECK(tim1.CCR1 == 2560 && relay == 1);
    CHECK(held == 0);                                                       /* every mutex released */

    puts("-- fan LED: colour = state, WS2812 bits");
    { uint8_t b[LED_BUF_LEN]; ledEncode(b, 0x21, 0x02, 0x01);               /* G, R, B, MSB first */
      uint32_t v = 0; for (int i = 0; i < 24; i++) v = (v << 1) | (b[i] == LED_T1);
      CHECK(v == 0x022101 && b[24 * 29 + 6] == LED_T1 && b[LED_BUF_LEN - 1] == 0 && b[LED_BUF_LEN - 4] == 0);
      ledEncode(b, 255, 255, 255); v = 0; for (int i = 0; i < 24; i++) v = (v << 1) | (b[i] == LED_T1);
      CHECK(v == 0x151515); }                                               /* limited: 21 + 21 + 21 <= 64 */
    run(TaskDiag, 1); run(TaskLed, 4); CHECK(led[0] == 60 && !led[1] && !led[2]);              /* safety mode is still on: red */
    gSt.rpm = 1500; tCase = 20.0f; request(0, FAN_REQ_CLEAR, 30); status(); run(TaskLed, 1);
    CHECK(!led[0] && !led[1] && led[2] == 48);                               /* 20 C blue */
    tCase = 30.0f; request(0, 0, 31);  run(TaskLed, 1); CHECK(!led[0] && led[1] == 48 && !led[2]);   /* middle green */
    tCase = 35.0f; request(50, 0, 32); run(TaskLed, 1); CHECK(led[0] > led[1] && led[1] > 10 && !led[2]);   /* yellow */
    tCase = 45.0f; request(50, 0, 33); run(TaskLed, 1); CHECK(led[0] == 48 && !led[1] && !led[2]);   /* red */
    tCase = 90.0f; request(50, 0, 34); run(TaskLed, 1); CHECK(led[0] == 48 && !led[1] && !led[2]);
    { int ok = 1, pr = -1; for (int t = 40; t <= 90; t++) { uint8_t c[3]; ledTempColor((uint8_t)t, c); int h = c[0] - c[2];
        ok &= (h >= pr || t == 40) && c[0] + c[1] + c[2] >= 46 && c[0] + c[1] + c[2] <= 48; pr = h; } CHECK(ok); }   /* smooth, even brightness */
    CHECK(fan_proto_temp(0.0f / 0.0f * 1.0f) == 0 && fan_proto_temp(-5.0f) == 0 && fan_proto_temp(500.0f) == 254 && fan_proto_temp(31.3f) == 63);
    tCase = 0; request(50, 0, 35); run(TaskLed, 1); CHECK(led[0] == 4 && led[1] == 4 && led[2] == 4);   /* unknown / old N3: white */
    linkTimeoutCb(NULL); run(TaskLed, 4); CHECK(led[0] == 30 && led[2] == 30); request(50, 0, 36);
    console("l0\r"); run(TaskLed, 1); CHECK(!led[0] && !led[1] && !led[2]); console("l1\r"); CHECK(gLedOn && held == 0);

    puts("-- demo fault from N3: fan really stopped, recovers with clear");
    gSt.rpm = 1500; request(50, FAN_REQ_CLEAR, 40); status(); CHECK(relay == 1 && gSt.state == COOL_NORMAL);
    request(50, FAN_REQ_CUT, 41); CHECK(relay == 0 && tim1.CCR1 == 0);
    gSt.rpm = 0; run(TaskDiag, 45); s = status(); CHECK(s.state == COOL_FAULT && (s.flags & FAN_FLG_INJECTED) && s.cmd_x100 == 5000 && fan_proto_mode(&s) == 0);
    request(50, FAN_REQ_CLEAR, 42); CHECK(relay == 1 && tim1.CCR1 == 1280);
    run(TaskDiag, 20); CHECK(gSt.state == COOL_NORMAL);                       /* 2 s spin-up without pulses is not a new fault */
    gSt.rpm = 900; run(TaskDiag, 30); s = status(); CHECK(s.state == COOL_NORMAL && !(s.flags & FAN_FLG_INJECTED));
    request(50, FAN_REQ_CUT, 43); CHECK(relay == 0); linkTimeoutCb(NULL); run(TaskControl, 1); CHECK(relay == 1 && tim1.CCR1 == 2560);   /* N3 lost beats the demo */
    request(50, FAN_REQ_CUT, 44); run(TaskSafety, 1); run(TaskControl, 1); CHECK(relay == 1 && tim1.CCR1 == 2560);                         /* safety mode too */
    request(50, FAN_REQ_CLEAR, 45); console("f3\r"); CHECK(relay == 0); console("f0\r"); CHECK(relay == 1 && held == 0);
    testHealth();

    puts("-- automatic fan: temperature threshold");
    CHECK(fan_demand(34.9f, 2, 0) == 0 && fan_demand(35.0f, 0, 0) == 1 && fan_demand(35.0f, 2, 0) == 2);
    CHECK(fan_demand(32.5f, 0, 1) == 1 && fan_demand(31.9f, 2, 2) == 0);
    printf("%s\n", fails ? "TEST FAILED" : "ALL PASSED");
    return fails != 0;
}
