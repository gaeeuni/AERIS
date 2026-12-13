/*
 * gw_link.c - see gw_link.h
 *   TwinTask --gw_link_publish (gwMutex)--> GwTask (prio 2) --USART3--> N1
 *   USART3 RX ISR --xStreamBufferSendFromISR--> GwTask: ACK / HELLO
 */
#include "gw_link.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "stream_buffer.h"

#include <stdio.h>
#include <string.h>

#define GW_PERIOD_MS   100U
#define GW_RETRY_MS    50U
#define GW_POLL_MS     10U
#define GW_HELLO_MS    2000U     /* until N1 answers anything */
#define EVAL_MAX_MS    3000U     /* evaluation older than this: the twin hangs -> UNKNOWN (a latched event stays) */

static UART_HandleTypeDef   uart3;
static StreamBufferHandle_t rxStream;
static SemaphoreHandle_t    gwMutex;           /* guards msg, msgTick, everMsg */
static th_msg_t             msg;
static TickType_t           msgTick;
static bool                 everMsg;
static uint32_t             boot;
static uint32_t             ackedEvent;        /* GwTask only */
static volatile uint32_t    txCount, txFail, rxOk, rxBad, ackCount;
static uint8_t              lastFrame[TH_FRAME_MAX];
static volatile uint8_t     lastLen;

void USART3_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    uint32_t sr = USART3->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        uint8_t b = (uint8_t)USART3->DR;                    /* SR then DR read clears the error flags */
        if ((sr & USART_SR_RXNE) && !(sr & (USART_SR_FE | USART_SR_NE)))
            xStreamBufferSendFromISR(rxStream, &b, 1, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

/* A leading 00 lets N1 drop a broken rest before this frame. The timeout covers SensorTask (10 ms busy) preempting us */
static void send(uint8_t *f, uint8_t n)
{
    uint8_t z = 0U;
    if (HAL_UART_Transmit(&uart3, &z, 1, 50) != HAL_OK || HAL_UART_Transmit(&uart3, f, n, 50) != HAL_OK) txFail++;
}

static void send_hello(uint16_t seq, bool want_ack)
{
    /* proposed payload: node u8, schema u8, boot u32, capabilities u16 */
    uint8_t f[TH_FRAME_MAX], p[8] = { TH_NODE_N3, TH_VERSION, (uint8_t)boot, (uint8_t)(boot >> 8),
                                      (uint8_t)(boot >> 16), (uint8_t)(boot >> 24), 0U, 0U };
    uint8_t n = th_frame(f, TH_TYPE_HELLO, boot, seq, HAL_GetTick(),
                         (uint16_t)(TH_HFLG_VALID | (want_ack ? TH_HFLG_ACK_REQ : 0U)), p, sizeof p);
    send(f, n);
}

static void send_health(const th_msg_t *m, uint16_t seq, uint32_t age, bool want_ack)
{
    uint8_t f[TH_FRAME_MAX], p[TH_PAYLOAD];
    uint16_t fl = TH_HFLG_VALID;
    if (m->flags & TH_FLG_TEST) fl |= TH_HFLG_TEST;
    if (want_ack)               fl |= TH_HFLG_ACK_REQ;
    th_pack(p, m, boot, (uint16_t)(age > 0xFFFFU ? 0xFFFFU : age));
    uint8_t n = th_frame(f, TH_TYPE_HEALTH, boot, seq, HAL_GetTick(), fl, p, sizeof p);
    send(f, n);                                             /* 3.8 ms */
    taskENTER_CRITICAL();
    memcpy(lastFrame, f, n);
    lastLen = n;
    taskEXIT_CRITICAL();
    txCount++;
}

static void GwTask(void *arg)
{
    (void)arg;
    static th_rx_t rx;
    uint16_t seqHealth = 0, seqHello = 0;
    uint32_t seenEvent = 0;
    uint8_t  seenSev = 0xFFU, tries = 0;
    bool     peer = false;
    uint32_t peerSession = 0;
    TickType_t now = xTaskGetTickCount(), lastTx = now, lastHello = now - pdMS_TO_TICKS(GW_HELLO_MS);

    for (;;) {
        uint8_t b[16];
        size_t n = xStreamBufferReceive(rxStream, b, sizeof b, pdMS_TO_TICKS(GW_POLL_MS));
        for (size_t i = 0; i < n; i++) {
            th_hdr_t h;
            int r = th_rx_feed(&rx, b[i], &h);
            if (r < 0) rxBad++;
            if (r <= 0 || h.src != TH_NODE_N1 || h.dst != TH_NODE_N3) continue;
            rxOk++;
            if (h.type == TH_TYPE_HELLO) {
                if (!peer || h.session != peerSession) {    /* N1 (re)started: it does not know the event yet */
                    ackedEvent = 0;
                    tries = 0;
                }
                /* answer without ACK_REQ and at most once per second, so two boards never answer each other for ever */
                if ((h.flags & TH_HFLG_ACK_REQ) && xTaskGetTickCount() - lastHello >= pdMS_TO_TICKS(1000)) {
                    lastHello = xTaskGetTickCount();
                    send_hello(seqHello++, false);
                }
                peerSession = h.session;
            }
            peer = true;
            if (h.type == TH_TYPE_ACK && h.len >= TH_ACK_PAYLOAD) {
                const uint8_t *q = h.payload;
                uint32_t bt = (uint32_t)q[1] | ((uint32_t)q[2] << 8) | ((uint32_t)q[3] << 16) | ((uint32_t)q[4] << 24);
                uint32_t ev = (uint32_t)q[6] | ((uint32_t)q[7] << 8) | ((uint32_t)q[8] << 16) | ((uint32_t)q[9] << 24);
                if (q[0] == TH_NODE_N3 && bt == boot && q[5] == TH_TYPE_HEALTH && q[10] <= 1U && ev != 0U) {
                    ackedEvent = ev;
                    ackCount++;
                }
            }
        }

        th_msg_t m;
        TickType_t tick;
        bool ever;
        xSemaphoreTake(gwMutex, portMAX_DELAY);
        m = msg; tick = msgTick; ever = everMsg;
        xSemaphoreGive(gwMutex);
        now = xTaskGetTickCount();
        uint32_t age = ever ? (uint32_t)(now - tick) : 0xFFFFU;
        if (age > EVAL_MAX_MS) {
            m.valid = 0;
            if (m.severity != TH_LIMIT) m.severity = ever ? TH_UNKNOWN : TH_INIT;
        }

        if (m.event != seenEvent) { seenEvent = m.event; tries = 0; }
        bool unacked = m.event != 0U && m.event != ackedEvent;
        bool urgent  = m.severity != seenSev ||
                       (unacked && tries < 3U && (tries == 0U || now - lastTx >= pdMS_TO_TICKS(GW_RETRY_MS)));
        if (urgent || now - lastTx >= pdMS_TO_TICKS(GW_PERIOD_MS)) {
            lastTx  = now;
            seenSev = m.severity;
            if (unacked && tries < 3U) tries++;
            send_health(&m, seqHealth++, age, unacked);
        } else if (!peer && now - lastHello >= pdMS_TO_TICKS(GW_HELLO_MS)) {
            lastHello = now;
            send_hello(seqHello++, true);
        }
    }
}

void gw_link_publish(const th_msg_t *m)
{
    xSemaphoreTake(gwMutex, portMAX_DELAY);
    msg = *m;
    msgTick = xTaskGetTickCount();
    everMsg = true;
    xSemaphoreGive(gwMutex);
}

void gw_link_info(char *line, unsigned n)
{
    uint8_t f[TH_FRAME_MAX], len;
    taskENTER_CRITICAL();
    len = lastLen;
    memcpy(f, lastFrame, len);
    taskEXIT_CRITICAL();
    int o = snprintf(line, n, "# N1: tx %lu fail %lu rx %lu bad %lu ack %lu | ", (unsigned long)txCount, (unsigned long)txFail, (unsigned long)rxOk,
                     (unsigned long)rxBad, (unsigned long)ackCount);
    for (uint8_t i = 0; i < len && o > 0 && (unsigned)o + 5U < n; i++) o += snprintf(line + o, n - (unsigned)o, "%02X", f[i]);
    snprintf(line + o, n - (unsigned)o, "\r\n");
}

void gw_link_init(uint32_t entropy)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = GPIO_PIN_10; g.Mode = GPIO_MODE_AF_PP; g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_11; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP;   /* open line stays idle */
    HAL_GPIO_Init(GPIOB, &g);

    uart3.Instance          = USART3;
    uart3.Init.BaudRate     = 115200;
    uart3.Init.WordLength   = UART_WORDLENGTH_8B;
    uart3.Init.StopBits     = UART_STOPBITS_1;
    uart3.Init.Parity       = UART_PARITY_NONE;
    uart3.Init.Mode         = UART_MODE_TX_RX;
    uart3.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    uart3.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&uart3) != HAL_OK) Error_Handler();

    boot = entropy ? entropy : 1U;
    rxStream = xStreamBufferCreate(64, 1);
    gwMutex  = xSemaphoreCreateMutex();
    configASSERT(rxStream && gwMutex);
    BaseType_t ok = xTaskCreate(GwTask, "gw", 256, NULL, 2, NULL);
    configASSERT(ok == pdPASS);
    (void)ok;

    __HAL_UART_ENABLE_IT(&uart3, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART3_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
}
