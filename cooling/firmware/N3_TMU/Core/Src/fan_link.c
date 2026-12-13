/*
 * fan_link.c - N3 <-> N4 fan link (frames in fan_proto.h).
 *   USART1 RX ISR --xStreamBufferSendFromISR--> rxStream --> FanLinkTask (prio 2): parser -> shared status (linkMutex)
 *   FanLinkTask also sends the request frame every 100 ms, so one task owns both directions.
 */
#include "fan_link.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "stream_buffer.h"

#include <string.h>

static UART_HandleTypeDef   uart1;
static StreamBufferHandle_t rxStream;
static SemaphoreHandle_t    linkMutex;      /* guards shared, sharedTick, everRx */
static fan_status_t         shared;
static TickType_t           sharedTick;
static uint8_t              everRx;
static volatile uint32_t    rxOk, rxBad;
static volatile uint8_t     reqDuty = 100U; /* until the twin decides: full cooling */
static volatile uint8_t     reqTemp;        /* case temperature x 2, 0 = unknown */
static volatile uint8_t     injectMode;     /* FAN_INJ_* */
static volatile uint8_t     clearLeft;      /* frames that still carry the clear flag */

void USART1_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        uint8_t b = (uint8_t)USART1->DR;                    /* SR then DR read clears the error flags */
        if ((sr & USART_SR_RXNE) && !(sr & (USART_SR_FE | USART_SR_NE)))
            xStreamBufferSendFromISR(rxStream, &b, 1, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

static void FanLinkTask(void *arg)
{
    (void)arg;
    fan_parser_t p;
    uint8_t rx[16], f[FAN_REQ_FRAME], seq = 0;
    memset(&p, 0, sizeof p);
    TickType_t lastTx = xTaskGetTickCount(), lastRx = lastTx;

    for (;;) {
        TickType_t gone = xTaskGetTickCount() - lastTx;
        TickType_t wait = (gone >= pdMS_TO_TICKS(FAN_LINK_TX_MS)) ? 0 : pdMS_TO_TICKS(FAN_LINK_TX_MS) - gone;
        size_t n = xStreamBufferReceive(rxStream, rx, sizeof rx, wait);
        if (n > 0) {
            if (xTaskGetTickCount() - lastRx > pdMS_TO_TICKS(10)) p.st = 0;   /* a gap ends a broken frame */
            lastRx = xTaskGetTickCount();
        }
        for (size_t i = 0; i < n; i++) {
            fan_status_t s;
            int r = fan_proto_feed(&p, rx[i], &s);
            if (r < 0) rxBad++;
            if (r <= 0) continue;
            rxOk++;
            xSemaphoreTake(linkMutex, portMAX_DELAY);
            shared = s;
            sharedTick = xTaskGetTickCount();
            everRx = 1;
            xSemaphoreGive(linkMutex);
        }
        if (xTaskGetTickCount() - lastTx >= pdMS_TO_TICKS(FAN_LINK_TX_MS)) {
            lastTx = xTaskGetTickCount();
            uint8_t fl = 0;
            taskENTER_CRITICAL();
            if (clearLeft) { clearLeft--; fl = FAN_REQ_CLEAR; }
            taskEXIT_CRITICAL();
            if (injectMode != FAN_INJ_NONE) fl |= FAN_REQ_CUT;
            fan_proto_build_req(f, reqDuty, fl, seq++, reqTemp);
            HAL_UART_Transmit(&uart1, f, sizeof f, 50);     /* 0.9 ms; SensorTask may preempt it for 10 ms */
        }
    }
}

void fan_link_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin = GPIO_PIN_9;  g.Mode = GPIO_MODE_AF_PP; g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_10; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP;   /* open line stays idle */
    HAL_GPIO_Init(GPIOA, &g);

    uart1.Instance          = USART1;
    uart1.Init.BaudRate     = 115200;
    uart1.Init.WordLength   = UART_WORDLENGTH_8B;
    uart1.Init.StopBits     = UART_STOPBITS_1;
    uart1.Init.Parity       = UART_PARITY_NONE;
    uart1.Init.Mode         = UART_MODE_TX_RX;
    uart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    uart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&uart1) != HAL_OK) Error_Handler();

    rxStream  = xStreamBufferCreate(64, 1);
    linkMutex = xSemaphoreCreateMutex();
    configASSERT(rxStream && linkMutex);
    BaseType_t ok = xTaskCreate(FanLinkTask, "fanlink", 192, NULL, 2, NULL);
    configASSERT(ok == pdPASS);
    (void)ok;

    __HAL_UART_ENABLE_IT(&uart1, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);    /* >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY */
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void fan_link_request(uint8_t duty_pct, float t_case)
{
    reqDuty = (duty_pct > 100U) ? 100U : duty_pct;
    reqTemp = fan_proto_temp(t_case);
}

void fan_link_clear_fault(void)
{
    taskENTER_CRITICAL();
    clearLeft = 3U;
    taskEXIT_CRITICAL();
}

void fan_link_inject(uint8_t mode) { injectMode = mode; }
uint8_t fan_link_injected(void) { return injectMode; }

int fan_link_get(fan_status_t *out)
{
    xSemaphoreTake(linkMutex, portMAX_DELAY);
    *out = shared;
    int fresh = everRx && injectMode != FAN_INJ_SILENT && (xTaskGetTickCount() - sharedTick) <= pdMS_TO_TICKS(FAN_LINK_FRESH_MS);
    xSemaphoreGive(linkMutex);
    return fresh;
}

int fan_link_mode(void)
{
    fan_status_t s;
    return fan_link_get(&s) ? (int)fan_proto_mode(&s) : -1;
}

void fan_link_counters(uint32_t *ok, uint32_t *bad) { *ok = rxOk; *bad = rxBad; }
