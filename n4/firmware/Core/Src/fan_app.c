/*
 * ============================================================================
 *  AERIS  N4 (CMU, 냉각계통 감시 장치)  -  4핀 PWM 팬 제어 + 회전수 감시
 *  보드: NUCLEO-F103RB, FreeRTOS (CubeMX CMSIS_V2, 네이티브 API 사용)
 * ----------------------------------------------------------------------------
 *  배선
 *    팬 ③-1 GND   -> 서플라이 CH2(-)  + Nucleo GND   (공통 접지)
 *    팬 ③-2 +12V  -> 서플라이 CH2(+)
 *    팬 ③-3 회전수 -> D10 (PB6, TIM4_CH1 입력캡처, 내부 풀업) + 10kΩ 로 3V3 풀업 권장
 *    팬 ③-4 PWM   -> D7  (PA8, TIM1_CH1, 25 kHz, 오픈드레인: High는 팬 내부 풀업이 만듦)
 *    릴레이 S     -> D4  (PB5, High = 팬 12 V 연결). 이 팬은 0 %에서도 563 RPM으로 돌아서 전원을 끊어야 멈춤
 *    팬 LED DATA  -> D12 (PA6, TIM3_CH1) + 330 옴, LED 전원 5 V는 N3 보드에서 (fan_led.h)
 *    N3 링크       -> D8 (PA9, USART1 TX) / D2 (PA10, USART1 RX), 115200
 *    PC 콘솔       -> ST-LINK USB 가상 COM (USART2), 115200
 *
 *  하는 일
 *    - 팬 속도 명령(PWM 듀티)을 내고, 회전수 펄스로 실제 RPM을 잰다.
 *    - 명령과 실제를 비교해 정상 / 성능저하 / 정지(고장)를 판정한다.
 *    - 10 Hz로 COOL_STATUS(노션 ICD 16바이트)를 N3에 보낸다.
 *    - N3 없이도 PC 콘솔 명령으로 수동 시험할 수 있다.
 *    - N3와 통신이 시작된 뒤 1초 동안 요청이 끊기면 팬 100 % (N3가 돌아오면 자동 복귀).
 *    - 콘솔 d 명령은 수동 모드로 바꿈(N3 듀티 무시). a 명령으로 N3 자동 모드 복귀.
 *
 *  FreeRTOS 사용 요소 (보고서용)
 *    Task 8개        : Safety(6) Feedback(5) Control(4) Link(3) Diag(2) Status(2) Console(1) Led(1)
 *    Queue + FromISR : 회전수 캡처 ISR -> Feedback, UART RX ISR -> Link/Console
 *    Queue           : Link/Console -> Control 명령 전달 (Control만 PWM을 바꿈)
 *    Binary semaphore: LED DMA 전송 완료 ISR -> Led 태스크 (fan_led.c)
 *    Mutex           : 공유 상태(gSt) 보호, 콘솔 UART 출력 보호
 *    Event group     : 태스크 생존 신호(heartbeat) -> Safety 태스크가 감시
 *    vTaskDelayUntil : Diag/Status 100 ms 고정 주기
 *    Software timer   : N3 요청 워치독 (1초 단발, 정상 요청마다 리셋) -> 끊기면 팬 100 %
 *    Queue 타임아웃   : 500 ms 동안 펄스 없음 = 팬 정지 판정
 *    (선택) IWDG      : 모든 태스크가 살아 있을 때만 하드웨어 워치독 갱신
 * ============================================================================
 */
#include "fan_app.h"
#include "fan_led.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "timers.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ---------------- CubeMX가 main.c에 만든 핸들 ---------------- */
extern TIM_HandleTypeDef  htim1;    /* PWM  : PA8  TIM1_CH1                   */
extern TIM_HandleTypeDef  htim4;    /* Tach : PB6  TIM4_CH1 (100 kHz 카운트)   */
extern UART_HandleTypeDef huart1;   /* N3 링크                               */
extern UART_HandleTypeDef huart2;   /* ST-LINK 가상 COM 콘솔                   */
#ifdef HAL_IWDG_MODULE_ENABLED
extern IWDG_HandleTypeDef hiwdg;
#endif

/* ============================ 1. 설정값 ============================ */
#define TACH_TICK_HZ         100000UL  /* TIM4 카운트 주파수 (PSC로 맞춤)          */
#define PULSES_PER_REV       2U        /* PC 팬: 한 바퀴에 펄스 2개                 */
#define STALL_TIMEOUT_MS     500U      /* 이 시간 동안 펄스 없으면 RPM = 0           */
#define MIN_PERIOD_TICKS     200U      /* 2 ms 보다 짧은 간격은 잡음으로 버림         */
#define AVG_N                4U        /* 펄스 간격 이동평균 개수                    */

#define BOOT_DUTY            50U       /* 부팅 직후 듀티(%)                         */
#define DUTY_MIN_RUN         20U       /* 이 듀티일 때 기대 RPM = RPM_AT_MIN         */
#define RPM_AT_MIN           565U      /* 20 % 일 때 RPM (2026-12-12 실측. 0 %에서도 약 563 RPM) */
#define RPM_AT_MAX           1490U      /* 100 % 일 때 RPM (2026-12-12 실측. 0 %에서도 약 563 RPM) */
#define DEGRADED_RATIO_PCT   60U       /* 기대치의 60 % 미만이면 성능저하             */
#define FAULT_CONFIRM_MS     1000U     /* 정지가 이 시간 계속되면 고장 확정(래치)      */
#define SPINUP_MS            3000U     /* 0 %에서 출발할 때 정지/저하 판정을 미루는 시간  */
#define DEGRADED_CONFIRM_MS  2000U     /* 저하가 이 시간 계속되면 성능저하            */
#define ALIVE_TIMEOUT_MS     500U      /* 태스크 생존 신호 감시 시간                  */
#define LINK_TIMEOUT_MS      1000U     /* N3 요청(10 Hz)이 이 시간 끊기면 팬 100 %    */

/* ============================ 2. 상태/사유 코드 (N3와 공유) ============================ */
enum { COOL_INIT = 0, COOL_NORMAL = 1, COOL_DEGRADED = 2, COOL_FAULT = 3, COOL_UNKNOWN = 4 };

#define RSN_STALL        0x0001U  /* 명령은 있는데 회전수 펄스 없음 (팬 정지)   */
#define RSN_RPM_LOW      0x0002U  /* 기대 RPM보다 많이 낮음 (성능저하)          */
#define RSN_INJECTED     0x0004U  /* 시험용 고장 주입 중                       */
#define RSN_TACH_NOISE   0x0008U  /* 잡음 펄스 많음                            */
#define RSN_WATCHDOG     0x0010U  /* 태스크 멈춤 감지 -> 팬 100 % 안전 모드      */
#define RSN_LINK_CRC     0x0020U  /* N3 링크 CRC 오류 발생                      */
#define RSN_LINK_LOST    0x0040U  /* N3 요청 끊김 (통신이 한 번 된 뒤)           */

#define VAL_RPM          0x0001U  /* 유효성 비트 */
#define VAL_DUCT         0x0002U  /* 덕트 위치 측정 없음 -> 항상 0 */
#define VAL_CMD          0x0004U

#define FLG_LATCHED      0x01U
#define FLG_INJECTED     0x02U
#define FLG_WD_FALLBACK  0x04U
#define FLG_LINK_LOST    0x08U
#define FLG_MANUAL       0x10U    /* 콘솔 수동 모드: N3 듀티 요청 무시 중 */

enum { INJ_NONE = 0, INJ_TACH_LOSS = 1, INJ_PWM_OFF = 2, INJ_FAN_CUT = 3 };   /* 3: 릴레이를 꺼서 팬을 실제로 멈춤 */

/* ============================ 3. 공유 상태 ============================ */
typedef struct {
  uint8_t  dutyCmd;      /* 요청된 듀티 (%)                     */
  uint8_t  dutyOut;      /* 실제로 낸 듀티 (%)                   */
  uint16_t rpm;          /* 측정 RPM                           */
  uint16_t rpmExp;       /* 기대 RPM                           */
  uint8_t  rpmValid;
  uint8_t  state;
  uint16_t reason;
  uint8_t  latched;      /* 고장 래치 (명시적 해제 전까지 유지)     */
  uint8_t  inject;       /* INJ_*  (콘솔)                       */
  uint8_t  linkCut;      /* N3 요청 플래그 bit1: 시연용 팬 정지      */
  uint8_t  spinReq;      /* 래치 해제 뒤 회전이 올라올 시간을 다시 줌  */
  uint32_t pulses;       /* 누적 유효 펄스                       */
  uint32_t glitches;     /* 버린 잡음 펄스                       */
  uint32_t tachDrops;    /* 큐가 가득 차 버린 캡처               */
  uint32_t linkOk, linkCrcErr;
  uint8_t  lastReqSeq;
  uint8_t  caseTempX2;   /* N3가 보낸 케이스 온도 (0.5 °C 단위, 0 = 모름). LED 색에만 씀 */
} FanState;

static FanState            gSt;
static SemaphoreHandle_t   mtxState;
static SemaphoreHandle_t   mtxConsole;
static QueueHandle_t       qTach;      /* uint16_t 캡처값          */
static QueueHandle_t       qCmd;       /* CmdMsg                 */
static QueueHandle_t       qLinkRx;    /* uint8_t N3 수신 바이트   */
static QueueHandle_t       qConRx;     /* uint8_t 콘솔 수신 바이트 */
static EventGroupHandle_t  egAlive;
static volatile uint8_t    gWdFallback = 0;
static volatile uint8_t    gStream = 1;  /* 콘솔 주기 출력 on/off */
static volatile uint8_t    gLinkLost = 0;  /* N3 요청 끊김 (타이머 콜백이 1, TaskLink가 0) */
static volatile uint8_t    gManual = 0;    /* 콘솔 수동 모드 (TaskControl만 바꿈) */
static volatile uint8_t    gLedOn = 1;     /* 콘솔 l0 / l1 */
static TimerHandle_t       tmLink;         /* N3 요청 워치독 (one-shot) */
static uint32_t            gBootId;
static uint8_t             rxByte1, rxByte2;
static TaskHandle_t        hTask[8];
static const char * const  kTaskName[8] = { "safety", "feedback", "control", "link", "diag", "status", "console", "led" };

#define ALIVE_FEEDBACK  (1U << 0)
#define ALIVE_CONTROL   (1U << 1)
#define ALIVE_DIAG      (1U << 2)
#define ALIVE_STATUS    (1U << 3)
#define ALIVE_ALL       (ALIVE_FEEDBACK | ALIVE_CONTROL | ALIVE_DIAG | ALIVE_STATUS)

typedef enum { CMD_DUTY = 1, CMD_INJECT, CMD_CLEAR, CMD_LINK_DUTY, CMD_AUTO } CmdType;
typedef struct { uint8_t type; uint8_t value; } CmdMsg;

/* ============================ 4. 공용 도구 ============================ */
static uint16_t crc16(const uint8_t *d, uint16_t n)          /* CRC-16/CCITT-FALSE */
{
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (uint8_t i = 0; i < 8; i++) c = (c & 0x8000U) ? (uint16_t)((c << 1) ^ 0x1021U) : (uint16_t)(c << 1);
  }
  return c;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }

static void pwmSet(uint8_t pct)
{
  if (pct > 100U) pct = 100U;
  uint32_t top = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (top * pct) / 100U);
}

/* 실제로 요구되는 듀티: 안전 모드와 링크 끊김은 100 %. mtxState를 잡은 상태에서 호출 */
static uint8_t effectiveDuty(void);

/* 팬 12 V 릴레이 (KY-019, High = 켜짐) */
static void relaySet(uint8_t on)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint8_t effectiveDuty(void)
{
  if (gWdFallback || (gLinkLost && !gManual)) return 100U;
  return gSt.dutyCmd;
}

/* 시연용 팬 정지. 진짜 안전 동작(안전 모드, N3 끊김)이 항상 우선. mtxState를 잡은 상태에서 호출 */
static uint8_t fanCut(void)
{
  if (gWdFallback) return 0U;
  return gSt.inject == INJ_FAN_CUT || (gSt.linkCut && !gLinkLost);
}

static uint16_t expectedRpm(uint8_t duty)
{
  if (duty == 0U) return 0U;                       /* 0 % 명령이면 기대값 없음 */
  if (duty <= DUTY_MIN_RUN) return RPM_AT_MIN;
  return (uint16_t)(RPM_AT_MIN + ((uint32_t)(RPM_AT_MAX - RPM_AT_MIN) * (duty - DUTY_MIN_RUN)) / (100U - DUTY_MIN_RUN));
}

static void conWrite(const char *s)
{
  if (xSemaphoreTake(mtxConsole, pdMS_TO_TICKS(50)) == pdTRUE) {
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 50);
    xSemaphoreGive(mtxConsole);
  }
}

static const char *stateName(uint8_t s)
{
  switch (s) {
    case COOL_INIT:     return "INIT";
    case COOL_NORMAL:   return "NORMAL";
    case COOL_DEGRADED: return "DEGRADED";
    case COOL_FAULT:    return "FAULT";
    default:            return "UNKNOWN";
  }
}

static void sendCmd(uint8_t type, uint8_t value)
{
  CmdMsg m = { type, value };
  xQueueSend(qCmd, &m, pdMS_TO_TICKS(20));
}

/* ============================ 5. 인터럽트 콜백 ============================ */
/* 회전수 펄스 하강 에지마다: 캡처값만 큐에 넣고 끝 (계산은 태스크에서) */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
    uint16_t cap = (uint16_t)HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    BaseType_t woken = pdFALSE;
    if (xQueueSendFromISR(qTach, &cap, &woken) != pdPASS) gSt.tachDrops++;
    portYIELD_FROM_ISR(woken);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  BaseType_t woken = pdFALSE;
  if (huart->Instance == USART1) {
    xQueueSendFromISR(qLinkRx, &rxByte1, &woken);
    HAL_UART_Receive_IT(&huart1, &rxByte1, 1);
  } else if (huart->Instance == USART2) {
    xQueueSendFromISR(qConRx, &rxByte2, &woken);
    HAL_UART_Receive_IT(&huart2, &rxByte2, 1);
  }
  portYIELD_FROM_ISR(woken);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)   /* 오버런 등 -> 수신 재시작 */
{
  __HAL_UART_CLEAR_OREFLAG(huart);   /* HAL이 ORE를 안 지워서 인터럽트가 무한 반복될 수 있음 */
  if (huart->Instance == USART1)      HAL_UART_Receive_IT(&huart1, &rxByte1, 1);
  else if (huart->Instance == USART2) HAL_UART_Receive_IT(&huart2, &rxByte2, 1);
}

/* N3 요청 워치독: 마지막 정상 요청 뒤 LINK_TIMEOUT_MS가 지나면 호출 (타이머 태스크) */
static void linkTimeoutCb(TimerHandle_t t)
{
  (void)t;
  gLinkLost = 1;
}

/* ============================ 6. 태스크 ============================ */

/* (1) Feedback: 펄스 간격 -> RPM.  100 ms 안에 펄스가 안 와도 깨어나서 정지를 판정 */
static void TaskFeedback(void *arg)
{
  (void)arg;
  uint16_t last = 0, ring[AVG_N] = {0};
  uint8_t  haveLast = 0, n = 0, idx = 0;
  uint16_t rpm = 0;
  TickType_t lastPulse = xTaskGetTickCount();

  for (;;) {
    uint16_t cap;
    uint8_t inj;
    xSemaphoreTake(mtxState, portMAX_DELAY); inj = gSt.inject; xSemaphoreGive(mtxState);

    if (xQueueReceive(qTach, &cap, pdMS_TO_TICKS(100)) == pdPASS && inj != INJ_TACH_LOSS) {
      if (!haveLast) {
        last = cap; haveLast = 1; lastPulse = xTaskGetTickCount();
      } else {
        uint16_t d = (uint16_t)(cap - last);          /* 16비트 랩어라운드 자동 처리 */
        if (d < MIN_PERIOD_TICKS) {
          xSemaphoreTake(mtxState, portMAX_DELAY); gSt.glitches++; xSemaphoreGive(mtxState);
        } else {
          last = cap;
          lastPulse = xTaskGetTickCount();
          ring[idx] = d; idx = (uint8_t)((idx + 1U) % AVG_N); if (n < AVG_N) n++;
          uint32_t sum = 0;
          for (uint8_t i = 0; i < n; i++) sum += ring[i];
          uint32_t avg = sum / n;
          rpm = (uint16_t)((60UL * TACH_TICK_HZ) / (PULSES_PER_REV * avg));
          xSemaphoreTake(mtxState, portMAX_DELAY); gSt.pulses++; xSemaphoreGive(mtxState);
        }
      }
    }

    if ((xTaskGetTickCount() - lastPulse) > pdMS_TO_TICKS(STALL_TIMEOUT_MS)) {
      rpm = 0; haveLast = 0; n = 0; idx = 0;         /* 펄스 끊김 = 정지 */
    }

    xSemaphoreTake(mtxState, portMAX_DELAY);
    gSt.rpm = rpm;
    gSt.rpmValid = 1;
    xSemaphoreGive(mtxState);
    xEventGroupSetBits(egAlive, ALIVE_FEEDBACK);
  }
}

/* (2) Control: PWM을 바꾸는 유일한 태스크. 명령 큐를 받아 적용 */
static void TaskControl(void *arg)
{
  (void)arg;
  for (;;) {
    CmdMsg m;
    if (xQueueReceive(qCmd, &m, pdMS_TO_TICKS(100)) == pdPASS) {
      xSemaphoreTake(mtxState, portMAX_DELAY);
      switch (m.type) {
        case CMD_DUTY:   gManual = 1; gSt.dutyCmd = (m.value > 100U) ? 100U : m.value; break;  /* 콘솔 */
        case CMD_LINK_DUTY: if (!gManual) gSt.dutyCmd = (m.value > 100U) ? 100U : m.value; break;  /* N3 */
        case CMD_AUTO:   if (gManual) gSt.dutyCmd = BOOT_DUTY; gManual = 0; break;  /* N3 요청이 오면 덮어씀 */
        case CMD_INJECT: gSt.inject  = (m.value <= INJ_FAN_CUT) ? m.value : INJ_NONE; break;
        case CMD_CLEAR:  /* 명시적 해제: 래치와 워치독 안전모드 해제 */
          gSt.latched = 0;
          gSt.spinReq = 1;
          gWdFallback = 0;
          gSt.reason &= (uint16_t)~(RSN_STALL | RSN_WATCHDOG | RSN_LINK_CRC | RSN_TACH_NOISE);
          break;
        default: break;
      }
      xSemaphoreGive(mtxState);
    }

    uint8_t out;
    xSemaphoreTake(mtxState, portMAX_DELAY);
    uint8_t eff = effectiveDuty(), cut = fanCut();
    if (gWdFallback)                      out = 100U;     /* 안전 모드: 최대 냉각 */
    else if (cut || gSt.inject == INJ_PWM_OFF) out = 0U;       /* 고장 주입: 팬 약하게 */
    else                                  out = eff;      /* N3 끊김이면 100 % */
    gSt.dutyOut = out;
    xSemaphoreGive(mtxState);
    pwmSet(out);
    relaySet(gWdFallback || (eff > 0U && !cut));   /* 요구가 0 %면 전원 차단. 고장 주입(f2)은 전원을 유지 */
    xEventGroupSetBits(egAlive, ALIVE_CONTROL);
  }
}

/* (3) Diag: 10 Hz. 명령 대비 실제 RPM 비교 -> 상태/사유 */
static void TaskDiag(void *arg)
{
  (void)arg;
  TickType_t wake = xTaskGetTickCount();
  uint32_t stallMs = 0, lowMs = 0, graceMs = SPINUP_MS;
  uint32_t lastGlitch = 0;
  uint8_t  cutOld = 0;

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));

    xSemaphoreTake(mtxState, portMAX_DELAY);
    uint8_t  cmd  = effectiveDuty();
    uint16_t rpm  = gSt.rpm;
    uint16_t exp  = expectedRpm(cmd);
    uint16_t rsn  = gSt.reason & (uint16_t)(RSN_STALL | RSN_LINK_CRC);   /* 래치 사유는 유지 */

    uint8_t cut = fanCut();
    if (cmd == 0U || gSt.spinReq || (cutOld && !cut)) graceMs = SPINUP_MS;       /* 다음 출발 때 회전이 올라올 시간을 줌 */
    else if (graceMs > 0U)  graceMs -= 100U;
    gSt.spinReq = 0;
    cutOld = cut;

    stallMs = (cmd > 0U && graceMs == 0U && rpm == 0U) ? stallMs + 100U : 0U;
    lowMs   = (cmd > 0U && graceMs == 0U && rpm > 0U && exp > 0U && (uint32_t)rpm * 100U < (uint32_t)exp * DEGRADED_RATIO_PCT)
              ? lowMs + 100U : 0U;

    if (stallMs >= FAULT_CONFIRM_MS) { gSt.latched = 1; rsn |= RSN_STALL; }
    if (lowMs >= DEGRADED_CONFIRM_MS) rsn |= RSN_RPM_LOW;
    if (gSt.inject != INJ_NONE || cut) rsn |= RSN_INJECTED;
    if (gWdFallback)                  rsn |= RSN_WATCHDOG;
    if (gLinkLost)                    rsn |= RSN_LINK_LOST;
    if (gSt.glitches - lastGlitch > 20U) rsn |= RSN_TACH_NOISE;   /* 0.1초에 잡음 20개 이상 */
    lastGlitch = gSt.glitches;

    uint8_t st;
    if (gSt.latched || gWdFallback)  st = COOL_FAULT;
    else if (rsn & RSN_RPM_LOW)      st = COOL_DEGRADED;
    else if (!gSt.rpmValid)          st = COOL_INIT;
    else                             st = COOL_NORMAL;

    gSt.rpmExp = exp;
    gSt.reason = rsn;
    gSt.state  = st;
    xSemaphoreGive(mtxState);
    xEventGroupSetBits(egAlive, ALIVE_DIAG);
  }
}

/* (4) Status: 10 Hz로 N3에 COOL_STATUS 프레임, 2 Hz로 콘솔에 사람이 읽는 줄
 *   UART 프레임: A5 5A | LEN(16) | TYPE(0x11) | COOL_STATUS 16B | CRC16(LEN~끝) LE  = 22 B
 *   COOL_STATUS(노션 ICD): 0 부팅ID u32, 4 상태 u8, 5 사유 u16, 7 유효성 u16,
 *                         9 팬RPM u16, 11 덕트위치 u16, 13 명령위치 u16(듀티x100, 안전 모드/링크 끊김이면 10000), 15 플래그 u8 */
static void TaskStatus(void *arg)
{
  (void)arg;
  TickType_t wake = xTaskGetTickCount();
  uint8_t tick = 0;
  uint8_t f[22];
  char line[128];

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));

    FanState s;
    uint8_t eff, cut;
    xSemaphoreTake(mtxState, portMAX_DELAY); s = gSt; eff = effectiveDuty(); cut = fanCut(); xSemaphoreGive(mtxState);

    uint8_t flags = 0;
    if (s.latched)          flags |= FLG_LATCHED;
    if (s.inject || cut)    flags |= FLG_INJECTED;
    if (gWdFallback)        flags |= FLG_WD_FALLBACK;
    if (gLinkLost)          flags |= FLG_LINK_LOST;
    if (gManual)            flags |= FLG_MANUAL;

    f[0] = 0xA5; f[1] = 0x5A; f[2] = 16; f[3] = 0x11;
    uint8_t *p = &f[4];
    put32(&p[0], gBootId);
    p[4] = s.state;
    put16(&p[5], s.reason);
    put16(&p[7], (uint16_t)((s.rpmValid ? VAL_RPM : 0U) | VAL_CMD));
    put16(&p[9], s.rpm);
    put16(&p[11], 0);                                  /* 덕트 없음 */
    put16(&p[13], (uint16_t)(eff * 100U));              /* 0~10000 비율 */
    p[15] = flags;
    put16(&f[20], crc16(&f[2], 18));
    HAL_UART_Transmit(&huart1, f, sizeof f, 10);

    if (gStream && (++tick % 5U) == 0U) {
      snprintf(line, sizeof line,
               "%s duty=%3u%% out=%3u%% rpm=%4u exp=%4u state=%-8s reason=0x%04X inj=%u pulses=%lu\r\n",
               gManual ? "MAN " : "AUTO", s.dutyCmd, s.dutyOut, s.rpm, s.rpmExp, stateName(s.state), s.reason, s.inject,
               (unsigned long)s.pulses);
      conWrite(line);
    }
    xEventGroupSetBits(egAlive, ALIVE_STATUS);
  }
}

/* (5) Link: N3 요청 프레임 수신
 *   A5 5A | LEN(4) | TYPE(0x21) | 듀티 u8 | 플래그 u8(bit0=래치 해제, bit1=시연용 팬 정지) | 순번 u8 | 케이스 온도 u8(0.5 °C) | CRC16 LE */
static void TaskLink(void *arg)
{
  (void)arg;
  uint8_t buf[40], st = 0, len = 0, idx = 0;
  for (;;) {
    uint8_t b;
    if (xQueueReceive(qLinkRx, &b, portMAX_DELAY) != pdPASS) continue;
    switch (st) {
      case 0: st = (b == 0xA5) ? 1 : 0; break;
      case 1: st = (b == 0x5A) ? 2 : (b == 0xA5 ? 1 : 0); break;
      case 2: len = b; if (len > 32U) { st = 0; break; } buf[0] = b; idx = 1; st = 3; break;
      default:
        buf[idx++] = b;
        if (idx == (uint8_t)(len + 4U)) {          /* LEN + TYPE + payload + CRC2 */
          uint16_t rc = (uint16_t)(buf[idx - 2] | (buf[idx - 1] << 8));
          xSemaphoreTake(mtxState, portMAX_DELAY);
          if (rc == crc16(buf, (uint16_t)(idx - 2))) {
            gSt.linkOk++;
            if (buf[1] == 0x21 && len >= 4U) {
              gSt.lastReqSeq = buf[4];
              gSt.caseTempX2 = buf[5];
              gSt.linkCut = (buf[3] >> 1) & 1U;
              xSemaphoreGive(mtxState);
              gLinkLost = 0;
              xTimerReset(tmLink, pdMS_TO_TICKS(10));       /* 첫 정상 요청부터 감시 시작 */
              sendCmd(CMD_LINK_DUTY, buf[2]);
              if (buf[3] & 0x01U) sendCmd(CMD_CLEAR, 0);
              st = 0;
              break;
            }
          } else {
            gSt.linkCrcErr++;
            gSt.reason |= RSN_LINK_CRC;
          }
          xSemaphoreGive(mtxState);
          st = 0;
        }
        break;
    }
  }
}

/* (6) Console: PC 시리얼 모니터 명령 (줄 끝 Enter) */
static void TaskConsole(void *arg)
{
  (void)arg;
  char cmd[24];
  uint8_t n = 0;
  conWrite("\r\n[AERIS N4] fan monitor ready. 'h' = help\r\n");
  for (;;) {
    uint8_t c;
    if (xQueueReceive(qConRx, &c, portMAX_DELAY) != pdPASS) continue;
    if (c != '\r' && c != '\n') {
      if (n < sizeof cmd - 1U) cmd[n++] = (char)c;
      continue;
    }
    if (n == 0U) continue;
    cmd[n] = '\0';
    n = 0;

    if (cmd[0] == 'd') {                                  /* d50 : 듀티 50 % */
      int v = atoi(&cmd[1]);
      if (v < 0) v = 0;
      if (v > 100) v = 100;
      sendCmd(CMD_DUTY, (uint8_t)v);
      conWrite("ok duty (manual, N3 ignored; a = back to auto)\r\n");
    } else if (cmd[0] == 'a') {                           /* N3 자동 모드 복귀 */
      sendCmd(CMD_AUTO, 0);
      conWrite("ok auto (N3 request)\r\n");
    } else if (cmd[0] == 'f') {                           /* f1 회전수 끊김, f2 PWM 끔, f3 팬 정지, f0 해제 */
      sendCmd(CMD_INJECT, (uint8_t)atoi(&cmd[1]));
      conWrite("ok inject\r\n");
    } else if (cmd[0] == 'c') {
      sendCmd(CMD_CLEAR, 0);
      conWrite("ok clear\r\n");
    } else if (cmd[0] == 'l') {                           /* l0 LED 끔, l1 켬 */
      gLedOn = (cmd[1] != '0');
      conWrite(gLedOn ? "ok led on\r\n" : "ok led off\r\n");
    } else if (cmd[0] == 'p') {
      gStream = !gStream;
    } else if (cmd[0] == 's') {
      char line[160];
      FanState s;
      xSemaphoreTake(mtxState, portMAX_DELAY); s = gSt; xSemaphoreGive(mtxState);
      snprintf(line, sizeof line,
               "boot=%08lX glitch=%lu tachDrop=%lu linkOk=%lu linkCrc=%lu reqSeq=%u freeHeap=%u\r\n",
               (unsigned long)gBootId, (unsigned long)s.glitches, (unsigned long)s.tachDrops,
               (unsigned long)s.linkOk, (unsigned long)s.linkCrcErr, s.lastReqSeq,
               (unsigned)xPortGetFreeHeapSize());
      conWrite(line);
      conWrite("stack min free (words):");
      for (int i = 0; i < 8; i++) {
        snprintf(line, sizeof line, " %s=%u", kTaskName[i], (unsigned)uxTaskGetStackHighWaterMark(hTask[i]));
        conWrite(line);
      }
      conWrite("\r\n");
    } else {
      conWrite("d<0-100> manual duty | a auto(N3) | f1 tach-loss inject | f2 pwm-off inject | f3 fan stop | f0 inject off\r\n"
               "c clear latch | l0/l1 fan LED off/on | p periodic print on/off | s counters+stack\r\n");
    }
  }
}

/* (7) Safety: 최고 우선순위. 4개 태스크 생존 신호가 0.5초 안에 다 오지 않으면 팬 100 % */
static void TaskSafety(void *arg)
{
  (void)arg;
  for (;;) {
    EventBits_t b = xEventGroupWaitBits(egAlive, ALIVE_ALL, pdTRUE, pdTRUE, pdMS_TO_TICKS(ALIVE_TIMEOUT_MS));
    if ((b & ALIVE_ALL) == ALIVE_ALL) {
#ifdef HAL_IWDG_MODULE_ENABLED
      HAL_IWDG_Refresh(&hiwdg);       /* 다 살아 있을 때만 하드웨어 워치독 갱신 */
#endif
    } else {
      gWdFallback = 1;
      relaySet(1);
      pwmSet(100U);                    /* Control이 멈췄어도 직접 최대 냉각 */
    }
  }
}

/* (8) Led: 팬 LED 색 = 모터 케이스 온도 (N3 트윈이 보낸 값). 3D 화면(turbo, 20~45 °C)과 같은 온도에서 같은 색:
 *   20 파랑 - 26 청록 - 30 초록 - 35 노랑(팬 켜짐) - 40 주황 - 45 빨강, 사이는 직선으로 섞음
 *   색이 계속 켜져 있으면 온도, 깜빡이면 이상: 빨강 고장/안전 모드, 보라 N3 끊김, 주황 성능저하. 온도를 모르면 약한 흰색
 *   10 Hz로 계속 보내서 LED 전원이 나중에 들어와도 맞춰짐 */
static void ledTempColor(uint8_t tempX2, uint8_t c[3])
{
  static const uint8_t t[6] = { 40, 52, 60, 70, 80, 90 };                  /* 온도 x 2 (0.5 °C 단위) */
  static const uint8_t k[6][3] = { {0, 0, 48}, {0, 26, 22}, {0, 48, 0}, {32, 16, 0}, {41, 7, 0}, {48, 0, 0} };
  uint32_t x = (tempX2 < t[0]) ? t[0] : (tempX2 > t[5]) ? t[5] : tempX2, s = 0;
  while (s < 4U && x >= t[s + 1U]) s++;
  uint32_t span = t[s + 1U] - t[s], f = x - t[s];
  for (int i = 0; i < 3; i++) c[i] = (uint8_t)((k[s][i] * (span - f) + k[s + 1U][i] * f) / span);
}

static void ledColor(uint8_t state, uint8_t tempX2, uint8_t lost, uint8_t blink, uint8_t c[3])
{
  static const uint8_t kRed[3] = {60, 0, 0}, kPurple[3] = {30, 0, 30}, kOrange[3] = {45, 15, 0}, kWhite[3] = {4, 4, 4};
  const uint8_t *p = (state == COOL_FAULT) ? kRed : lost ? kPurple : (state == COOL_DEGRADED) ? kOrange : NULL;
  if (p)                { if (blink) memcpy(c, p, 3); else memset(c, 0, 3); }
  else if (tempX2)      ledTempColor(tempX2, c);
  else                  memcpy(c, kWhite, 3);
}

static void TaskLed(void *arg)
{
  (void)arg;
  TickType_t wake = xTaskGetTickCount();
  uint8_t tick = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));
    uint8_t st, t, c[3] = {0, 0, 0};
    xSemaphoreTake(mtxState, portMAX_DELAY); st = gSt.state; t = gSt.caseTempX2; xSemaphoreGive(mtxState);
    tick++;
    if (gLedOn) ledColor(st, t, gLinkLost, (tick / 3U) & 1U, c);
    (void)FanLed_Show(c[0], c[1], c[2]);
  }
}

/* ============================ 7. 시작 ============================ */
void FanApp_Start(void)
{
  memset(&gSt, 0, sizeof gSt);
  gSt.dutyCmd = BOOT_DUTY;
  gSt.state   = COOL_INIT;
  gBootId = HAL_GetUIDw0() ^ (HAL_GetUIDw1() << 7) ^ (SysTick->VAL << 16) ^ HAL_GetTick();

  mtxState   = xSemaphoreCreateMutex();
  mtxConsole = xSemaphoreCreateMutex();
  qTach      = xQueueCreate(16, sizeof(uint16_t));
  qCmd       = xQueueCreate(8, sizeof(CmdMsg));
  qLinkRx    = xQueueCreate(64, sizeof(uint8_t));
  qConRx     = xQueueCreate(32, sizeof(uint8_t));
  egAlive    = xEventGroupCreate();
  tmLink     = xTimerCreate("link", pdMS_TO_TICKS(LINK_TIMEOUT_MS), pdFALSE, NULL, linkTimeoutCb);
  configASSERT(mtxState && mtxConsole && qTach && qCmd && qLinkRx && qConRx && egAlive && tmLink);
  configASSERT(__HAL_TIM_GET_AUTORELOAD(&htim1) < 0xFFFFU);   /* Period가 기본값 65535면 100 %가 0 %로 나감 */

  /* 스택 단위: word(4바이트). snprintf 쓰는 태스크는 넉넉하게 */
  xTaskCreate(TaskSafety,   kTaskName[0], 128, NULL, tskIDLE_PRIORITY + 6, &hTask[0]);
  xTaskCreate(TaskFeedback, kTaskName[1], 160, NULL, tskIDLE_PRIORITY + 5, &hTask[1]);
  xTaskCreate(TaskControl,  kTaskName[2], 128, NULL, tskIDLE_PRIORITY + 4, &hTask[2]);
  xTaskCreate(TaskLink,     kTaskName[3], 160, NULL, tskIDLE_PRIORITY + 3, &hTask[3]);
  xTaskCreate(TaskDiag,     kTaskName[4], 160, NULL, tskIDLE_PRIORITY + 2, &hTask[4]);
  xTaskCreate(TaskStatus,   kTaskName[5], 320, NULL, tskIDLE_PRIORITY + 2, &hTask[5]);
  xTaskCreate(TaskConsole,  kTaskName[6], 320, NULL, tskIDLE_PRIORITY + 1, &hTask[6]);
  configASSERT(xTaskCreate(TaskLed, kTaskName[7], 128, NULL, tskIDLE_PRIORITY + 1, &hTask[7]) == pdPASS);  /* 마지막 = 힙 부족 확인 */

  /* 주변장치 시작 */
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  relaySet(1);
  g.Pin = GPIO_PIN_5; g.Mode = GPIO_MODE_OUTPUT_PP; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &g);
  FanLed_Init();
  pwmSet(BOOT_DUTY);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_1);
  HAL_UART_Receive_IT(&huart1, &rxByte1, 1);
  HAL_UART_Receive_IT(&huart2, &rxByte2, 1);
}
