/*
 * app.c — N3 (TMU) firmware: sensors + real-time thermal digital twin of the 17HS4023 rig.
 *
 * Hardware (Nucleo-F103RB)
 *   PA0 / A0  ADC1_IN0  KY-013 analog temp (NTC 10k B3950 + 10k), powered from 3V3   -> motor case
 *   PB5 / D4  ONEWIRE   DS18B20 module, powered from 3V3                             -> ambient air
 *   PA8 / D7  DRV_ENA   TB6600 ENA+ (ENA- to GND). HIGH = motor current OFF
 *   PC7 / D9  external fault button to GND (internal pull-up), EXTI7: pressed = demo fault 'x'
 *   USART2    ST-Link virtual COM, 115200 8N1
 *
 * Task / IPC structure (native FreeRTOS API)
 *
 *   USART2 RX ISR --xQueueSendFromISR--> cmdQueue --> CmdTask (prio 2)
 *                                                       |  'k' -> xTaskNotify(TwinTask, NOTIFY_RESET)
 *   EXTI7 ISR (button) --binary semaphore btnSem--> ButtonTask (prio 2, debounce) --'x'--> cmdQueue
 *   SensorTask (prio 3, 1 Hz vTaskDelayUntil)            |  's' -> reads twinShared under twinMutex
 *     ADC + DS18B20 (critical section for 1-Wire)        v
 *     --sampleQueue--> TwinTask (prio 2): EKF + prediction --logQueue--> LogTask (prio 1) -> CSV
 *                          |  writes twinShared (twinMutex)     uartMutex: one UART writer at a time
 *                          |  twin-based protection (predicted winding temperature)
 *   sysEvents (event group): EV_DRV_ON, EV_OVERTEMP, EV_AMB_OK, EV_TWIN_OK, EV_TWIN_WARN
 *
 * CSV columns (first 7 unchanged from the heating-test firmware):
 *   t_s,T_case,T_case2,T_amb,I_A,drv_on,adc_case,
 *   Tw_est,Tc_est,R_ca,R_ca_sd,P_W,fan,Tc10_off,Tc10_50,Tc10_100,Tss_off,Tss_50,Tss_100,fan_rec,health,rej,
 *   fan_rec = fan mode actually requested from N4
 *   R_ca_now,fan_rpm,fan_state   (appended; R_ca = fan-off value at dT_ref, R_ca_now = resistance in effect now;
 *   fan_rpm / fan_state come from N4: 0 INIT 1 NORMAL 2 DEGRADED 3 FAULT, nan = N4 silent)
 *   sev,event   THERM_HEALTH severity (0 INIT 1 NORMAL 2 WARNING 3 LIMIT_REACHED = divert 4 UNKNOWN), event ID (0 none)
 * Commands: e enable heating, d disable, r reset time,
 *           x demo fault: cut the fan, v demo fault: fan cut and N4 not answering,
 *           c end the demo fault and reset all latches (over-temp, N4 fan fault, divert event),
 *           k reset twin, s twin status line, a = auto fan (case >= FAN_ON_C -> N4), 0/1/2 = manual fan command
 * N4 link (USART1 PA9/D8 TX, PA10/D2 RX, fan_link.c): duty request 0/50/100 % at 10 Hz, COOL_STATUS back at 10 Hz.
 *           Auto: the fan starts when the case reaches FAN_ON_C (35 C), stops below FAN_OFF_C (32 C);
 *           in between the twin's prediction picks 50 or 100 % (fan_demand() in fan_proto.c).
 * N1 link (USART3 PB10/D6 TX, PB11 RX, gw_link.c): THERM_HEALTH at 10 Hz; therm_health.c decides "cooling failed -> divert".
 *           The twin uses the fan state MEASURED by N4; without N4 it assumes the manual mode (auto: off).
 */
#include "app.h"
#include "main.h"
#include "ds18b20.h"
#include "twin.h"
#include "fan_link.h"
#include "gw_link.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

extern ADC_HandleTypeDef  hadc1;
extern UART_HandleTypeDef huart2;

/* ---------------- configuration ---------------- */
#define SAMPLE_PERIOD_MS   1000U
#define CASE_LOST_N        5U        /* this many bad case readings in a row: heater off, fan 100 % */
#define RCA_MIN_DT_K       3.0f      /* R_ca is adapted only when the case is this much above ambient */
#define AMB_HOLD_N         10U       /* keep the last ambient value over this many failed DS18B20 reads */
#define T_CUTOFF_C         80.0f     /* hard limit on the measured case temperature */
#define TW_CUTOFF_C        95.0f     /* twin limit on the ESTIMATED winding temperature */
#define INJECT_MAX_C       50.0f     /* a demo fault is ended automatically above this case temperature */
#define P_HEAT_W           1.9f      /* heat into the MOTOR when the driver is on: supply 12 V x 0.25 A = 3 W includes TB6600 loss; fitted 1.8-2.0 W from the 2026-12-06 rig log (C 115-121 J/K matches Icepak) */
#define BTN_PORT           GPIOC     /* external fault button: PC7 = D9, other leg to GND */
#define BTN_PIN            GPIO_PIN_7
#define BTN_PRESSED        GPIO_PIN_RESET
#define BTN_POLL_MS        10U
#define BTN_STABLE_N       5U        /* this many equal readings in a row = pressed / released */
#define BTN_FAULT_CMD      'x'       /* 'x' fan failure, 'v' N4 not answering */
#define NTC_ON_LOW_SIDE    1
#define NTC_R0             10000.0f
#define NTC_BETA           3950.0f
#define R_FIXED            10000.0f

/* Icepak transient fit (cooling/ansys/results/heatup_Motor_v2_HeatUp_fit.json):
 * R_ca 8.83 K/W, C 120 J/K split winding 30 / case 90, R_wc 1.38 K/W (n = 0 fit, superseded below).
 * fan_gain = R_ca(natural) / R_ca(v) from the Icepak cross-flow sweep (ansys/results/fan_sweep.csv,
 *   9 speeds 0.25..5 m/s: 0.5 -> 1.530, 1 -> 1.801, 2 -> 2.067, 5 -> 2.527; R_wc stays 1.396 K/W;
 *   curve fit gain = 1 + 0.749 v^0.458 in ansys/results/fan_gain_fit.json).
 * Assumed fan speeds until the real fan is measured: 50 % PWM ~ 1 m/s, 100 % ~ 2 m/s.
 * The online R_ca adaptation absorbs the remaining mismatch.
 * Natural convection is dT dependent: G_eff = G*k*(dT/dT_ref)^n. Icepak (sweep_ext_power.csv):
 *   v=0: R_ca 9.081 K/W @ dT 18.2 K (2 W) -> 7.811 K/W @ dT 46.9 K (6 W)  => n = 0.159 -> 0.16
 *   v=2 m/s: 4.354 / 4.392 / 4.415 K/W at 2 / 3.92 / 6 W (< 1.5 %)        => n = 0 with the fan
 * r_ca0 and fan_gain were obtained at 3.92 W (dT_case ~ 35 K) -> dT_ref = 35 K.
 * With n = 0.16, (r_ca0, c_w, c_c) were refit to the 3.92 W natural heat-up (model/twin_ref.py --validate):
 *   open loop Tc/Tw RMSE 0.081/0.051 K (old n = 0 set 30/90/8.83: 0.365/0.409 K).
 * Side effect on the fan modes: fan_gain is a ratio to the sweep's natural R (9.077 K/W at 3.92 W), so the
 *   effective fan resistance is r_ca0/k. At 2 m/s: 8.63/2.067 = 4.175 K/W (old 8.83 -> 4.272), vs the Icepak
 *   steady sweep 4.392 K/W (-4.9 %, old -2.7 %) and the Icepak 2 m/s transient fit 4.057 K/W (+2.9 %).
 *   Kept k = 2.067: renormalising to the steady sweep (k2 = 8.63/4.392 = 1.965) makes the 2 m/s heat-up
 *   open loop worse (Tc/Tw RMSE 0.349/0.312 -> 0.790/0.748 K). The online R_ca adaptation absorbs the rest. */
static const twin_params_t TWIN_PARAMS = {
    .r_wc = 1.376f, .c_w = 23.4f, .c_c = 100.6f, .r_ca0 = 8.63f,
    .fan_gain = { 1.0f, 1.801f, 2.067f },     /* solved points at 1 and 2 m/s */
    .phi_n    = { 0.16f, 0.0f, 0.0f },        /* dT exponent: natural convection only */
    .dt_ref   = 35.0f,
    .dt_min   = 2.0f,                         /* phi frozen below 2 K (and for dT <= 0) */
};

/* ---------------- types / objects ---------------- */
typedef struct {
    uint32_t t_ms;
    float    t_case;     /* NAN if invalid */
    float    t_amb;      /* NAN if invalid */
    uint16_t adc_case;
    uint8_t  drv_on;
} sample_t;

typedef struct {
    sample_t   s;
    twin_out_t tw;
    float      p_w;
    uint8_t    fan;
    uint8_t    want;       /* fan mode requested from N4 */
    uint8_t    n4_state;   /* COOL_* */
    uint8_t    n4_ok;      /* 1 = fresh COOL_STATUS */
    uint16_t   rpm;
    uint8_t    sev;        /* THERM_HEALTH severity TH_* */
    uint32_t   event;      /* latched divert event, 0 = none */
} logrec_t;

#define EV_DRV_ON     (1U << 0)
#define EV_OVERTEMP   (1U << 1)
#define EV_AMB_OK     (1U << 2)
#define EV_TWIN_OK    (1U << 3)
#define EV_TWIN_WARN  (1U << 4)

#define NOTIFY_RESET  (1U << 0)

static QueueHandle_t      sampleQueue;    /* SensorTask -> TwinTask */
static QueueHandle_t      logQueue;       /* TwinTask   -> LogTask  */
static QueueHandle_t      cmdQueue;       /* UART ISR   -> CmdTask  */
static SemaphoreHandle_t  uartMutex;
static SemaphoreHandle_t  btnSem;         /* EXTI7 ISR -> ButtonTask (binary) */
static SemaphoreHandle_t  twinMutex;      /* guards twinShared */
static EventGroupHandle_t sysEvents;
static TaskHandle_t       twinTaskHandle;

static logrec_t           twinShared;     /* latest twin result, for CmdTask now and the ICD TX task later */
static volatile uint8_t   fanMode;        /* manual fan mode 0/1/2 */
static volatile uint8_t   fanAuto = 1;    /* 1: temperature threshold + twin drive N4 (closed loop) */
static volatile uint8_t   caseBad = CASE_LOST_N;   /* consecutive bad case readings (SensorTask writes) */
static volatile uint8_t   divertReset;             /* CmdTask -> TwinTask: explicit test reset */
static volatile uint32_t  t0_ms;
static uint8_t            rx_byte;

/* ---------------- helpers ---------------- */
static void uart_print(const char *s)
{
    xSemaphoreTake(uartMutex, portMAX_DELAY);
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 200);
    xSemaphoreGive(uartMutex);
}

static void set_driver(bool on)
{
    /* TB6600: ENA active (HIGH on ENA+) = output stage disabled */
    HAL_GPIO_WritePin(DRV_ENA_GPIO_Port, DRV_ENA_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    if (on) xEventGroupSetBits(sysEvents, EV_DRV_ON);
    else    xEventGroupClearBits(sysEvents, EV_DRV_ON);
}

static void trip(const char *why)
{
    set_driver(false);
    xEventGroupSetBits(sysEvents, EV_OVERTEMP);
    uart_print(why);
}

static uint16_t adc_read_avg(void)
{
    uint32_t acc = 0;
    for (int i = 0; i < 16; i++) {
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK) acc += HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
    }
    return (uint16_t)(acc / 16U);
}

/* boot ID source: ADC noise, so that event 1 after a restart is not taken for event 1 before it */
static uint32_t boot_entropy(void)
{
    uint32_t h = 2166136261U ^ HAL_GetUIDw0();
    for (int i = 0; i < 64; i++) {
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK) h = (h ^ HAL_ADC_GetValue(&hadc1)) * 16777619U;
        HAL_ADC_Stop(&hadc1);
        h = (h ^ SysTick->VAL) * 16777619U;
    }
    return h;
}

static float ntc_temp_c(uint16_t adc)
{
    if (adc < 5 || adc > 4090) return NAN;          /* open / short */
    float ratio = adc / 4095.0f;
#if NTC_ON_LOW_SIDE
    float r_ntc = R_FIXED * ratio / (1.0f - ratio);
#else
    float r_ntc = R_FIXED * (1.0f - ratio) / ratio;
#endif
    float inv_t = 1.0f / 298.15f + logf(r_ntc / NTC_R0) / NTC_BETA;
    return 1.0f / inv_t - 273.15f;
}

/* fixed-point float printing (no printf float support needed) */
static int fmt_f(char *dst, size_t n, float v, int decimals)
{
    if (isnan(v) || isinf(v)) return snprintf(dst, n, "nan");
    int32_t scale = (decimals == 1) ? 10 : (decimals == 2) ? 100 : 1000;
    int32_t x = (int32_t)lroundf(v * scale);
    const char *sign = (x < 0) ? "-" : "";
    if (x < 0) x = -x;
    return snprintf(dst, n, "%s%ld.%0*ld", sign, (long)(x / scale), decimals, (long)(x % scale));
}

/* append ",<v>" to a line buffer */
static size_t add_f(char *line, size_t len, size_t cap, float v, int dec)
{
    if (len + 2 >= cap) return len;
    line[len++] = ',';
    int n = fmt_f(line + len, cap - len, v, dec);
    if (n > 0) len += (size_t)n;
    if (len >= cap) len = cap - 1;
    return len;
}

/* ---------------- UART RX ISR -> cmdQueue ---------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        BaseType_t woken = pdFALSE;
        xQueueSendFromISR(cmdQueue, &rx_byte, &woken);
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
        portYIELD_FROM_ISR(woken);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        __HAL_UART_CLEAR_OREFLAG(huart);                /* HAL leaves ORE set -> endless interrupt */
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
}

/* USART2 global interrupt (not enabled in the .ioc, so the handler lives here). */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* ---------------- fault button: EXTI ISR -> btnSem ---------------- */
void EXTI9_5_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(BTN_PIN);
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == BTN_PIN) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(btnSem, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

static void button_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin  = BTN_PIN;
    g.Mode = GPIO_MODE_IT_FALLING;
    g.Pull = GPIO_PULLUP;                                 /* not connected = not pressed */
    HAL_GPIO_Init(BTN_PORT, &g);
    __HAL_GPIO_EXTI_CLEAR_IT(BTN_PIN);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 6, 0);             /* uses a FromISR call: must be >= 5 */
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/* ---------------- tasks ---------------- */
/* One press = one demo fault, the same path as the key. It only starts a fault: ending it ('c') also clears
 * the over-temperature latch, so that stays a deliberate console command. */
static void ButtonTask(void *arg)
{
    (void)arg;
    const uint8_t cmd = BTN_FAULT_CMD;
    for (;;) {
        xSemaphoreTake(btnSem, portMAX_DELAY);
        uint8_t down = 0;
        do vTaskDelay(pdMS_TO_TICKS(BTN_POLL_MS));
        while (HAL_GPIO_ReadPin(BTN_PORT, BTN_PIN) == BTN_PRESSED && ++down < BTN_STABLE_N);
        if (down < BTN_STABLE_N) continue;                /* bounce (the next edge retries) or noise on the wire */
        uart_print("# BUTTON pressed\r\n");
        xQueueSend(cmdQueue, &cmd, pdMS_TO_TICKS(100));
        for (uint8_t up = 0; up < BTN_STABLE_N; ) {       /* wait until it is released */
            vTaskDelay(pdMS_TO_TICKS(BTN_POLL_MS));
            up = (HAL_GPIO_ReadPin(BTN_PORT, BTN_PIN) != BTN_PRESSED) ? (uint8_t)(up + 1U) : 0U;
        }
        xSemaphoreTake(btnSem, 0);                        /* drop the edges from the release bounce */
    }
}

static void SensorTask(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    float t_amb = NAN, t_new;
    uint8_t ambBad = 0;

    ds18b20_start_conversion();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

        sample_t s;
        s.t_ms     = HAL_GetTick() - t0_ms;
        s.adc_case = adc_read_avg();
        s.t_case   = ntc_temp_c(s.adc_case);

        if (!isnan(s.t_case)) caseBad = 0;
        else if (caseBad < CASE_LOST_N) caseBad++;

        if (ds18b20_read_c(&t_new) && t_new != 85.0f) {   /* 85.0 = power-on value, not a measurement */
            t_amb = t_new;
            ambBad = 0;
            xEventGroupSetBits(sysEvents, EV_AMB_OK);
        } else if (ambBad < AMB_HOLD_N) {
            ambBad++;                                     /* hold the last value */
        } else {
            t_amb = NAN;
            xEventGroupClearBits(sysEvents, EV_AMB_OK);
        }
        ds18b20_start_conversion();               /* ready by the next period (750 ms max) */
        s.t_amb = t_amb;

        EventBits_t ev = xEventGroupGetBits(sysEvents);
        if ((ev & EV_DRV_ON) && !isnan(s.t_case) && s.t_case >= T_CUTOFF_C)
            trip("# OVER-TEMPERATURE (case sensor): driver disabled, send 'c' to clear\r\n");
        if ((ev & EV_DRV_ON) && caseBad >= CASE_LOST_N)
            trip("# CASE SENSOR LOST: driver disabled, check A0 wiring, then send 'c'\r\n");
        s.drv_on = (xEventGroupGetBits(sysEvents) & EV_DRV_ON) ? 1 : 0;

        xQueueSend(sampleQueue, &s, 0);           /* drop if the twin is behind */
    }
}

static void TwinTask(void *arg)
{
    (void)arg;
    sample_t s;
    logrec_t r;
    uint8_t want = 0;          /* fan mode requested from N4 */
    static th_state_t ths;
    th_msg_t th;
    uint8_t sevOld = TH_INIT;
    twin_init(&TWIN_PARAMS);

    for (;;) {
        if (xQueueReceive(sampleQueue, &s, portMAX_DELAY) != pdTRUE) continue;

        uint32_t note = 0;
        /* a demo fault must never endanger the rig */
        if (fan_link_injected() && (caseBad >= CASE_LOST_N || s.t_case >= INJECT_MAX_C ||
                                    (xEventGroupGetBits(sysEvents) & EV_OVERTEMP))) {
            fan_link_inject(FAN_INJ_NONE);
            uart_print("# demo fault ended automatically (too hot, sensor lost or protection active): fan allowed again\r\n");
        }
        if (xTaskNotifyWait(0, 0xFFFFFFFFUL, &note, 0) == pdTRUE && (note & NOTIFY_RESET)) {
            twin_reset();
            uart_print("# twin reset: re-initialising from the next sample\r\n");
        }

        r.s   = s;
        fan_status_t fs;
        r.n4_ok    = (uint8_t)fan_link_get(&fs);
        r.n4_state = fs.state;
        r.rpm      = fs.rpm;
        /* real fan state measured by N4 (0 when stalled); N4 silent: assume no cooling in auto */
        r.fan = r.n4_ok ? fan_proto_mode(&fs) : (fanAuto ? 0U : fanMode);
        r.p_w = s.drv_on ? P_HEAT_W : 0.0f;
        /* N4 was there and went silent: it may be running the fan at 100 %, so do not learn R_ca from it */
        bool n4_lost = !r.n4_ok && fs.boot_id != 0U;
        /* case close to ambient: almost no heat flows, so R_ca cannot be observed (sensor offset would drive it) */
        bool rest = !(s.t_case - s.t_amb >= RCA_MIN_DT_K);
        twin_hold_rca(n4_lost || rest);
        twin_step(SAMPLE_PERIOD_MS / 1000.0f, r.p_w, s.t_amb, s.t_case, r.fan, &r.tw);

        if (r.tw.valid) {
            if (r.tw.health == TWIN_OK) {
                xEventGroupSetBits(sysEvents, EV_TWIN_OK);
                xEventGroupClearBits(sysEvents, EV_TWIN_WARN);
            } else {
                xEventGroupClearBits(sysEvents, EV_TWIN_OK);
                xEventGroupSetBits(sysEvents, EV_TWIN_WARN);
            }
            /* twin-based protection: the winding is not measured, the twin estimates it */
            if (s.drv_on && r.tw.t_w >= TW_CUTOFF_C)
                trip("# OVER-TEMPERATURE (twin winding estimate): driver disabled, send 'c' to clear\r\n");
        }

        /* fan request: temperature threshold, the twin picks 50/100 %. No sensor or too hot: 100 % */
        static const uint8_t duty[TWIN_FAN_MODES] = { 0U, 50U, 100U };
        uint8_t old = want;
        if (!fanAuto) want = fanMode;
        else if (!r.tw.valid || caseBad >= CASE_LOST_N || r.tw.health == TWIN_CRIT ||
                 (xEventGroupGetBits(sysEvents) & EV_OVERTEMP)) want = 2U;
        else want = fan_demand(r.tw.t_c, r.tw.fan_rec, old);
        r.want = want;
        fan_link_request(duty[want % TWIN_FAN_MODES], (r.tw.valid && caseBad < CASE_LOST_N) ? r.tw.t_c : NAN);
        if (fanAuto && (old > 0U) != (want > 0U))
            uart_print(want ? "# fan AUTO: ON\r\n" : "# fan AUTO: OFF (case cooled down)\r\n");

        /* cooling failure -> THERM_HEALTH for N1 (the Zybo decides on the diversion) */
        if (divertReset) { divertReset = 0; th_reset(&ths); }
        bool tripped = (xEventGroupGetBits(sysEvents) & EV_OVERTEMP) != 0U;
        th_in_t in = {
            .twin_ok = r.tw.valid != 0U, .case_ok = caseBad < CASE_LOST_N, .amb_ok = !isnan(s.t_amb),
            .n4_ok = r.n4_ok != 0U, .heater = s.drv_on != 0U, .want_fan = want > 0U, .fan_turning = r.fan > 0U,
            .injected = fan_link_injected() != FAN_INJ_NONE || (r.n4_ok && (fs.flags & FAN_FLG_INJECTED)), .hw_cutoff = tripped, .n4_state = r.n4_state,
            .t_case = r.tw.t_c, .t_amb = s.t_amb,
        };
        th_eval(&ths, &in, &th);
        gw_link_publish(&th);
        /* 'c' was pressed before the fan was repaired: it turns now, so clear N4's latch again (never its safety mode) */
        static uint8_t again;
        if (ths.reset_req && r.n4_ok && r.fan > 0U && (fs.flags & FAN_FLG_LATCHED) && !(fs.flags & FAN_FLG_WD)) {
            if (++again >= 3U) { again = 0; fan_link_clear_fault(); }
        } else again = 0;
        r.sev   = th.severity;
        r.event = th.event;
        if (th.severity != sevOld) {
            static const char *TN[] = { "INIT", "NORMAL", "WARNING", "LIMIT_REACHED", "UNKNOWN" };
            char a[12], b[12], line[160];
            fmt_f(a, sizeof a, r.tw.t_c, 1);
            fmt_f(b, sizeof b, r.tw.tc_ss[0], 1);
            snprintf(line, sizeof line, "# THERM_HEALTH %s -> %s  reason 0x%02X  case %s C  (without fan it would reach %s C)%s\r\n",
                     TN[sevOld], TN[th.severity], th.reason, a, b, th.severity == TH_LIMIT ? "  *** DIVERT ***" : "");
            uart_print(line);
            sevOld = th.severity;
        }

        xSemaphoreTake(twinMutex, portMAX_DELAY);
        twinShared = r;
        xSemaphoreGive(twinMutex);

        xQueueSend(logQueue, &r, 0);

    }
}

static void print_status(void)
{
    logrec_t r;
    xSemaphoreTake(twinMutex, portMAX_DELAY);
    r = twinShared;
    xSemaphoreGive(twinMutex);

    static const char *HN[] = { "OK", "WARN", "CRIT" };
    static const char *FN[] = { "off", "50%", "100%" };
    char a[12], b[12], c[12], g[12], d[12], e[12], f[12], line[200];
    fmt_f(a, sizeof a, r.tw.t_w, 1);
    fmt_f(b, sizeof b, r.tw.t_c, 1);
    fmt_f(c, sizeof c, r.tw.r_ca, 2);
    fmt_f(g, sizeof g, r.tw.r_ca_now, 2);
    fmt_f(d, sizeof d, r.tw.tc_ss[0], 1);
    fmt_f(e, sizeof e, r.tw.tc_ss[1], 1);
    fmt_f(f, sizeof f, r.tw.tc_ss[2], 1);
    snprintf(line, sizeof line,
             "# twin: Tw=%s Tc=%s R_ca=%s (now %s) K/W | steady Tc off/50/100 = %s/%s/%s | fan now %s, recommend %s | %s\r\n",
             a, b, c, g, d, e, f, FN[r.fan % 3], FN[r.tw.fan_rec % 3], HN[r.tw.health % 3]);
    uart_print(line);

    static const char *SN[] = { "INIT", "NORMAL", "DEGRADED", "FAULT", "UNKNOWN" };
    fan_status_t fs;
    uint32_t ok, bad;
    int fresh = fan_link_get(&fs);
    fan_link_counters(&ok, &bad);
    snprintf(line, sizeof line,
             "# N4: %s %s duty %u %% rpm %u reason 0x%04X flags 0x%02X | rx ok %lu bad %lu | fan ctrl %s%s\r\n",
             fresh ? "ok" : "SILENT", SN[fs.state > 4U ? 4U : fs.state], fs.cmd_x100 / 100U, fs.rpm, fs.reason,
             fs.flags, (unsigned long)ok, (unsigned long)bad, fanAuto ? "AUTO" : "MANUAL",
             (fs.flags & FAN_FLG_MANUAL) ? " (N4 console holds the fan: send 'a' there)" : "");
    uart_print(line);
    if (fresh && (fs.flags & FAN_FLG_INJECTED) && fan_link_injected() == FAN_INJ_NONE)
        uart_print("# the N4 console holds a test fault: send 'f0' there\r\n");
    gw_link_info(line, sizeof line);
    uart_print(line);
}

static void CmdTask(void *arg)
{
    (void)arg;
    uint8_t c;
    for (;;) {
        if (xQueueReceive(cmdQueue, &c, portMAX_DELAY) != pdTRUE) continue;
        switch (c) {
        case 'e':
            if (xEventGroupGetBits(sysEvents) & EV_OVERTEMP) {
                uart_print("# refused: protection latched, send 'c' first\r\n");
            } else if (caseBad >= CASE_LOST_N) {
                uart_print("# refused: no case temperature (A0), heating would be unprotected\r\n");
            } else {
                set_driver(true);
                uart_print("# driver ENABLED\r\n");
            }
            break;
        case 'd': set_driver(false); uart_print("# driver DISABLED\r\n"); break;
        case 'r': t0_ms = HAL_GetTick(); uart_print("# time reset\r\n"); break;
        case 'c':
            xEventGroupClearBits(sysEvents, EV_OVERTEMP);
            fan_link_inject(FAN_INJ_NONE);
            fan_link_clear_fault();
            divertReset = 1;
            uart_print("# demo fault off; latches cleared; divert event is released when the cooling works again\r\n");
            break;
        case 'x': case 'v':
            fanAuto = 1;                                  /* the fault must work in every mode; 'c' then leaves AUTO */
            fan_link_inject(c == 'x' ? FAN_INJ_CUT : FAN_INJ_SILENT);
            uart_print(c == 'x' ? "# DEMO FAULT: fan power cut ('c' = end)\r\n"
                                : "# DEMO FAULT: N4 not answering, fan stopped ('c' = end)\r\n");
            break;
        case 'k': xTaskNotify(twinTaskHandle, NOTIFY_RESET, eSetBits); break;
        case 's': print_status(); break;
        case '0': case '1': case '2':
            fanMode = (uint8_t)(c - '0');
            fanAuto = 0;
            uart_print(c == '0' ? "# fan MANUAL off\r\n" : c == '1' ? "# fan MANUAL 50%\r\n"
                                                                     : "# fan MANUAL 100%\r\n");
            break;
        case 'a': fanAuto = 1; uart_print("# fan AUTO: on at 35 C, off below 32 C (case), twin picks 50/100%\r\n"); break;
        default: break;
        }
    }
}

static void LogTask(void *arg)
{
    (void)arg;
    logrec_t r;
    char line[240], hd[16];

    uart_print("# N3_TMU thermal twin ready. e=heat on d=off r=reset time c=clear/reset k=reset twin s=status a=auto fan 0/1/2=manual fan x/v=demo fault\r\n");
    uart_print(ds18b20_present() ? "# DS18B20 present: yes\r\n" : "# DS18B20 present: NO - check D4(PB5) wiring\r\n");
    snprintf(line, sizeof line, "# free heap after start: %u bytes\r\n", (unsigned)xPortGetFreeHeapSize());
    uart_print(line);
    uart_print("t_s,T_case,T_case2,T_amb,I_A,drv_on,adc_case,Tw_est,Tc_est,R_ca,R_ca_sd,P_W,fan,"
               "Tc10_off,Tc10_50,Tc10_100,Tss_off,Tss_50,Tss_100,fan_rec,health,rej,R_ca_now,fan_rpm,fan_state,sev,event\r\n");

    for (;;) {
        if (xQueueReceive(logQueue, &r, portMAX_DELAY) != pdTRUE) continue;
        size_t n;
        fmt_f(hd, sizeof hd, r.s.t_ms / 1000.0f, 1);
        n = (size_t)snprintf(line, sizeof line, "%s", hd);
        n = add_f(line, n, sizeof line, r.s.t_case, 2);
        n += (size_t)snprintf(line + n, sizeof line - n, ",nan");
        n = add_f(line, n, sizeof line, r.s.t_amb, 2);
        n += (size_t)snprintf(line + n, sizeof line - n, ",nan,%u,%u", r.s.drv_on, r.s.adc_case);
        if (r.tw.valid) {
            n = add_f(line, n, sizeof line, r.tw.t_w, 2);
            n = add_f(line, n, sizeof line, r.tw.t_c, 2);
            n = add_f(line, n, sizeof line, r.tw.r_ca, 3);
            n = add_f(line, n, sizeof line, r.tw.r_ca_sigma, 3);
            n = add_f(line, n, sizeof line, r.p_w, 2);
            n += (size_t)snprintf(line + n, sizeof line - n, ",%u", r.fan);
            for (int m = 0; m < TWIN_FAN_MODES; m++) n = add_f(line, n, sizeof line, r.tw.tc_pred[m], 2);
            for (int m = 0; m < TWIN_FAN_MODES; m++) n = add_f(line, n, sizeof line, r.tw.tc_ss[m], 2);
            n += (size_t)snprintf(line + n, sizeof line - n, ",%u,%u,%u",
                                  r.want, r.tw.health, r.tw.meas_rejected);
            n = add_f(line, n, sizeof line, r.tw.r_ca_now, 3);
        } else {
            n += (size_t)snprintf(line + n, sizeof line - n,
                                  ",nan,nan,nan,nan,nan,%u,nan,nan,nan,nan,nan,nan,%u,nan,0,nan", r.fan, r.want);
        }
        if (r.n4_ok) n += (size_t)snprintf(line + n, sizeof line - n, ",%u,%u", r.rpm, r.n4_state);
        else         n += (size_t)snprintf(line + n, sizeof line - n, ",nan,nan");
        if (n < sizeof line) n += (size_t)snprintf(line + n, sizeof line - n, ",%u,%lu", r.sev, (unsigned long)r.event);
        if (n > sizeof line - 3) n = sizeof line - 3;
        line[n++] = '\r'; line[n++] = '\n'; line[n] = 0;
        uart_print(line);
    }
}

/* ---------------- init ---------------- */
void App_CreateTasks(void)
{
    delay_us_init();
    HAL_ADCEx_Calibration_Start(&hadc1);
    t0_ms = HAL_GetTick();

    sampleQueue = xQueueCreate(4, sizeof(sample_t));
    logQueue    = xQueueCreate(3, sizeof(logrec_t));
    cmdQueue    = xQueueCreate(8, sizeof(uint8_t));
    uartMutex   = xSemaphoreCreateMutex();
    twinMutex   = xSemaphoreCreateMutex();
    btnSem      = xSemaphoreCreateBinary();
    sysEvents   = xEventGroupCreate();
    configASSERT(sampleQueue && logQueue && cmdQueue && uartMutex && twinMutex && btnSem && sysEvents);

    set_driver(false);                                    /* start safe: motor current off */
    fan_link_init();                                      /* USART1 PA9/PA10 link to N4 */
    gw_link_init(boot_entropy());                         /* USART3 PB10/PB11 link to N1 */

    button_init();                                        /* after btnSem exists */

    /* UART RX interrupt: priority must be numerically >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5) */
    HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);

    BaseType_t ok = pdPASS;
    ok &= xTaskCreate(SensorTask, "sensor", 256, NULL, 3, NULL);
    ok &= xTaskCreate(TwinTask,   "twin",   384, NULL, 2, &twinTaskHandle);
    ok &= xTaskCreate(CmdTask,    "cmd",    384, NULL, 2, NULL);   /* snprintf in print_status needs room */
    ok &= xTaskCreate(LogTask,    "log",    384, NULL, 1, NULL);
    ok &= xTaskCreate(ButtonTask, "button", 128, NULL, 2, NULL);
    configASSERT(ok == pdPASS);
}
