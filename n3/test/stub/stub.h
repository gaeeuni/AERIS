/* stub.h - minimal fake HAL / FreeRTOS so the real fan_app.c (N4) compiles on a PC. See ../test_link.c. */
#ifndef STUB_H
#define STUB_H
#include <stdint.h>
#include <stddef.h>
#include <setjmp.h>
typedef long BaseType_t; typedef uint32_t TickType_t, EventBits_t;
typedef void *SemaphoreHandle_t, *QueueHandle_t, *EventGroupHandle_t, *TimerHandle_t, *TaskHandle_t;
typedef struct { uint32_t ARR, CCR1; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; int Channel; } TIM_HandleTypeDef;
typedef struct { int Instance; } UART_HandleTypeDef;
extern TIM_TypeDef tim1, tim4;
#define TIM4 (&tim4)
#define USART1 1
#define USART2 2
#define TIM_CHANNEL_1 0
#define HAL_TIM_ACTIVE_CHANNEL_1 1
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdMS_TO_TICKS(x) (x)
#define portMAX_DELAY 0xFFFFFFFFU
#define portYIELD_FROM_ISR(x) (void)(x)
#define tskIDLE_PRIORITY 0
#define configASSERT(x) do { if (!(x)) stub_assert(#x); } while (0)
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->Instance->ARR)
#define __HAL_TIM_SET_COMPARE(h, c, v) ((h)->Instance->CCR1 = (uint16_t)(v))   /* 16-bit register */
typedef struct { uint32_t VAL; } SysTick_T; extern SysTick_T *SysTick;
void stub_assert(const char *);
#define xSemaphoreCreateMutex() ((void *)1)
#define xSemaphoreTake(m, t) stub_take(m)
#define xSemaphoreGive(m) stub_give(m)
int stub_take(void *); int stub_give(void *);
QueueHandle_t xQueueCreate(int n, int size);
int xQueueSend(QueueHandle_t, const void *, TickType_t);
int xQueueReceive(QueueHandle_t, void *, TickType_t);      /* empty queue -> longjmp back to the test */
#define xQueueSendFromISR(q, p, w) xQueueSend(q, p, 0)
#define xEventGroupCreate() ((void *)1)
#define xEventGroupSetBits(e, b) (void)(b)
EventBits_t xEventGroupWaitBits(void *, EventBits_t, int, int, TickType_t);
#define xTimerCreate(n, p, r, i, cb) stub_timer(cb)
void *stub_timer(void (*)(void *)); int xTimerReset(void *, TickType_t);
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *, TickType_t);
int xTaskCreate(void (*)(void *), const char *, int, void *, int, TaskHandle_t *);
#define __HAL_UART_CLEAR_OREFLAG(h) (void)(h)
#define uxTaskGetStackHighWaterMark(h) 0
#define xPortGetFreeHeapSize() 0
int HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
#define HAL_UART_Receive_IT(h, p, n) (void)(h)
#define HAL_TIM_ReadCapturedValue(h, c) 0
#define HAL_TIM_PWM_Start(h, c) (void)(h)
#define HAL_TIM_IC_Start_IT(h, c) (void)(h)
#define HAL_GetUIDw0() 0x12345678U
#define HAL_GetUIDw1() 0x9ABCDEF0U
#define HAL_GetTick() 0U
typedef struct { int Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
extern int relay;                                           /* last level written to PB5 */
#define GPIOB 0
#define GPIO_PIN_5 5
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define GPIO_MODE_OUTPUT_PP 0
#define GPIO_SPEED_FREQ_LOW 0
#define __HAL_RCC_GPIOB_CLK_ENABLE() (void)0
#define HAL_GPIO_Init(p, g) (void)(g)
#define HAL_GPIO_WritePin(p, n, v) (relay = (v))
#endif
