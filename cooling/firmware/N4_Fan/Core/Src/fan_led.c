/*
 * fan_led.c  -  WS2812 LED 드라이버 (fan_led.h 참고)
 *   Binary semaphore: 전송이 끝나면 DMA ISR이 준다(FromISR) -> 태스크는 그때까지 버퍼를 건드리지 않음
 */
#include "fan_led.h"
#include "main.h"
#include "FreeRTOS.h"
#include "semphr.h"

static uint8_t           ledBuf[LED_BUF_LEN];
static SemaphoreHandle_t semLedDone;

void FanLed_Init(void)
{
  semLedDone = xSemaphoreCreateBinary();
  configASSERT(semLedDone);
  xSemaphoreGive(semLedDone);                     /* 처음에는 보낼 수 있는 상태 */

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  TIM3->PSC   = 0;
  TIM3->ARR   = LED_ARR;
  TIM3->CCR1  = 0;                                /* 쉬는 동안 Low */
  TIM3->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;   /* PWM1, 다음 주기부터 적용 */
  TIM3->CCER  = TIM_CCER_CC1E;
  TIM3->EGR   = TIM_EGR_UG;
  TIM3->CR1   = TIM_CR1_CEN;

  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_6; g.Mode = GPIO_MODE_AF_PP; g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &g);

  DMA1_Channel3->CPAR = (uint32_t)&TIM3->CCR1;
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 5, 0); /* FromISR을 쓸 수 있는 우선순위 */
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
}

int FanLed_Show(uint8_t r, uint8_t g, uint8_t b)
{
  if (xSemaphoreTake(semLedDone, pdMS_TO_TICKS(10)) != pdTRUE) return 0;   /* 전송은 약 0.9 ms */
  ledEncode(ledBuf, r, g, b);
  DMA1_Channel3->CCR   = 0;
  DMA1->IFCR           = DMA_IFCR_CGIF3;
  DMA1_Channel3->CMAR  = (uint32_t)ledBuf;
  DMA1_Channel3->CNDTR = LED_BUF_LEN;
  DMA1_Channel3->CCR   = DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_DIR | DMA_CCR_PL_1   /* 8비트 -> 16비트 */
                       | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
  TIM3->DIER = TIM_DIER_UDE;
  return 1;
}

void DMA1_Channel3_IRQHandler(void)
{
  BaseType_t woken = pdFALSE;
  DMA1->IFCR         = DMA_IFCR_CGIF3;
  TIM3->DIER         = 0;
  DMA1_Channel3->CCR = 0;
  TIM3->CCR1         = 0;
  xSemaphoreGiveFromISR(semLedDone, &woken);
  portYIELD_FROM_ISR(woken);
}
