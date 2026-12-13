/*
 * fan_led.h  -  팬의 5 V ARGB(WS2812) LED 출력
 *   DATA : D12 (PA6, TIM3_CH1) -> 330 옴 -> 팬 DATA.   전원은 5 V (12 V 금지)
 *   TIM3 800 kHz PWM의 비교값을 DMA1 채널3(TIM3_UP)이 한 비트마다 바꿔서 파형을 만든다. CPU는 쓰지 않음.
 */
#ifndef FAN_LED_H
#define FAN_LED_H

#include <stdint.h>

#define LED_COUNT     30U   /* 팬 LED 수를 몰라 넉넉히 보냄. 남는 데이터는 버려짐 */
#define LED_MAX_SUM   64U   /* R+G+B 합 제한(255 기준): 30개여도 약 150 mA (개당 색마다 20 mA로 계산) */
#define LED_ARR       79U   /* 64 MHz / 80 = 800 kHz */
#define LED_T0        25U   /* 0 비트: High 0.39 us */
#define LED_T1        51U   /* 1 비트: High 0.80 us */
#define LED_BUF_LEN   (LED_COUNT * 24U + 4U)   /* 마지막 4칸은 0 = Low 유지 */

/* 모든 LED를 같은 색으로. WS2812는 G, R, B 순서, 높은 비트부터 */
static inline void ledEncode(uint8_t *buf, uint8_t r, uint8_t g, uint8_t b)
{
  uint32_t sum = (uint32_t)r + g + b;
  if (sum > LED_MAX_SUM) {                       /* 전류 제한: 색은 유지하고 밝기만 줄임 */
    r = (uint8_t)(r * LED_MAX_SUM / sum);
    g = (uint8_t)(g * LED_MAX_SUM / sum);
    b = (uint8_t)(b * LED_MAX_SUM / sum);
  }
  uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
  for (uint32_t i = 0; i < LED_COUNT * 24U; i++)
    buf[i] = (grb & (0x800000UL >> (i % 24U))) ? LED_T1 : LED_T0;
  for (uint32_t i = LED_COUNT * 24U; i < LED_BUF_LEN; i++) buf[i] = 0;
}

void FanLed_Init(void);                           /* 스케줄러 시작 전에 호출 */
int  FanLed_Show(uint8_t r, uint8_t g, uint8_t b); /* 태스크 하나에서만 호출. 0 = 이전 전송이 안 끝남 */

#endif /* FAN_LED_H */
