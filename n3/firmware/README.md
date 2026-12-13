# N3 (TMU) 펌웨어 - 온도 측정, 디지털 트윈, 고장 판단

NUCLEO-F103RB, FreeRTOS. STM32CubeIDE 프로젝트 이름은 `N3_TMU`입니다. 직접 작성한 코드는 `Core/Src`의 아래 파일이고, 나머지는 CubeMX가 만든 코드입니다.

| 파일 | 내용 |
|---|---|
| `app.c` | 태스크, 센서 읽기, 명령, 보호, 고장 버튼, CSV 출력 |
| `twin.c` | 열 디지털 트윈 ([모델 설명](../docs/TWIN_MODEL.md)) |
| `therm_health.c` | 회항 요청 판단, 비행 쪽 메시지 만들기와 해석 ([규격](../docs/ICD_THERM_HEALTH.md)) |
| `gw_link.c` | N1과 통신 (USART3) |
| `fan_proto.c`, `fan_link.c` | N4와 통신 (USART1), 팬 켜는 온도 ([규격](../docs/ICD_N3_N4.md)) |
| `ds18b20.c` | 주변 온도 센서 (1-Wire) |

`twin.c`, `therm_health.c`, `fan_proto.c`는 RTOS와 HAL을 쓰지 않아 PC에서도 시험할 수 있습니다 (`../test/run.sh`).

## 배선
| 연결 | 핀 |
|---|---|
| KY-013 케이스 온도: S / 가운데 / - | A0 (PA0) / 3V3 / GND |
| DS18B20 주변 온도: S / 가운데 / - | D4 (PB5) / 3V3 / GND |
| TB6600 ENA+ / ENA- | D7 (PA8) / GND |
| 고장 버튼 (내부 풀업, 저항 필요 없음) | D9 (PC7) / GND |
| N4: TX / RX | D8 (PA9) / D2 (PA10) |
| N1: TX / RX | PB10 / PB11 |
| PC | ST-Link USB (USART2, 115200) |

TB6600: PUL과 DIR은 연결하지 않습니다(정지 상태로 전류만 흘려 가열). 스위치는 SW1 OFF, SW2 ON, SW3 OFF, SW4 ON, SW5 OFF, SW6 ON (1.0 A 설정). 12 V에서 약 0.25 A를 쓰고, 이 중 모터 발열은 약 1.9 W입니다.

## 명령
PC 그래프 창의 키 또는 시리얼로 한 글자씩 보냅니다.

| 키 | 동작 |
|---|---|
| `e` / `d` | 가열 켜기 / 끄기. 케이스 센서가 없으면 켜지지 않음 |
| `a` / `0` `1` `2` | 팬 자동 / 수동 0, 50, 100 % |
| `x` | 시험 고장: 팬 정지 (D9 버튼과 같음) |
| `v` | 시험 고장: N4 무응답 + 팬 정지 |
| `c` | 시험 고장 끝내기, 과열과 팬 고장 해제 |
| `s` | 트윈, N4, N1 상태 출력 |
| `k` / `r` | 트윈 초기화 / 시간 0으로 |

버튼을 `v`로 바꾸려면 `app.c`의 `BTN_FAULT_CMD`를 고칩니다.

## 팬 제어
- 자동(기본값): 케이스 온도 35 °C 이상에서 켜고 32 °C 아래에서 끕니다. 50 %와 100 % 중 무엇을 쓸지는 트윈이 정합니다.
- 자동일 때 트윈 값이 무효이면 팬을 100 %로 돌립니다.
- **수동에서는 보호가 작동해도 팬이 고른 세기를 유지합니다.** 가열할 때는 자동으로 두세요.

## 보호
- 케이스 80 °C 또는 추정 권선 95 °C 이상이면 가열을 끄고, 팬이 자동이면 100 %로 돌립니다.
- 케이스 센서가 5초 동안 이상해도 같습니다.
- N4와 끊기면 R_ca 학습을 멈춥니다. N4가 팬을 100 %로 돌리기 때문입니다.

## 태스크
| 태스크 | 우선순위 | 하는 일 |
|---|---|---|
| SensorTask | 3 | 1초마다 센서 읽기 (`vTaskDelayUntil`), 과열 차단 |
| TwinTask | 2 | 트윈 계산, 예측, 보호, 회항 요청 판단 |
| CmdTask | 2 | 명령 처리 |
| ButtonTask | 2 | 고장 버튼 확인 (떨림 제거) |
| FanLinkTask | 2 | N4와 통신 |
| GwTask | 2 | N1에 10 Hz 전송, ACK 처리 |
| LogTask | 1 | CSV 출력 |

```
센서 → SensorTask ─sampleQueue→ TwinTask ─logQueue→ LogTask → PC
PC 키 → UART ISR ─cmdQueue→ CmdTask ─task notification→ TwinTask (초기화)
버튼 → EXTI ISR ─binary semaphore→ ButtonTask ─cmdQueue→ CmdTask
N4, N1 → UART ISR ─stream buffer→ FanLinkTask, GwTask
```
공유 값은 뮤텍스로, 1-Wire의 µs 타이밍은 critical section으로 보호합니다.

## CSV 출력 (1초 간격)
`t_s,T_case,T_case2,T_amb,I_A,drv_on,adc_case,Tw_est,Tc_est,R_ca,R_ca_sd,P_W,fan,Tc10_off,Tc10_50,Tc10_100,Tss_off,Tss_50,Tss_100,fan_rec,health,rej,R_ca_now,fan_rpm,fan_state,sev,event`

| 열 | 뜻 |
|---|---|
| `T_case`, `T_amb` | 센서로 잰 케이스, 주변 온도 (`T_case2`, `I_A`는 쓰지 않음) |
| `Tw_est`, `Tc_est` | 트윈의 권선, 케이스 온도 |
| `R_ca`, `R_ca_sd` | 추정한 냉각 열저항과 표준편차 (팬 꺼짐 기준) |
| `R_ca_now` | 지금 실제로 작용하는 열저항 |
| `fan`, `fan_rec` | 실제 팬 세기, 요청한 팬 세기 (0 꺼짐, 1 50 %, 2 100 %) |
| `Tc10_*`, `Tss_*` | 팬 세기별 10분 뒤 온도, 최종 온도 |
| `health` | 0 정상, 1 주의, 2 위험 |
| `fan_rpm`, `fan_state` | N4가 보낸 회전수, 상태 (0 INIT, 1 NORMAL, 2 DEGRADED, 3 FAULT, 응답 없으면 nan) |
| `sev`, `event` | 비행 쪽에 보낸 심각도, 이벤트 ID |

`data/`의 기록에는 앞에 `pc_time`과 `t_rel_s`가 더 있습니다. 이전 펌웨어의 기록에는 뒤쪽 열이 없습니다 (12-06은 `rej`까지, 12-12 14:31은 `fan_state`까지).
