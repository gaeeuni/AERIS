# AERIS - N3 (TMU): 열 디지털 트윈과 냉각 시스템

모터를 엔진 대신 가열하고, 온도를 재서 팬으로 식힙니다.
N3 보드에서 도는 **열 디지털 트윈**이 잴 수 없는 권선 온도를 추정하고 10분 뒤 온도를 예측합니다.
팬이 고장 나면 **10초 안에** 비행 쪽(N1 → N2 → Zybo)으로 회항 요청을 보냅니다.

![팬이 멈추면 10초 안에 회항 요청](docs/images/fast_divert.png)

## 전체 흐름

```mermaid
flowchart LR
    I["Icepak 열해석 (PC, 미리 계산)"] -->|모델 값| N3
    S["케이스, 주변 온도 센서"] --> N3["N3 (TMU)<br/>열 디지털 트윈, 고장 판단"]
    N3 -->|전류 켜기/끄기| M["모터 + TB6600<br/>(발열원)"]
    N3 <-->|팬 요청 / 회전수| N4["N4 (CMU)<br/>팬 제어와 감시"]
    N4 --> F["4핀 PWM 팬"]
    N3 -->|THERM_HEALTH| N1["N1 (SDU)"] --> N2["N2 (FCU)"] --> Z["Zybo<br/>조종석 화면"]
    N3 -->|USB 시리얼| PC["PC 그래프, 3D 화면"]
```

N1~N4는 모두 NUCLEO-F103RB 보드입니다. N3와 N4가 냉각을, N1, N2, Zybo가 비행을 맡습니다.
이 폴더에는 N3 펌웨어와 트윈 관련 PC 프로그램이 있고, 팬을 돌리는 N4는 [`n4/`](../n4/README.md)에 있습니다.

## 온도 스위치와 다른 점

| | 온도 스위치 | 이 시스템 |
|---|---|---|
| 권선(모터 속) 온도 | 모름 | 센서 없이 추정 |
| 앞으로의 온도 | 모름 | 팬 꺼짐 / 50 % / 100 %일 때의 10분 뒤 온도와 최종 온도 예측 |
| 팬 세기 | 켜기와 끄기 | 35 °C 아래로 유지되는 가장 약한 세기를 고름 |
| 냉각 성능 | 모름 | 열저항 R_ca를 운전 중에 계속 추정 |
| 팬 고장 | 모름 | 회전수로 확인해서 10초 안에 회항 요청 |

팬을 켜는 온도는 35 °C, 끄는 온도는 32 °C입니다. 시연용 값이며 실제 엔진의 한계가 아닙니다.

## 결과

| 항목 | 결과 |
|---|---|
| 팬 자동 제어 | 가열을 켠 채 35 °C 켜짐 → 32 °C 꺼짐 **4번 연속**, 잘못된 경보 0번 |
| 10분 예측의 평균 오차 (팬 꺼짐) | 모터 발열량 보정 전 4.1 °C → 보정 후 **1.1 °C** (보정에 쓰지 않은 시험) |
| 팬 정지 → 회항 요청 | 가열 중 **7초** (보드 기록), 가열 없이 시험 고장 3번 8.4~8.7초 |
| N3 → N1 통신 | 회항 이벤트 3번에 ACK 3번 (실제 배선) |

시험별 기록과 한계는 [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md)에 있습니다.

| 실시간 그래프 | 3D 온도 |
|---|---|
| ![팬 자동 제어 4회 반복](docs/images/fan_cycles.png) | ![3D 온도 화면](docs/images/viewer_3d.png) |

그래프의 빨간 점선은 팬이 없었을 때를 트윈이 계산한 값이고, 잰 값이 아닙니다.

## 구성

| 폴더 | 내용 |
|---|---|
| [`firmware/`](firmware/README.md) | N3 펌웨어: 센서, 트윈, 고장 판단, N1/N4 통신 (STM32CubeIDE 프로젝트) |
| `test/` | 보드 없이 PC에서 하는 시험 (N3와 N4의 실제 코드 사용) |
| `model/` | 트윈의 파이썬판과 파라미터 피팅 |
| `ansys/` | Icepak 열해석 자동화 스크립트와 결과 |
| [`viewer/`](viewer/README.md) | 3D 온도 화면 |
| `tools/` | 실시간 그래프, 보고서 그림, 통신 시험 도구 |
| `data/` | 가열 시험 기록 (CSV, 1초 간격) |
| `docs/` | 트윈 모델, 통신 규격, 열해석, 시험 기록 |
| [`../n4/`](../n4/README.md) | N4 펌웨어: 팬 PWM, 회전수 감시, 팬 LED |

문서: [트윈 모델](docs/TWIN_MODEL.md) · [회항 요청 규격 (N3 → N1)](docs/ICD_THERM_HEALTH.md) · [N3 ↔ N4 규격](docs/ICD_N3_N4.md) · [열해석](docs/ICEPAK.md) · [시험 기록](docs/EXPERIMENTS.md)

## 실행

**펌웨어** (STM32CubeIDE 1.19, NUCLEO-F103RB 2대)
1. *File → Import → Existing Projects into Workspace*에서 `n3/firmware`와 `n4/firmware`를 엽니다. 프로젝트 이름은 `N3_TMU`와 `Fan`입니다.
2. 빌드해서 각 보드에 올립니다. 한글이 들어간 경로에서는 빌드가 안 될 수 있으니 영문 경로에 두세요.

**PC 화면** (Python 3, `n3/` 폴더에서 실행)
```bash
pip install -r requirements.txt
python tools/serial_logger.py --3d                                                  # 보드 연결: 그래프 + 3D
python tools/serial_logger.py --3d --replay data/heat_20261213_000513.csv           # 보드 없이: 기록 재생
python viewer/twin_viewer.py --demo                                                 # 보드와 기록 없이: 3D 데모
```
N3 보드를 바꾸면 자동으로 찾지 못합니다. `tools/serial_logger.py`의 `N3_STLINK`를 새 보드 번호로 바꾸거나 `serial_logger.py COM3`처럼 포트를 직접 적으세요.

**시험** (보드 필요 없음, STM32CubeIDE의 컴파일러와 Python 사용, `n3/` 폴더에서 Git Bash로 실행)
```bash
sh test/run.sh                           # 두 보드의 실제 C 코드 + 팀 공통 규약(zybo/sw/src/a135.h)
python model/twin_ref.py --validate      # 트윈을 Icepak 결과와 비교
python tools/report_figures.py           # 시험 기록으로 그림과 오차 다시 계산
```

## 배선

| 연결 | N3 | 상대 |
|---|---|---|
| 케이스 온도 (KY-013) | A0 (PA0), 3V3, GND | 모터 윗면 |
| 주변 온도 (DS18B20) | D4 (PB5), 3V3, GND | 모터에서 떨어진 곳 |
| 가열 켜기/끄기 | D7 (PA8), GND | TB6600 ENA+, ENA- |
| 고장 버튼 | D9 (PC7) | 버튼 → GND |
| N4 통신 | D8 (PA9, TX), D2 (PA10, RX), GND | N4 D2, D8, GND |
| N1 통신 | PB10 (TX), PB11 (RX), GND | N1 PB11, PB10, GND |

팬과 릴레이 배선은 [N4 문서](../n4/README.md)에 있습니다.

**주의**
- 전원은 모터(12 V)와 팬(12 V)을 나눠 씁니다. GND는 모두 연결합니다.
- **N3가 꺼져 있을 때는 모터 전원을 켜지 마세요.** N3가 가열을 막지 못합니다.
- 팬 LED는 5 V입니다. 12 V를 연결하면 안 됩니다.

## 시연 방법
그래프 창을 클릭하고 키를 누릅니다. 한글 입력 상태에서도 됩니다.

| 키 | 동작 |
|---|---|
| `e` / `d` | 가열 켜기 / 끄기 |
| `x` 또는 N3의 고장 버튼 | 팬 고장: 팬이 실제로 멈추고 10초 안에 회항 요청 |
| `v` | N4 무응답 + 팬 정지: 10초 안에 회항 요청 |
| `c` | 고장 끝내기. 팬이 정상이면 3초 뒤 정상으로 복귀 |
| `a` / `0` `1` `2` | 팬 자동 / 팬 수동 (꺼짐, 50 %, 100 %) |

전체 키는 [펌웨어 문서](firmware/README.md)에 있습니다.

## FreeRTOS 사용 요소

| 요소 | N3 | N4 |
|---|---|---|
| Queue | 센서 → 트윈 → 기록, 명령 | 회전수, 수신 바이트, 팬 명령 |
| Mutex | UART 출력, 트윈 값, N1/N4 통신 값 | 공유 상태, 콘솔 출력 |
| Binary semaphore | 고장 버튼 ISR → 태스크 | LED DMA 완료 ISR → 태스크 |
| Stream buffer | N1, N4 UART 수신 | - |
| Task notification | 트윈 초기화 | - |
| Event group | 가열, 과열, 센서, 트윈 상태 | 태스크 생존 감시 |
| Software timer | - | N3 끊김 감시 (1초) |
| FromISR | UART 수신, 버튼 | 회전수, UART 수신, DMA |

Counting semaphore는 N3와 N4에 없습니다.

## 확인한 것과 남은 일
- **보드에서 확인:** 트윈, 팬 자동 제어, N3 ↔ N4 통신, 팬 정지 → 회항 요청, N3 → N1 전송과 ACK
- **PC 시험만 함:** N3 → N1 → N2 → Zybo 전달. `zybo/sw/src/a135.h`의 해석, 중계 함수로 확인했고, 버튼 뒤 10초 안에 심각도 3이 Zybo까지 도착합니다.
- **아직 확인하지 못함:** 실제 배선으로 N2와 Zybo까지 전달, 실제 회항, 교체한 N3 보드의 고장 버튼
- **비행 쪽과 맞춰야 할 점 1:** 팀 공통 헤더의 중계 함수 `a135_relay_rx`는 심각도 3을 받으면 그 뒤의 정상 메시지를 무시합니다. N1, N2가 이 함수를 쓰면 N3에서 `c`로 풀어도 N1, N2를 다시 켜기 전까지 비행 쪽에는 회항 요청이 남습니다.
- **비행 쪽과 맞춰야 할 점 2:** Zybo 화면의 "팬 고장"은 사유 bit4(시험 고장)만 봅니다. 실제 팬 고장은 bit1이므로 bit1도 봐야 표시됩니다 (`zybo/sw/src/gcdu.c`).
- **개선할 점:** 팬이 켜졌을 때와 꺼졌을 때의 R_ca를 따로 추정하기

## 출처
- N4 펌웨어는 팀원이 만든 팬 제어 코드가 바탕이고, 냉각 담당이 고치고 더한 내용은 [N4 문서](../n4/README.md)에 적었습니다.
- `firmware/Drivers`와 `Middlewares`는 STM32CubeMX가 생성한 ST, Arm, FreeRTOS 코드이며 각 폴더의 라이선스를 따릅니다.
