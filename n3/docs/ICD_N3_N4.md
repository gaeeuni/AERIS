# N3 (TMU) ↔ N4 (CMU) 통신 규격

코드: N3 `firmware/Core/Src/fan_proto.c`, `fan_link.c` · N4 [`n4/firmware/Core/Src/fan_app.c`](../../n4/firmware/Core/Src/fan_app.c)

## 배선
| N3 | N4 | |
|---|---|---|
| D8 (PA9, TX) | D2 (PA10, RX) | USART1, 115200 8N1, 3.3 V |
| D2 (PA10, RX) | D8 (PA9, TX) | |
| GND | GND | 필수 |

## 프레임
`A5 5A | LEN | TYPE | PAYLOAD[LEN] | CRC16`
- 여러 바이트 값은 리틀 엔디언입니다.
- CRC-16/CCITT-FALSE (0x1021, 초기값 0xFFFF), 범위는 LEN부터 PAYLOAD까지. CRC("123456789") = 0x29B1

### 0x21 팬 요청 (N3 → N4), LEN 4, 10 Hz
| 위치 | 필드 | 뜻 |
|---|---|---|
| 0 | u8 duty | 0~100 %. N3는 0, 50, 100만 보냄 |
| 1 | u8 flags | bit0 고장 래치 해제, bit1 시연용 팬 정지 (켜져 있는 동안 릴레이를 끔) |
| 2 | u8 seq | 매 프레임 +1 |
| 3 | u8 temp | 케이스 온도 × 2 (0.5 °C 단위), 0 = 모름. N4는 팬 LED 색에만 씀 |

예: duty 50 %, seq 1, 온도 모름 → `A5 5A 04 21 32 00 01 00 E4 58`

### 0x11 COOL_STATUS (N4 → N3), LEN 16, 10 Hz
| 위치 | 필드 | 뜻 |
|---|---|---|
| 0 | u32 boot | N4 부팅 ID |
| 4 | u8 state | 0 INIT, 1 NORMAL, 2 DEGRADED, 3 FAULT, 4 UNKNOWN |
| 5 | u16 reason | 0x01 정지, 0x02 회전수 낮음, 0x04 고장 주입, 0x08 펄스 잡음, 0x10 태스크 멈춤, 0x20 CRC 오류, 0x40 N3 끊김 |
| 7 | u16 valid | bit0 회전수, bit1 덕트 (항상 0), bit2 명령 |
| 9 | u16 rpm | 측정 회전수 |
| 11 | u16 duct | 0 (없음) |
| 13 | u16 command | 명령 듀티 × 100. 안전 모드나 N3 끊김이면 10000 (콘솔 수동 모드의 N3 끊김은 제외) |
| 15 | u8 flags | bit0 래치, bit1 고장 주입, bit2 안전 모드, bit3 N3 끊김, bit4 콘솔 수동 모드 |

## 끊김 처리
| 상황 | 동작 |
|---|---|
| N3 요청이 1초 동안 없음 (한 번 통신된 뒤) | N4가 팬을 100 %로 돌림. 요청이 다시 오면 자동 복귀. N4 콘솔 수동 모드에서는 고른 세기를 유지 |
| COOL_STATUS가 350 ms보다 오래됨 | N3는 "N4 응답 없음"으로 봄. 자동 모드면 팬이 꺼진 것으로 계산 (보수적) |
| 팬 정지 (0 rpm) | N4가 FAULT를 유지. N3의 `c`로 해제 |

트윈이 보는 팬 세기: 0 rpm이면 꺼짐, 명령이 75 % 이상이면 100 %, 그 밖에 돌고 있으면 50 %, DEGRADED면 한 단계 낮춤.

## 팀 공통 규격과 다른 점
팀 공통 규격은 COBS + 18바이트 헤더이고 COOL_STATUS 유형이 0x20입니다. 이 선은 두 보드만 쓰므로 N4 펌웨어의 간단한 프레임을 그대로 썼습니다. N3 → N1은 팀 공통 규격을 따릅니다 ([ICD_THERM_HEALTH.md](ICD_THERM_HEALTH.md)).
