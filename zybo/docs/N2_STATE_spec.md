> 통합본은 N2_interface_spec.md 를 사용하세요 (PANEL/MISSION 패킷 포함).
# N2 -> Zybo STATE packet (defined by the Zybo side, for the N2 owner to implement)

Link: UART 230400 8N1, N2 TX (PB11 per earlier wiring) -> Zybo Pmod JC2 (3.3 V). Rate: 20 Hz.
Everything little endian. Length 37 bytes. Send values from the simulator (MSFS) as is.

| Off | Size | Field | Type | Unit / scale |
|---|---|---|---|---|
| 0 | 1 | magic0 | u8 | 0xA5 |
| 1 | 1 | magic1 | u8 | 0xB2 |
| 2 | 1 | seq | u8 | +1 each packet (wraps) |
| 3 | 1 | flags | u8 | b0 GPS ok, b1 HIL active, b2 comm ok, b3 cooling fault (engine overheated and cooling fan not running), b4 cooling fan running |
| 4 | 2 | ias | u16 | knots x10 |
| 6 | 4 | alt | s32 | feet |
| 10 | 2 | heading | u16 | deg x10 (0..3599) |
| 12 | 2 | ground speed | u16 | knots x10 |
| 14 | 2 | vertical speed | s16 | ft/min |
| 16 | 4 | target altitude | s32 | feet |
| 20 | 2 | pitch | s16 | deg x10, + = nose up |
| 22 | 2 | roll | s16 | deg x10, + = right wing down |
| 24 | 2 | engine rpm | u16 | rpm |
| 26 | 2 | device temperature | s16 | degC x10 |
| 28 | 1 | autopilot state | u8 | 0 hidden, 1 standby, 2 armed, 3 engaged |
| 29 | 1 | lateral mode | u8 | 0 none, 1 HDG, 2 NAV, 3 LOC, 4 RWY |
| 30 | 1 | vertical mode | u8 | 0 none, 1 ALT HOLD, 2 V/S, 3 GS, 4 FLARE |
| 31 | 1 | extra mode (right side of the mode bar) | u8 | 0 none, 1 emergency return, 2 go-around |
| 32 | 1 | destination | u8 | 0 none, 1 alternate airport (emergency return), 2 destination (normal) |
| 33 | 1 | alert | u8 | 0 none, 1 thermal limit / cooling failure, 2 GPS lost, 3 N2 comm lost |
| 34 | 1 | flap position | u8 | degrees, 0..30 |
| 35 | 2 | checksum | u16 | sum of bytes 0..34 (mod 65536) |

Zybo shows "comm lost" if no valid packet arrives for 500 ms. Runway-detection values on the
panel come from the Zybo's own CNN, not from this packet.

Zybo -> N2 (already implemented): 16-byte runway packet, see `n2_link.h` (A5 5A ..., CNN result will be added).

## 열/냉각 고장 처리 (엔진 + 냉각팬)
- N2가 엔진 온도와 팬 상태를 보고 판단합니다. 온도는 offset 26 `temp_x10`(섭씨 x10, 예 481 = 48.1 C)으로 매 패킷 보냅니다.
- 온도가 계속 올라가는데 팬이 구동되지 않으면 N2가 flags b3(cooling fault)를 1로 보냅니다.
- Zybo는 b3 = 1을 받으면 계기판에 "냉각계통 고장", 하단 경고 "열 한계 도달 - 냉각계통 고장", 모드바 "비상 회항", 목적지 "대체 공항 / 비상 회항"을 자동 표시합니다(alert/extra/destination 바이트를 안 채워도 됨).
- 비상 회항 경로 자체(대체 공항 방향 등)는 N2/시뮬 쪽에서 결정합니다.
