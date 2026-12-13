# Zybo <-> N2 통신 규격 (r136 / r135 wire, 통합본 제안)

기존 4종 패킷 유지, 확장 패킷은 아래 ICD 참조. r136은 Zybo 소스 수정만 포함하며 N1/N2 펌웨어 ID는 135 유지.

N2 담당자용. Zybo가 정한 형식이고, N2가 이 형식에 맞춰 구현합니다. 팀 ICD가 확정되면 거기에 맞춰 수정합니다.

## 물리 계층 (공통)
- UART **230400 baud, 8N1**, 3.3 V, 전이중
- Zybo JC1(V15) = TX -> N2 PB11(USART3 RX) / Zybo JC2(W15) = RX <- N2 PB10(USART3 TX) / GND 공통, 전원선은 연결하지 않음
- 모든 정수는 **리틀 엔디안**. 체크섬은 "체크섬 앞까지 바이트 합(하위 16비트)".
- 수신 방법(공통): 0xA5를 찾고, 다음 바이트(타입)로 패킷 종류와 길이를 정해 읽은 뒤 체크섬을 확인. 틀리면 버리고 다음 0xA5부터 다시 탐색. 한 선에 여러 종류가 섞여 있습니다.

| 방향 | sync | 이름 | 길이 | 주기 |
|---|---|---|---|---|
| Zybo -> N2 | `A5 5C` | RUNWAY (영상 CNN 결과) | 16 | 영상 프레임마다 (~10-60 Hz) |
| Zybo -> N2 | `A5 5D` | PANEL (Uno 제어패널 상태/버튼) | 10 | 20 Hz |
| N2 -> Zybo | `A5 B2` | STATE (비행/시스템 상태) | 37 | 20 Hz |
| N2 -> Zybo | `A5 B3` | MISSION (권한/단계/경고 + 버튼 승인) | 12 | 20 Hz (이벤트 응답은 가능한 빨리) |

---
## 1. Zybo -> N2 : RUNWAY (`A5 5C`, 16 바이트)

| 바이트 | 크기 | 이름 | 설명 |
|---|---|---|---|
| 0 | 1 | sync1 | 0xA5 |
| 1 | 1 | sync2 | 0x5C |
| 2 | 1 | seq | 패킷마다 +1 (0~255 순환), 손실 확인용 |
| 3 | 1 | flags | bit0: CNN이 활주로를 **감지함**, bit1: 기존 PL 직선 검출 유효 |
| 4 | 1 | conf_pct | CNN 신뢰도 0~100 % |
| 5 | 1 | reserved | 0 |
| 6-7 | s16 | lateral_q15 | 좌우 편차(거리). -32767..+32767 = -320..+320 픽셀 (px = 값 x 320 / 32767) |
| 8-9 | s16 | tilt_x100 | 활주로 기울기 (도 x 100) |
| 10-11 | s16 | pl_dev_x10 | 기존 PL 직선 검출 편차(픽셀 x 10), flags bit1=0이면 0 |
| 12-13 | u16 | frame_id | 영상 프레임 번호 |
| 14-15 | u16 | checksum | 바이트 0~13의 합 |

- `flags` bit0 = 0 이면 lateral/tilt/conf는 버립니다(미검출).
- **부호**: lateral_q15 > 0 = 활주로 중심이 영상 중앙(x=320)보다 **오른쪽** = 기체가 활주로보다 왼쪽(오른쪽으로 보정 필요). 학습 데이터 생성 코드와 같은 부호임을 확인함.
- 편차는 픽셀 단위입니다(미터 환산은 카메라 화각/고도가 정해지면 별도).

예: 감지, 신뢰도 87 %, +40 px, -1.25 도, pl_dev=+26, frame_id=300, seq=7
`A5 5C 07 03 57 00 00 10 83 FF 1A 00 2C 01 3B 03`

---
## 2. Zybo -> N2 : PANEL (`A5 5D`, 10 바이트) -- Uno 제어패널(버튼) 정보

Zybo가 SPI로 받은 Uno 제어패널의 상태를 N2로 그대로 전달합니다. 판단(권한/허용 여부)은 **N2**가 합니다.

| 바이트 | 크기 | 이름 | 설명 |
|---|---|---|---|
| 0 | 1 | sync1 | 0xA5 |
| 1 | 1 | sync2 | 0x5D |
| 2 | 1 | seq | 패킷마다 +1 |
| 3 | 1 | flags | bit0: Uno 링크 정상 (0이면 Uno 통신 끊김, 버튼 값은 무시) |
| 4 | 1 | btn | 현재 눌린 버튼 비트: b0 ARM, b1 ALIGN, b2 AUTO, b3 RTB, b4 PAGE |
| 5 | 1 | evt_seq | 버튼 **이벤트** 번호 (새 버튼 입력마다 Uno가 +1, 0 = 없음) |
| 6 | 1 | evt_id | 이벤트 종류: 0 없음, 1 ARM, 2 ALIGN, 3 AUTO, 4 RTB(긴급회항), 5 PAGE |
| 7 | 1 | page | Zybo가 Uno로 내보내는 현재 페이지 번호 (0~3) |
| 8-9 | u16 | checksum | 바이트 0~7의 합 |

- 같은 `evt_seq`가 20 Hz로 반복해서 옵니다. **N2는 세션에 결합된 59 패킷의 evt_seq가 바뀔 때 한 번만** 처리하고, 승인/거부는 MISSION의 `ack`/`result`로 돌려줍니다.
- Uno 화면 LED 규칙(참고): 전체 꺼짐 = 링크 정상 + 대기, 빨강 깜빡임 = 링크 끊김.

---
## 3. N2 -> Zybo : STATE (`A5 B2`, 37 바이트) -- 계기판 표시용

시뮬레이터 값을 그대로 보내면 됩니다.

| 오프셋 | 크기 | 필드 | 타입 | 단위 / 스케일 |
|---|---|---|---|---|
| 0 | 1 | magic0 | u8 | 0xA5 |
| 1 | 1 | magic1 | u8 | 0xB2 |
| 2 | 1 | seq | u8 | 패킷마다 +1 |
| 3 | 1 | flags | u8 | b0 GPS ok, b1 HIL active, b2 통신 ok, **b3 냉각 고장**(엔진 온도 상승 + 냉각팬 미구동), b4 냉각팬 구동 중(미사용), **b7 temp_valid** |
| 4 | 2 | ias | u16 | knots x10 |
| 6 | 4 | alt | s32 | feet |
| 10 | 2 | heading | u16 | true heading deg x10 (0..3599) |
| 12 | 2 | ground speed | u16 | knots x10 |
| 14 | 2 | vertical speed | s16 | ft/min |
| 16 | 4 | target altitude | s32 | feet |
| 20 | 2 | pitch | s16 | deg x10, + = 기수 상승 |
| 22 | 2 | roll | s16 | deg x10, + = 오른쪽 날개 아래 |
| 24 | 2 | engine rpm | u16 | rpm |
| 26 | 2 | **장치 온도** | s16 | 섭씨 x10 (예 481 = 48.1 C) |
| 28 | 1 | autopilot state | u8 | 0 숨김, 1 대기, 2 준비, 3 작동 |
| 29 | 1 | lateral mode | u8 | 0 없음, 1 HDG, 2 NAV, 3 LOC, 4 RWY |
| 30 | 1 | vertical mode | u8 | 0 없음, 1 ALT HOLD, 2 V/S, 3 GS, 4 FLARE |
| 31 | 1 | extra mode | u8 | 0 없음, 1 비상 회항, 2 복행 |
| 32 | 1 | destination | u8 | 0 없음, 1 대체 공항(비상 회항), 2 목적지(정상) |
| 33 | 1 | alert | u8 | 0 없음, 1 열 한계/냉각계통 고장, 2 GPS 상실, 3 N2 통신 두절 |
| 34 | 1 | flap | u8 | 플랩 각도 0..30 도 |
| 35 | 2 | checksum | u16 | 바이트 0~34의 합 |

- **냉각 고장 처리**: 엔진 온도가 올라가는데 냉각팬이 동작하지 않으면 N2가 flags b3 = 1로 보냅니다. Zybo는 b3만 받아도 계기판에 "냉각계통 고장", 하단 경고 "열 한계 도달 - 냉각계통 고장", "비상 회항", 목적지 "대체 공항"을 자동 표시합니다(alert/extra/destination을 안 채워도 됨). 온도는 매 패킷 `temp`(오프셋 26)로 보냅니다. b7=0 또는 -32768이면 표시하지 않고 `--.- C`로 표시합니다. 냉각 고장만으로 실제 회항/자동비행을 표시하지 않습니다. N3 severity 3만 고장 플래그를 설정합니다.
- 500 ms 동안 유효한 STATE가 안 오면 Zybo가 "N2 통신 두절"을 표시합니다.
- 속도 마커(Vr 55, Vx 62, Vy 74, Vg 68, PAT 82, FIN 65 kt)는 Zybo에 고정되어 있어 보낼 필요 없음.
- 활주로 영상 값은 STATE가 아니라 Zybo 자체 CNN(1번 RUNWAY)에서 옵니다.

---
## 4. N2 -> Zybo : MISSION (`A5 B3`, 12 바이트) -- 제어패널(Uno) 표시/버튼 응답

N2가 판단한 임무 상태입니다. Zybo는 이 값을 그대로 Uno에 전달해 LED/표시를 바꿉니다.

| 바이트 | 크기 | 이름 | 설명 |
|---|---|---|---|
| 0 | 1 | sync1 | 0xA5 |
| 1 | 1 | sync2 | 0xB3 |
| 2 | 1 | seq | 패킷마다 +1 |
| 3 | 1 | auth | 권한 상태: 0 INHIBIT, 1 STANDBY, 2 READY, 3 ACTIVE |
| 4 | 1 | phase | 임무 단계 0~7 (7 = 긴급회항/우회) |
| 5 | 1 | alert | 0 NORMAL, 1 CAUTION, 2 WARNING |
| 6 | 1 | therm | 열 상태 코드 (Uno 스케치 정의, 4 = UNKNOWN) |
| 7 | 1 | page | Uno 표시 페이지 0~3 |
| 8 | 1 | ack | 응답하는 버튼 이벤트 번호 (PANEL의 evt_seq 값) |
| 9 | 1 | result | ack한 이벤트 결과: 0 없음, 1 ACCEPT, 2 REJECT |
| 10-11 | u16 | checksum | 바이트 0~9의 합 |

- N2가 이벤트(예: AUTO)를 보고 허용하면 `ack = evt_seq`, `result = 1`, 상태(`auth` 등)를 바꿔서 보냅니다. 거부면 `result = 2`.
- 150 ms 동안 유효한 MISSION이 안 오면 INHIBIT/WARNING/UNKNOWN으로 표시합니다. 로컬 판단 및 임시 승인 금지.
- 열 상태(`therm`)와 냉각 고장의 관계는 팀 정의에 따릅니다.

---
## 아직 정해지지 않은 것
- 팀 ICD의 `MISSION_REF` 형식과 위 패킷의 관계
- 편차의 미터 환산, `phase`/`therm` 값의 의미 상세 (Uno 스케치 정의 확인 필요)
- 선로 위 실제 송수신 확인은 N2 구현 후 함께 시험


## r135/r136 확장 패킷 및 최종 적용 규칙

| 방향 | 타입 | 길이 | 기능 |
|---|---|---:|---|
| N2 → Zybo | B4 | 45 | Thermal envelope |
| Zybo → N2 | 5E | 35 | Thermal ACK |
| N2 → Zybo | B5 | 18 | Diagnostic preview |
| Zybo → N2 | 5F | 16 | Diagnostic entry proposal |
| N2 → Zybo | B6 | 16 | Session challenge |
| Zybo → N2 | 59 | 24 | Session-bound panel |

아래 ICD가 기존 설명과 충돌할 경우 ICD 우선. Node ID 및 L6 wrapping 양팀 합의 필요.

# r136 audit repair ICD — r135 wire protocol, simulator-only

Legacy r132 PC and L3 observation frames remain R74 COBS/CRC. PC HELLO/ROLE kind 40/41 now revision 135 on both Nucleo boards. STATUS capability 0x1350, slot 11 USART3 errors (previous timing slot repurposed). Kind 42 starts observation stream only; kind 61 on FCU explicitly allows the original pattern transport, but cannot arm without the physical L6 challenge and panel. Kind 60 is a read-only result, 12 little-endian u32 words: source, fault, mode (0 idle/1 pattern/2 straight), preview_active, captured true heading x10, on_simulated_runway, filtered px x10 (signed), thermal severity, original N3 boot, original N3 event, divert_preview, entry (0 none/1 downwind/2 left base/3 final). Kind 45 original r134 ordered command batch is produced only in physical-panel-activated original live pattern. No PC mock grant type 54 is supported. Host validates revision, token, source, sequence, mask and original range/envelope before any dispatch. Shadow mode never maps or dispatches simulator events.

L4 N3->N1 and L3 thermal N1->N2 use exact team COBS(header 18 + payload + CRC16)+00, header source/dest 4->2->3, flags and 21-byte payload unchanged except age saturated after local residence. L3 multiplex is safe by COBS decoded version/magic, with CRC checked independently. ACK kind 0x02, payload length 11, original node=4, original boot/event retained; ACK means transport receipt, not approval. Forward at 10 Hz or on changed event; first + up to 3 retries at 50 ms if ACK absent. 350 ms transport silence -> validity zero, UNKNOWN unless last severity=3 (retained). N3 evaluation age and transport freshness are separate. No fan-running status inferred from N4 health alone. Unknown temperature sentinel signed -32768, display using valid bit. Header HELLO from N3 may be ignored as allowed by team docs.

L6 physical Zybo UART 230400, fixed-length A5 frames, LE. Existing 5C RUNWAY 16 bytes, 5D PANEL 10, B2 STATE 37, B3 MISSION 12 unchanged wire layouts. 5D sent for compatibility but ignored as authority in r135. Additions:

- B4: 45 bytes, A5 B4 + complete raw 41-byte thermal header/payload/inner CRC + outer u16 sum. N2 src=3, proposed Zybo node=1. 5E: 35 bytes, A5 5E + raw 31-byte thermal ACK + outer sum, src=1 dst=3. CRC16-CCITT-FALSE inner plus existing byte-sum outer. No COBS mixed on L6, no unframed bytes. The cooling team specified re-header and CRC; the L6 envelope is a new fusion decision requiring both teams' acceptance.
- B5: 18 bytes: magic 0..1; seq 2; flags 3 b0 valid/b1 airborne/b2 on simulated runway/b3 scenario active (preview or live)/b4 straight/b5 diversion preview; x signed m at 4, y signed m at 8 in inherited r102 local simulator footprint (x right/y along from approach end), captured true heading x10 at 12, signed filtered pixel deviation x10 at 14, checksum at 16. No route/control contained. Candidate points local synthetic labels, not flight/navigation data; nearest by distance only and not checked for feasibility.
- 5F: 16 bytes: magic 0..1; seq 2; entry 3; N3 boot u32 at 4; N3 event u32 at 8; reserved 12..13 zero; sum at 14. Zybo sends only for active straight preview, matching severity 3, fresh state. FCU matches original event; no actuator effect. Repeated event same identity keeps selected candidate; no repeated mission restart.
- B6: 16 bytes: magic, seq, flags (bit0 observations valid, bit1 original live pattern transport selected), host session token at 4, challenge u32 at 8, CRC16 at 12 over 0..11, sum at 14 over 0..13. N2 periodically advertises challenge. 59: 24 bytes: same first 8 fields as PANEL except type 59, token at 8, challenge echo at 12, monotonically increasing Zybo TX counter u32 at 16, CRC at 20 over 0..19, sum at 22. FCU accepts only current session, monotonic counter, one of last three challenges younger than 150 ms, fresh valid panel link. Legacy PANEL cannot arm. Session binding/freshness is not cryptographic authentication. First event after reconnect ignored. No local Zybo fallback. Active authority loss latches fault until restart.

STATE uses true heading (legacy heading field unspecified true vs magnetic); pitch/roll converted from inherited SDK sign to cockpit positive pitch-up/right-wing-down. STATE flags bit7 is new temp_valid; b3 reflects N3 severity 3, not independently diagnosed by N2. Temperature scale 0.1 C. STATE bit1 indicates live HIL observation transport, not actuator authority. MISSION auth reports actual permission, not preview readiness; preview ack accepts/rejects the requested preview event. B5 flag bit3 is separate preview/activity indicator. Target altitude 1500 is a scenario reference, not evidence of altitude tracking.

FreeRTOS: N1/N2 use single UART TX owner worker and interrupt RX rings; bounded parser/ring, no concurrent byte interleaving. Current overlay uses bounded blocking HAL TX inherited style; real target timing must be measured with new L3/L6 traffic. At 230400 baud, 8N1 theoretical 23040 bytes/s each direction; 4*~120-byte obs at 20 Hz ~9600 B/s L3 and thermal ~430 B/s plus retries. L6 20 Hz STATE/MISSION/B5/B6 ~1660 B/s, B4 ~450 B/s, 5C up to ~960 B/s, 5D+59 ~680 B/s plus event proposal/ACK. This is wire budget only, not latency proof. All embedded additions in C, existing Windows SDK host in C++17, Python for tests only.

## r136 implementation-only changes (no wire revision bump)

`n2_state_print(void)` restored. STATE b7 and signed sentinel must both be checked; -32768 never a valid temperature. STATE display expires at 500 ms, MISSION/B5 display at 150 ms. Invalid observation flags suppress instrument values, independently of temperature validity. Fresh B5 preview cannot imply active flight authority. See GCDU_INTEGRATION.md.

Zybo TX uses XTime hardware timer, 4000 us packet-wide FIFO wait budget and 10 ms mutex request (one tick on the 100 Hz BSP). Scheduler preemption can extend observed elapsed time; this is not a hard real-time bound. A failed partial frame is not accepted as valid by checksum; subsequent packets re-establish framing. Monitor lock drops, FIFO timeouts, max hold duration and RUNWAY drops. No stale or failed SPI event is replayed locally.

MISSION stale -> INHIBIT/WARNING/UNKNOWN, no local fallback. Panel freshness remains 150 ms, bad SPI streak >=3 sends link invalid, no freshness refresh from corrupt frames. At 45–50% independent per-frame error rate, a particular three-frame window fails with probability 9.1–12.5%; overlapping windows and correlated errors can cause repeated loss. The target remains <1% measured SPI errors, zero 150 ms gaps during qualification. Physical LED distinction requires Uno source/team changes, not a relaxed authority check.

Node ID 1 and nested B4/5E raw thermal framing are retained pending both teams' explicit agreement. r136 does not claim acceptance by either team.
