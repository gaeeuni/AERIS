# AERIS - Zybo Z7-20

MSFS 영상(640x360, UDP)을 받아 활주로를 인식하고, 결과를 N2에 UART로 보냅니다.
Uno 계기 패널(SPI)과 HDMI 조종석 화면(GCDU/PFD)도 담당합니다.

## 구성

| 폴더 | 내용 |
|---|---|
| `sw/` | PS 펌웨어 (FreeRTOS + lwIP) |
| `hw/` | 블록 디자인, RTL, 핀 제약, `system_wrapper.xsa` (비트스트림 포함) |
| `hls/` | CNN 가속기 (Vitis HLS), 가중치, 시험 이미지 |
| `scripts/` | 플랫폼 생성, 보드에 올리기 (xsct) |
| `sim/` | 활주로 검출 RTL 시뮬레이션 |
| `tools/` | 영상 송신, 로그 보기, 글꼴 생성 (PC용) |
| `docs/` | 인터페이스 문서 |

## 빌드와 실행

Vivado / Vitis 2023.1 기준입니다. `XILINX_VITIS`를 Vitis 설치 폴더로 설정하세요.

```bash
xsct scripts/create_platform.tcl   # 최초 1회
bash sw/build.sh
xsct scripts/run.tcl               # 보드 전원 켠 상태, JTAG 연결
```

하드웨어를 고쳤을 때만 다시 만듭니다. (Digilent Zybo Z7-20 보드 파일 필요)

```bash
(cd hls && vitis_hls -f build_hls.tcl)
(cd hw && vivado -mode batch -source build_bitstream.tcl)
```

> 위 스크립트들은 원래 작업 폴더의 절차를 옮긴 것으로, **이 폴더 구성에서는 아직 실행 검증을 하지 않았습니다.**

## 연결

| 상대 | Zybo 핀 |
|---|---|
| PC | 이더넷. PC `192.168.50.1`, Zybo `192.168.50.2`, UDP 5005 |
| N2 | Pmod JC1 = TX, JC2 = RX, GND 공통 (UART 230400 8N1) |
| Uno | Pmod JE1 = CS, JE2 = SCK, JE3 = MOSI, JE4 = MISO, GND 공통 |
| 모니터 | HDMI TX |
| 로그 | USB 시리얼 115200 |

**주의:** Uno는 5V입니다. MISO(Uno D12 → JE4)는 반드시 분압해서 연결하세요 (직렬 1kΩ, GND로 2kΩ). 5V를 Zybo 핀에 직접 연결하면 안 됩니다. 배선은 전원을 끄고 하세요.

## CNN

**V3.** 입력 160x96 (원본의 y 144~336), 출력은 검출 여부, 신뢰도, 횡편차, 기울기(±75°)입니다.
구조는 3x3 stride-2 합성곱 4층, 세로 평균(6 → 3), FC 960 → 3입니다.

- `cnn_weights.h`의 `CONVn_SHIFT`는 가중치와 한 쌍입니다. 학습 후 내보낼 때 층별 활성값 크기를 반영해 시프트와 bias를 정해야 합니다. (시프트 7 고정으로 내보내면 동작하지 않습니다.)
- 확인한 범위: HLS C 시뮬레이션이 `cnn_ref.py`와 일치, 비트스트림 타이밍 통과. **보드 실기 확인은 아직 하지 않았습니다.**
