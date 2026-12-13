# 3D 온도 화면

N3의 트윈 값과 Icepak에서 미리 구한 온도 분포를 합쳐 모터 전체의 온도를 3D로 보여 줍니다.

![3D 온도 화면](../docs/images/viewer_3d.png)

## 실행
`cooling/` 폴더에서 실행합니다.
```bash
python tools/serial_logger.py --3d                                              # 그래프와 함께, N3 실시간
python viewer/twin_viewer.py --replay data/heat_20261213_000513.csv --speed 10  # 기록 재생
python viewer/twin_viewer.py --demo                                             # 보드와 기록 없이
python viewer/twin_viewer.py --replay data/heat_20261213_000513.csv --offscreen --shots 100,900   # 그림만 저장
```
- 재생 키: `space` 멈춤, `←` `→` 30초 이동, `↑` `↓` 속도, `Home` 처음으로, `q` 종료
- 색 범위: `--trange 25 45`처럼 정하거나 `--trange auto`
- 실시간으로 볼 때는 `serial_logger.py`가 포트를 쓰고 값을 UDP 5005로 넘깁니다. `--serial COM3`으로 혼자 실행할 수도 있습니다.
- `DLL load failed ... 애플리케이션 제어 정책` 오류는 Windows 스마트 앱 컨트롤이 3D 라이브러리를 막은 것입니다.

## 온도를 구하는 방법
```
T(p) = T_amb + α(p)·(T_c - T_amb) + β(p)·(T_w - T_c)
```
케이스 T_c는 센서, 권선 T_w는 트윈, 주변 T_amb는 센서 값입니다. 점마다 다른 α, β는 Icepak의 온도 분포 27개로 구해 `alpha_beta.npz`에 저장했습니다 (`model/build_alpha_beta.py`).

| 분포 | 쓰는 때 | 해석 수 | 점별 오차(RMSE) 중앙값 / 최대 |
|---|---|---|---|
| off | 팬 꺼짐 | 6 | 0.004 / 0.078 K |
| on | 팬 켜짐 | 19 | 0.017 / 0.214 K |
| 전체 | off, on이 없을 때 | 27 | 0.024 / 0.472 K |

오차가 가장 큰 곳은 모두 축 끝입니다. 이 오차는 해석 결과를 얼마나 잘 재현하는지를 뜻하며, 실제 온도와 비교한 값이 아닙니다.

## 한계
- 실제로 재는 곳은 케이스 한 점과 주변 공기뿐이고, 나머지는 계산한 값입니다.
- 팬 50 %와 100 %는 같은 분포를 씁니다.
- 팬이 켜지고 꺼지는 순간 축 끝의 색이 조금 튈 수 있습니다.

## 파일
`twin_viewer.py` 화면 · `field_map.py` 온도 분포 · `motor_geometry.py` 모터 형상 · `data_sources.py` 기록, 시리얼, UDP 입력
