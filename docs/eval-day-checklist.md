# 평가 당일 점검 순서 (phase 5 현재 설정 기준)

이 문서는 평가 당일 환경 (조명 · 배터리 · 카메라 위치) 이 바뀌었을 때 위치와 진동을 빠르게 다시 맞추기 위한 순서임. 현재 설정은 `src/ctrl/gain_profiles.json` (목표별 이득) 과 `src/sensing/calib_params.json` (높이 보정표) 임.

## 0. 준비 (5 분)
1. 배터리 완충, 팬 전원 차단 스위치를 손 닿는 곳에 둠.
2. Pi 에서 `cd ~/ESD2026 && git log --oneline | head -1` 로 코드 버전 확인 (마지막 phase 5 커밋 `bdefcae` 이후).
3. 카메라가 움직이지 않았는지 확인함. 눈금과 영상 겹침 (`docs/vision_calib_overlay.jpg`) 이 크게 어긋나면 보정부터 다시 해야 함 (아래 4).

## 1. 전 구간 한 번 돌리기 (약 2 분)
```
cd ~/ESD2026; python3 src/ctrl/run_pid.py --loop --duration 15 --inputs 10,15,20,25,30,35,40
```
목표마다 한 줄씩 `[hold] target=.. rmse_ss=..cm` 이 찍힘. 눈으로도 눈금 대비 위치를 봄.

## 2. 위치가 어긋난 목표 조정 (보정표)
`src/sensing/calib_params.json` 의 `height_correction_points` = `[읽은 값, 실제 값]` 쌍. 현재 값:

| 읽음 | 실제 | 대응 목표 (읽음 위치) |
|---|---|---|
| 17.87 | 15.0 | 15 cm |
| 20.0 | 17.0 | |
| 23.75 | 21.0 | 20 cm |
| 29.0 | 25.5 | 25 cm |
| 35.0 | 31.0 | 30 cm |
| 40.0 | 35.5 | 35 cm |
| 45.0 | 40.0 | 40 cm |

- 공이 눈금보다 **높게** 멈추면: 해당 행의 「실제」 값을 **올림** (제어기는 실제 값이 목표와 같아지는 지점에 멈추므로 읽음 위치가 내려감). 1 cm 올리면 약 1 cm 내려감.
- 공이 눈금보다 **낮게** 멈추면: 「실제」 값을 **내림**.
- 줄 사이 순서 (읽음 값 · 실제 값 모두 증가) 를 유지해야 함. 수정 후 `python3 tests/test_calib.py` 로 검사 (기대값 줄은 새 값에 맞춰 수정).
- 변경 후 해당 목표만 다시 돌려 확인: `python3 src/ctrl/run_pid.py --loop --duration 15 --inputs 30`

## 3. 진동이 클 때 (목표별 이득)
- 35 · 40 cm 는 보관된 후보가 있음 (`gain_profiles.json` 의 `alternatives`): 번호로 선택
  ```
  python3 src/ctrl/run_pid.py --loop --duration 15 --pick 35=3,40=3 --inputs 35,40
  ```
  35 cm: 1 = ki 0.010 · 2 (현재) = kp 0.052 · 3 = kd 0.010 (모두 Q 끔). 40 cm: 1 = 기본 (Q 켬) · 2 (현재) = ki 0.010 (Q 끔) · 3 = kp 0.052 + ki 0.010 (Q 끔, 육안 1 위였음).
- 프로필 없이 예전 기본값으로: `--no-profile`. Q 끄기: `--no-q`.
- 이득 한계는 `hw/limits.py` (`KP_BOUNDS` 등) 가 지킴.

## 4. 카메라가 움직였거나 보정이 크게 틀어졌을 때
`src/sensing/vision.py` · `calib.py` 의 보정 절차를 다시 해야 하므로 시간이 걸림. 우선 눈금에 공을 놓고 `python3 src/sensing/vision.py --help` 로 옵션을 확인함. 판단이 서지 않으면 평가 전 여유 시간에 먼저 시도할 것.

## 5. 안전
- 공이 관 위로 나가려 하면 전원 차단 스위치 사용. 소프트웨어 정지는 공 놓침 (0.5 초 이상) 과 최대 듀티 5 초 정체에서만 작동함 (`over_height` 정지는 해제됨, `HEIGHT_MAX_CM = 60`).
- 팬 듀티 · 이득 한계는 `hw/limits.py` 에만 있음.

## 6. 기록
측정한 로그는 `logs/hold_*.csv` 로 남음. 평가 결과는 `python3 tools/check_log.py <로그> --rate 50` 로 무결성을 확인한 뒤 인용함.
