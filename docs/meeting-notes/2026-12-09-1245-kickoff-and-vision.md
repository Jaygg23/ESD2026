# 회의록: 착수 · 환경 구축 · 비전 보정 및 GitHub 연동

**Date**: 2026-12-09 · **세션**: [12:45]–[22:44] · **Status**: 검토 완료
**작성**: 에이전트 (Claude) · **검토**: 송윤우 [14:39]
**직전 회의록**: 없음 (착수 세션)

## 진행

### [12:45] 세션 시작 — 환경 점검 및 계획 보고
- 확인한 Pi 환경: Raspberry Pi 3 Model B Rev 1.2 (`arm64`, Debian 13 Trixie, Python 3.13.5, RAM 905 MiB), `gpio`·`i2c`·`video` 그룹 소속, `picamera2`·`lgpio`·`numpy`·`scipy` 설치됨, `cv2`·`docker`·`ros2` 미설치.
- 보고한 계획: `esd2026-starter` 이식 및 형상관리 → SSH 역터널 프록시로 Pi 패키지(`python3-opencv`, `docker.io`, `ros:jazzy-ros-core`) 설치 → IMX708 full-FOV `2304×1296`→`640×360` 30Hz 비전 `cm` 측정 → 팬 PWM 스윕·시뮬레이터·PID·Q-learning·ROS 2 통합.
- 승인: 학생 · [12:52] (`Phase 1, 2 승인`, `7V 전원 100% 듀티 허용`, `PCA9685 미장착` 확인).

### [12:52] Phase 1 — 템플릿 이식 · Pi 패키지 설치 · 카메라 화각 조정
- `C:\ESD2026` 에 `esd2026-starter` v1.1 구조를 이식하고 `AGENTS.md` §0·§8(`topics/ball-levitation.md`), `docs/frames.md`, `docs/metrics.md`, `hw/limits.py`, `hw/fan_pwm.py`, `src/sensing/calib.py`, `src/sensing/vision.py` 를 작성함 (`e19c01f`, `6433bd9`, `c7388b9`).
- 노트북 로컬 프록시(`127.0.0.1:18888`) + SSH `-R` 터널로 Pi 인터넷을 개통하여 `python3-opencv` (4.10.0), `docker.io`, `ros:jazzy-ros-core` 이미지를 설치함 (`pigpio` 는 Debian 13 저장소에 없어 `lgpio` / kernel sysfs PWM 경로로 확정함).
- 학생이 카메라를 관 정면 중앙 수평 구도로 재고정([20:56])하여 원근 왜곡 및 배경 주황색 간섭을 제거함. `calib_params.json` (`18.80 px/cm`, `u0=553.3`, `v0=187.8`, `LensPosition=2.6`) 을 갱신하고 `tests/test_calib.py`, `tests/test_fan_limits.py` 를 통과함 (`bc866eb`).

### [21:00] ⚠ 사고 — 첫 30Hz 비전 로그 `check_log.py` VOID (100.0 ms 지연)
- **이상 경과**: `logs/2026-12-09-vision-static-void1.csv` 에서 `n=151 / expected=153 (-1.3%)`, `max_gap=100.0 ms (after row 11)` 으로 `check_log.py` 가 `VOID` 판정을 냄.
- **원인**: 30Hz 루프 도중 `tick=10` 에서 `cv2.imwrite()` 디스크 저장을 동기 실행해 프레임 간격이 33.3 ms 에서 100.0 ms 로 튐.
- **조치**: 미리보기 JPEG 저장을 `finally` 블록(카메라 루프 종료 후)으로 분리하고 무효 로그를 보존한 채 재측정함 (`7874f32`).

### [21:01] Phase 2 — 30Hz 비전 정적 측정 재검증 (`PASS`)
- 재측정 결과(`logs/2026-12-09-vision-static.csv`, `9896cec`): `n=151`, `duration=4.998 s`, `mean_rate=30.01 Hz`, `max_gap=33.3 ms`, 검출률 `100% (151/151)`, 정지 높이 `0.005 ± 0.001 cm`, 프레임 처리시간 평균 `3.53 ms` (최대 `4.88 ms`) — `check_log.py` **PASS**.

### [22:38] GitHub `Jaygg23/ESD2026` 저장소 생성 및 SSH 연동
- Windows GCM CLI 팝업이 백그라운드 세션에서 보이지 않아 내장 브라우저로 `Jaygg23` 로그인을 수행하고, `https://github.com/Jaygg23/ESD2026` (Public) 생성 및 로컬 Ed25519 SSH 키(`ESD2026-Laptop`) 등록 후 `main` 브랜치를 Push 완료함.

## 측정

**정합 축**: 같은 정지 공 위치 · 같은 카메라 고정 · 같은 설정 (30 Hz, `LensPosition=2.6`, `18.80 px/cm`) 으로 정적 로그를 두 번 측정함.
**실제 적용값**: 30 Hz 루프, `LensPosition=2.6`, `18.80 px/cm` (로그의 `.meta.json` 참조).
**로그 무결성**: `tools/check_log.py --rate 30` — 1 차 VOID 1, 2 차 PASS 1 (무효 로그도 삭제하지 않음).

| 런 | 로그 | n / 기대 | 평균 주기 [Hz] | 최대 간격 [ms] | 검출률 | `check_log` |
|---|---|---|---|---|---|---|
| 1 | `logs/2026-12-09-vision-static-void1.csv` | 151 / 153 | — | 100.0 | — | **VOID** |
| 2 | `logs/2026-12-09-vision-static.csv` | 151 / 151 | 30.01 | 33.3 | 100 % (151/151) | **PASS** |

| 조건 | n | 정지 높이 [cm] (mean ± sd) | 처리시간 [ms] (평균, 최대) | 판정 |
|---|---|---|---|---|
| 30 Hz 정적 비전 | 1 (재측정 후) | 0.005 ± 0.001 | 3.53, 4.88 | 사전 기준 (샘플 수 ≈ 30 × 5 s, 최대 Δt < 50 ms) 충족 |

**판정**: 1 차는 동기 디스크 저장 (`cv2.imwrite`) 때문에 무효였고, 저장을 루프 밖으로 옮긴 2 차가 기준을 충족함. n = 1 의 정적 측정이므로 센서 무결성 확인용이며 성능 주장에는 쓰지 않음.

## 결정 / 미결

- **결정**: `Jaygg23/ESD2026` 개인 GitHub 저장소 사용 및 SSH 키 인증 적용 — 학생 · [12:52] / [22:40]
- **결정**: 7V 배터리 전원에서 `FAN_MAX_DUTY = 1.0` (0~100%) 허용, PCA9685 미사용 — 학생 · [12:52]
- **결정**: ROS 2 는 Pi 호스트 재설치 없이 Docker `ros:jazzy-ros-core` + 호스트 저지연 브리지 구조로 구성 — 에이전트 제안 · 학생 승인 [12:52]
- **결정**: Phase 3·4(팬 실측 스윕 및 PID 제어)는 익일(2026-12-10) 진행 — 학생 · [22:43]
- **미결**: 커밋 trailer (`Assisted-by:`) 사용 여부 — 학생
- **미결**: `GPIO12` 커널 하드웨어 PWM (`dtoverlay=pwm,pin=12,func=4`) 활성화 또는 `lgpio` `250 Hz` PWM 실측 지터 확인 — Phase 3 착수 시 결정

## 프롬프트 기록

| # | 시각 | 프롬프트 (원문) |
|---|---|---|
| P1 | [12:45] | C:\ESD2026 여기 있는 3개의 파일을 자세히 읽어보고 내가 하고자 하는 프로젝트를 수행해줘. 접근 권한 전부 다 허용 |
| P2 | [12:52] | (선택지 응답) A1: (Recommended) 개인 계정 Jaygg23/ESD2026 (로그인 1회 안내 후 생성) / A2: 7v연결됐는데 그냥 100%로 돌려도 돼 / A3: 둘다 위치 고정 돼 있어. 근데 실제로 작업하기 전에 현재 카메라로 찍으면 어떻게 찍히나 내 눈으로 보고싶어. 그렇게 해줘 / A4: phase1, 2 승인해. 근데 지금 물리적으로 내가 pwm 보드를 끼지 않았어. 그건 알아둬 |
| P3 | [13:07] | 아 이거 카메라 위치 조정할게 기다려 |
| P4 | [20:06] | 지금 카메라로 찍었는데 아래서 찍어서 이렇게 위에는 초점 나가게 흐릿하게 나와. 이래도괜찮아? |
| P5 | [20:56] | 이렇게 해냈어. 이제 이대로 카메라 고정할게. |
| P6 | [21:38] | compact 니가 중간중간 알아서 해 토큰 덜쓰게. 그리고 깃허브 로그인 창 안 떴는데 그냥 내가 켜? |
| P7 | [22:38] | 아까부터 깃허브 연결만 하면 1시간 이상씩 걸리고 되지도 않고토큰만 쓰는데 왜그래?브라우저 키고 깃허브 들어가서 레포지토리 만들고 연결. 이거 완전 간단한거같은데. 그것만 해봐 |
| P8 | [22:40] | 로그인완료 |
| P9 | [22:43] | 그건 내일할게. 오늘은 작업 종료 |

## 논의 흐름

### ① 카메라 정면 수평 재고정 (P3·P4·P5, [13:07]–[20:56], 제안: 학생)
- **에이전트 응답 요지**: 아래에서 찍은 구도는 원근 보정이 필요하고 상단이 흐려지는 한계가 있음을 설명하고, 정면 구도 재고정 후 `LensPosition=2.6` 고정 및 `18.80 px/cm` 보정을 적용함.
- **이 프롬프트가 없었다면**: 하단 사선 구도의 원근 오차를 보정하기 위해 복잡한 호모그래피/다점 보정이 필요했을 것임.

### ② 브라우저 기반 GitHub 저장소 생성 및 SSH 연동 전환 (P7·P8, [22:38]–[22:40], 제안: 학생)
- **에이전트 응답 요지**: 백그라운드 CLI의 GCM 로그인 팝업 실패를 중단하고, 브라우저 에이전트로 `Jaygg23/ESD2026` 생성 및 SSH 키 등록을 완료하여 즉시 Push 함.
- **이 프롬프트가 없었다면**: GCM 토큰 인증 대기로 시간을 계속 소모했을 것임.

## 규칙 개정 후보
- 백그라운드 터미널에서 Windows OAuth GUI/Device Flow 가 응답하지 않을 때는 1회 실패 시 즉시 브라우저 + SSH 키 등록 방식으로 전환함.

## 다음 할 일 · 관련 커밋
- [ ] Phase 3: 사람 입회 하에 `GPIO12` `250 Hz` PWM 팬 스윕(`0→90→0%`) 실행 및 `sim/plant.py` 1차 모델 피팅
- [ ] Phase 4: Feedforward + Anti-windup PID (`src/ctrl/pid.py`) 실물 테스트 및 `n ≥ 3` baseline 데이터 확보
- `e19c01f` — `rules: import esd2026-starter v1.1 and configure ball-levitation rules`
- `6433bd9` — `hw: add GPIO12 PWM fan driver with limits and safety tests`
- `c7388b9` — `ctrl: add single pixel-to-cm calibration module and 30Hz OpenCV vision logger`
- `bc866eb` — `ctrl: update calibration for fixed perpendicular camera mount and lock lens focus`
- `7874f32` — `ctrl: defer preview disk write outside 30Hz loop after check_log caught 100ms stall`
- `9896cec` — `exp: record 30.01Hz static vision sensor log passing check_log.py`
