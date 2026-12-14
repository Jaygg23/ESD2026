# Vision-Based Ball Levitation System

카메라로 수직 아크릴 관 안의 탁구공 높이를 측정하고, 팬 PWM 을 제어해 사용자가 입력한 목표 높이(10 ~ 40 cm)에 공을 띄워 유지하는 Raspberry Pi 프로젝트입니다. (임베디드시스템설계 2026-2 기말 프로젝트)

## 목적
- 영상으로 공 높이를 실시간 측정하는 폐루프 제어 (Raspberry Pi 3, Pi Camera Module 3, DC 팬 `GPIO12` PWM, 제어 주기 50 Hz)
- Feedforward + PID 제어기에 Q-learning 기반 이득 튜닝을 적용
- 제어 구조를 ROS 2 노드로 통합하고 git 으로 형상 관리

## 결과물
- 제어 · 센싱 · 학습 · 시뮬레이터 코드와 시험 (`src/`, `sim/`, `tests/`)
- ROS 2 통합: 노드 6 개 + 호스트 브리지 (`src/ros2_ball_levitation/`)
- 실험 기록과 측정 로그 (`logs/`), 최종 보고서 (`docs/report.md`)
- 실물 결과 요약: 10 · 20 · 25 cm 는 정상상태 RMSE 1.5 cm 이내, 30 ~ 40 cm 는 목표 미달. 자세한 수치와 한계는 보고서 참조

## 저장소 구조
```
src/ctrl/               PID 제어기 · 실행 스크립트 (run_pid.py) · 목표별 이득 프로필
src/sensing/            공 검출 · 픽셀 → 높이 보정 (calib.py)
src/rl/                 Q-learning 이득 튜너와 학습된 Q 테이블
src/ros2_ball_levitation/   ROS 2 노드 · 호스트 브리지 · 프로토콜
sim/                    플랜트 시뮬레이터와 피팅 파라미터
hw/                     팬 PWM 드라이버 · 안전 한계 상수 (limits.py)
tests/                  단위 · 통합 시험
tools/                  로그 무결성 검사 (check_log.py)
scripts/                ROS 실행 · 시뮬레이터 벤치마크 스크립트
logs/                   측정 로그 (CSV) 와 실험 기록 (logs/experiments/)
docs/                   보고서, 지표 정의, 좌표계, 명세 (docs/specs/), 회의록, AI 사용 기록
AGENTS.md  handoff.md   프로젝트 규칙과 다음 작업 인수인계
```

## 실행
```
python3 src/ctrl/run_pid.py --loop --duration 15      # 목표 높이를 입력해 팬 제어 (장치 옆에서)
python3 src/ctrl/run_pid.py --target 20 --dry-run     # 팬 없이 시뮬레이션
scripts/ros_mission.sh <목표cm> <초> [--sim]           # ROS 2 스택 (--sim 이면 팬 미구동)
for t in tests/test_*.py; do python3 $t; done          # 시험
```
평가 당일 절차는 `docs/eval-day-checklist.md` 에 있습니다. 팬을 구동하는 명령은 전원 차단 스위치를 손 닿는 곳에 두고 실행합니다.
