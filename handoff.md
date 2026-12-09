# Handoff: Phase 3 팬 특성 스윕 · 시뮬레이터 · Baseline PID 착수

**Last session close**: 2026-12-09 22:44 (commit 35e9c7a)
**상태**: ready (Phase 1·2 완료, Phase 3·4 학생 입회 승인 대기)

## 세션 시작의 순서
1. `git pull` → `git log --oneline 35e9c7a..HEAD` 로 지난 세션 이후 커밋을 **전부** 확인
2. 이 파일 정독 → 「다음 작업 시퀀스」 를 계획으로 보고 → 학생 승인(팬 구동 입회) 후 착수

## 다음 작업 시퀀스 (단일)
1. 사람 입회 하에 `GPIO12` `250 Hz` PWM 팬 단계별 듀티 스윕(`0→65→70→75→80→85→90→0%`, 약 24초)을 실행해 부양 임계 듀티·평형 추력·응답 지연을 실측하고 `check_log.py --rate 30` 통과를 확인함
2. 실측 스윕 로그를 바탕으로 `sim/plant.py` 1차 물리 시뮬레이터를 피팅하고 단위 테스트를 통과시킴
3. `src/ctrl/pid.py` (평형 듀티 Feedforward + 측정치 미분 필터 + Anti-windup PID) 를 구현하고 목표 높이(`10 cm`, `15 cm`, `20 cm`) 실물 제어 `n ≥ 3` baseline 로그를 확보함
4. `logs/experiments/` 사전등재 후 `src/rl/q_tuner.py` 로 시뮬레이터 사전 학습 → 실물 Q-learning PID 튜닝(`n ≥ 3`) 비교 실험 및 `ros:jazzy-ros-core` 6개 노드 통합으로 넘어감

## 핵심 진입점
- `AGENTS.md` — 프로젝트 규칙 · `hw/limits.py` — 팬/높이 안전 한계 · `src/sensing/vision.py` — 30Hz 비전 로거
- 회의록: `docs/meeting-notes/2026-12-09-1245-kickoff-and-vision.md`

## 확정 (재론 불요)
- GitHub 저장소 `Jaygg23/ESD2026` (SSH 키 인증) 및 Pi `~/ESD2026` 동기화 — 학생 · 2026-12-09 22:40
- 7V 전원, `FAN_MAX_DUTY=1.0`, PCA9685 미사용 (`lgpio`/sysfs PWM) — 학생 · 2026-12-09 12:52
- Pi 3 Debian 13 환경: `python3-opencv 4.10.0`, `docker.io`, `ros:jazzy-ros-core` 설치 완료; `30.01 Hz` 비전 `check_log.py` PASS — 2026-12-09 21:01

## 미결 (결정할 사람)
- 커밋 trailer (`Assisted-by:`) 사용 여부 — 학생
- `GPIO12` 커널 하드웨어 PWM (`dtoverlay=pwm,pin=12,func=4`) 적용 여부 — Phase 3 시작 시 학생 확인

## 환경 유의
- Pi SSH 접속: `song@192.168.137.252` (Ethernet 2 `192.168.137.1/24`), 인터넷 필요 시 노트북 로컬 프록시 + `plink -R 18888:127.0.0.1:18888` 사용
