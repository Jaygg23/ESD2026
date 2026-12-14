# Handoff: 시연장 재측정 · 목표별 설정 확정

**Last session close**: 2026-12-14 17:02 (commit f7c139a)
**상태**: phase 1 ~ 6 구현 완료. 30 ~ 40 cm 성능 미달 (보고서에 한계로 기술). 시연은 2026-12-15 15:00, 학생이 10:00 에 시연장에서 세팅 시작.

## 세션 시작의 순서
1. `git pull` → `git log` 로 지난 커밋을 전부 확인 (노트북 · Pi 양쪽)
2. 이 파일 정독 → 「다음 작업 시퀀스」 를 계획으로 보고하고 승인 후 착수
3. 시연장 네트워크 상태 (같은 네트워크 · 핫스팟 · 직접 연결) 를 학생에게 먼저 확인

## 다음 작업 시퀀스 (단일)
1. 시연장에서 보정 확인 (눈금 대비 공 중심), 어긋나면 `calib_params.json` 재측정
2. 목표별로 A (프로필 기본) 와 T (`--params src/ctrl/pid_params_test.json`) 를 번갈아 n = 3 (`docs/specs/v6-performance-spec.md` §3), 에이전트가 학생 지시로 실행 (AGENTS §3-1 r5)
3. `check_log` 로 무효 런 표시, 목표별로 평균 차이 0.5 cm 미만이면 A 유지, T 가 이기는 목표만 필터 값을 목표별 프로필에 반영 (별도 계획 승인 · 시험)
4. 확정 설정 (`gain_profiles.json` · `calib_params.json`) 커밋 · 푸시, 14:30 이후 설정 변경 금지, 10 ~ 40 cm 리허설
5. 평가 기본 경로는 `python3 src/ctrl/run_pid.py --loop --duration 15` (ROS 경로는 보조). 보고서 §4 를 확정 수치로 갱신

## 핵심 진입점
- `AGENTS.md` · `hw/limits.py` · `src/ctrl/pid.py` · `src/ctrl/gain_profiles.json` · `src/sensing/calib_params.json`
- 명세 · 시험: `docs/specs/v6-performance-spec.md`, `logs/experiments/2026-12-14-derivative-filter-test.md`, `docs/eval-day-checklist.md`

## 확정 (재론 불요)
- 제어기 v5b, 제어 50 Hz, 프로필 (20 · 25 · 30 cm `ki=0.010` Q 켬, 35 cm `kp=0.052` Q 끔, 40 cm 후보 2) 은 어제 확정값. 30 ~ 40 cm 미달 · Q-learning 무효과 · ROS 실물 RMSE 1.54 (n=1) 는 보고서 그대로
- 미분 필터 강화 (alpha 0.35) 오늘 비교: 개선 기준 충족 목표 없음 (n = 3, 프로필 끔). 시연장에서 목표별 재비교
- AGENTS r5: 학생이 실행을 지시하면 입회로 간주, 한계 상수 변경 후 실행은 학생이 직접 (송윤우 · 2026-12-14). 새 커밋에 AI trailer 미사용 (r2)

## 미결 (결정할 사람)
- 송윤우: 시연장 목표별 설정, 저장소 공개 범위 확인, 보고서 최종 검토
- 가정 (미검증): 오늘 성능 저하 · 무효 런 증가 원인 (배터리 · 환경 · 루프 지터), 30 ~ 40 cm 진동 원인 (팬 응답 · 기류)

## 환경 유의
- Pi 접속 정보는 저장소에 넣지 않음. Pi 의 `origin` 이 번들 파일이라 번들로 반영 (`git config core.fileMode false`)
- 팬 구동은 학생이 지시한 요청에 한해 에이전트가 실행 가능 (r5). 시험은 15 s, 프로필을 켠 기본 실행으로 함
