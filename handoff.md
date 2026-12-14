# Handoff: 평가 당일 재시험 · 보고서 검토

**Last session close**: 2026-12-14 14:41 (commit cc2fc34)
**상태**: phase 1 ~ 6 구현 완료. 성능 미달 항목 있음 (아래).

## 세션 시작의 순서
1. `git pull` → `git log` 로 지난 커밋을 전부 확인 (노트북 · Pi 양쪽)
2. 이 파일 정독 → 「다음 작업 시퀀스」 를 계획으로 보고하고 승인 후 착수

## 다음 작업 시퀀스 (단일)
0. 시연 당일 아침: 10 ~ 40 cm 한 바퀴 점검 → 어긋난 높이만 보정표 · 프로필로 조정 → 확정 후 제출 (학생)
1. 평가 당일: `docs/eval-day-checklist.md` 의 전체 10 ~ 40 cm 실행 (학생이 장치 옆에서) → 목표별 RMSE 확인
2. 미달 목표는 체크리스트의 보정표 조정 규칙, 그다음 `--pick` 대체 프로필 순으로 조정 (학생 판단)
3. `docs/report.md` 를 학생이 검토하고, 평가 당일 수치로 §4 를 갱신
4. 평가 기본 경로는 `python3 src/ctrl/run_pid.py --loop --duration 15` (ROS 경로는 보조)

## 핵심 진입점
- `AGENTS.md` · `hw/limits.py` · `src/ctrl/pid.py` · `src/ctrl/gain_profiles.json` · `src/sensing/calib_params.json`
- ROS: `docs/specs/v5-ros2-spec.md`, `scripts/ros_mission.sh`
- 실험: `logs/experiments/` (10 ~ 40 cm 확증, A/B, 이득 스윕, ROS 실물)

## 확정 (재론 불요)
- 제어기 v5b (재식별 v6 는 실물 한계 사이클로 폐기), 제어 50 Hz, 프로필: 20 · 25 · 30 cm `ki=0.010` Q 켬, 35 cm `kp=0.052` Q 끔 (후보 2), 40 cm `kp/ki` 후보 2 (후보 1 · 3 보존)
- 30 ~ 40 cm 미달 · Q-learning 무효과 · ROS 실물 RMSE 1.54 (n=1) 는 보고서에 있는 그대로 기술
- 새 커밋에 AI trailer 미사용 (r2, 송윤우 · 2026-12-12). 쓰지 않은 AI 도구 설정은 두지 않음 (r3). 회의록 · `docs/ai-usage.md` · `docs/retrospective.md` 는 교수님 형식 (r4) 으로 유지
- 시연: 10 ~ 40 cm 순서대로 (미확정), 현장에서 보정표 · 프로필만 조정 (송윤우 · 2026-12-14)

## 미결 (결정할 사람)
- 송윤우: 저장소 공개 범위, 평가 당일 프로필 선택, 보고서 최종 검토
- 가정 (미검증): 30 ~ 40 cm 진동 원인 = 팬 응답 · 기류 외란

## 환경 유의
- Pi 의 접속 정보 (IP · 계정 · 비밀번호) 는 저장소에 넣지 않음 (`.env` 는 `.gitignore`)
- Pi 의 `origin` 이 번들 파일이라 `git pull` 이 아닌 번들로 이력을 반영함. Pi 에서는 `git config core.fileMode false`
- 팬 구동 시험은 학생이 장치 옆에서 전원 차단 스위치를 잡고 실행 (AGENTS §3-1)
