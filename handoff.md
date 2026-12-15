# Handoff: 시연 (2026-12-15 15:00) 이후 정리

**Last session close**: 2026-12-15 14:45 (마지막 커밋은 `git log -1` 로 확인)
**상태**: 설정 확정 (태그 `demo-final` 이후 환경 기록만 추가). 10 ~ 30 cm 는 ≤ 1.5 cm, 35 cm 는 약 2 cm 로 미달, 40 cm 는 경계.

## 세션 시작의 순서
1. `git pull` → `git log` 로 지난 커밋을 전부 확인 (노트북 · Pi 양쪽)
2. 이 파일 정독 → 「다음 작업 시퀀스」 를 계획으로 보고하고 승인 후 착수

## 다음 작업 시퀀스 (단일)
1. 시연 전 (학생): 14:30 이후 설정 변경 금지, 파이 전원 어댑터 · 케이블 점검, 예열 후 `python3 src/ctrl/run_pid.py --loop --duration 15` 로 10 ~ 40 cm 한 바퀴
2. 시연 후: 보고서 §4 · §7 을 최종 수치로 확인하고 학생이 `docs/report.md` 를 검토
3. 시연 후 과제 (새 계획으로 승인 후): 높이별 피드포워드 평형 듀티 재측정, 오차 크기별 이득 스케줄링, PWM 주파수, 배터리 · 기류 정류

## 핵심 진입점
- `AGENTS.md` · `hw/limits.py` · `src/ctrl/pid.py` · `src/ctrl/gain_profiles.json` · `src/sensing/calib_params.json`
- 시연장 시험: `logs/experiments/2026-12-15-venue-screening.md`, 명세 `docs/specs/v6-performance-spec.md`

## 확정 (재론 불요)
- 프로필: 20 · 25 cm `ki=0.010` Q 켬, 30 cm K (`kp .052 kw 1.0 ff −0.02 int_limit .20`, Q 끔), 35 cm `kp .052` Q 끔, 40 cm `ki .010 alpha .35` Q 끔 (송윤우 · 2026-12-15)
- 28 종 후보 + 마지막 비교 (n = 5) 로 35 · 40 cm 개선 설정을 찾지 못함, 목표 상승 완충은 효과 없음. 확정 설정 5 바퀴: 10 ~ 30 cm 평균 1.0 ~ 1.4, 35 · 40 cm 약 2.3. 한계는 보고서에 기술. Q-learning 은 12-11 의 20 cm 실험에서만 개선 입증, 현재 제어기 시연장 10 ~ 25 cm 켬/끔 n = 3 은 차이 없음 (설정 유지, 보고서 §5). 예열 필요 시간은 측정하지 못했고 시연 전 한 바퀴를 권장 (`docs/eval-day-checklist.md`)
- AGENTS r5 (실행 지시 = 입회), 새 커밋에 AI trailer 미사용 (r2). 입회가 아닌 상태의 팬 실행은 하지 않음

## 미결 (결정할 사람)
- 송윤우: 저장소 공개 범위 확인, 보고서 최종 검토, 시연 후 과제 착수 여부
- 가정 (미검증): 35 · 40 cm 오차 원인 = 추력 여유 부족 · 배터리 · 기류, 파이 저전압 이력의 원인

## 환경 유의
- Pi 접속 정보는 저장소에 넣지 않음. Pi 의 `origin` 이 번들 파일이라 번들로 반영 (`git fetch <번들> main; git reset --hard FETCH_HEAD`)
- 로그 `.meta.json` 의 `pi_environment_end` 에 온도 · 저전압 · 스로틀이 기록됨. 실행 스크립트의 `rmse_ss` 는 마지막 약 4 s 구간임
