# 실험: v4 실제 높이 정합 + 고고도 추력 보강 실물 검증

**파일명**: `logs/experiments/2026-12-12-v4-true-height-exp.md` · **명세**: `docs/specs/v4-control-spec.md` · **선행**: `logs/2026-12-12-hold-*.csv` (v3, `be2a60b`)

<!-- 문체: 「~함」 체. 1 절은 실행 전에 쓰고 커밋함. 결과를 본 뒤 1 절을 고치지 않음. -->

## 1. 사전등재 (실행 전)

- **가설**: 높이를 실제 공 중심 기준으로 보정 (`height_correction_points`) 하면, 학생 육안으로 공 중심이 눈금 `±1 cm` 에 들어오고 `40 cm` 도 `over_height` 없이 도달함. 고고도 평형 듀티 (`0.81 → 0.84`) 가정이 맞으면 `30 ~ 40 cm` 에서 적분 부담이 줄어 느린 처짐이 줄어듦.
- **조건**: `run_pid.py --loop --duration 15`, 목표 `10, 15, 20, 25, 30, 35, 40 cm` 각 1회 (탐색 n = 1), 동일 `pid_params.json` · `calib_params.json` · `plant_params.json` (커밋 해시를 결과에 적음).
- **측정**: 로그 `rmse_ss_cm · osc_sd_cm · peak_cm · applied_duty` (마지막 `5 s`), 학생 육안 오프셋 (공 중심 − 눈금, cm), `check_log.py --rate 30`.
- **판정 기준**: 목표마다 육안 `|오프셋| ≤ 1 cm` 이고 `safety_stop = none`, 마지막 `5 s` `osc_sd < 1.0 cm` 이면 「통과」. 미달 목표는 보정점만 재피팅 후 재실행함. 통과한 목표만 `n ≥ 3` 으로 확증함.
- **중단 기준**: `safety_stop != none`, 또는 공이 관 개방 끝 쪽으로 이탈하려 하면 즉시 전원 차단.

## 2. 실행 기록

(실행 후 작성)

## 3. 결과

(실행 후 작성)
