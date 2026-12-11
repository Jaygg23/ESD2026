# 실험: Phase 5 v2 적분 잠금 해제 · 매칭 댐핑 마르코프 Q-Learning 비교 검증

**파일명**: `logs/experiments/2026-12-11-q-learning-pid-v2-exp.md` · **선행 실험**: `logs/experiments/2026-12-11-q-learning-pid-exp.md` (`6a2e58f`)

<!-- 문체: 「~함」 체. 1 절은 실행 전에 쓰고 커밋함. 결과를 본 뒤 1 절을 고치지 않음. -->

## 1. 사전등재 (실행 전)

- **질문 / 가설**: `pid.py` 의 비대칭 적분 잠금(`err_meas >= -4.5`)을 제거하고(`bdd2b99`) 매칭 댐핑(`kd/kp ≈ 0.25`) 마르코프 프리셋 Q-Learning(`27d0a7c`)을 적용하면, 수정 후 동일 `Baseline PID` 대비 정상상태 `rmse_ss_cm` 및 진동 표준편차 `osc_sd_cm` 이 감소하고, `10 cm` · `30 cm` 구간에서도 안정 추종함.
- **비교 대상**:
  - `Baseline PID (v2)`: 적분 잠금 해제된 `pid.py` (`bdd2b99`) + 고정 이득 `pid_params.json` (`kp=0.02199, ki=0.00356, kd=0.00529, kw=1.8975`)
  - `Q-Learning PID (v2)`: 동일 `pid.py` (`bdd2b99`) + 매칭 댐핑 마르코프 프리셋 Q-table (`27d0a7c`, `GAIN_PRESETS` 7개 × `18` 상태)
- **정합 축**: 목표 높이 `20 cm` 단일 계단 입력, 실행 시간 `14.0 s`, 제어 주기 `30 Hz` (`n = 421`), 배터리 방전 및 팬 발열 편향 상쇄를 위한 교대 6회 (`B1 → Q1 → B2 → Q2 → B3 → Q3`). 추가 스폿 확인으로 `Q-Learning PID` `10 cm`, `30 cm` (`14.0 s`) 각 1회 수행함.
- **공통 조건 (변수 하나로 양쪽에 같은 값)**:
  - 카메라: IMX708 `2304×1296` full-FOV → `1280×720` ROI 크롭, `LensPosition=2.6`, `AeEnable=False`, `AwbEnable=False` (실제 노출·게인을 `.meta.json`에 기록함)
  - 구동기 및 안전 경계: `hw/limits.py` 동일 적용 (`GPIO12`, `250 Hz` PWM, `FAN_MAX_SLEW_PER_STEP=0.12`, `HEIGHT_MAX_CM=42.0`, `LOST_BALL_MAX_FRAMES=15`)
  - 로그 무결성: 모든 런 `python3 tools/check_log.py <로그> --rate 30` `PASS` 필수
- **단계**: 확증 비교 조건당 `n = 3` (총 6회) + `10 / 30 cm` 스폿 각 1회 수행함.
- **판정 기준**: `20 cm` `n = 3` 비교에서 `Q-Learning PID (v2)` 의 평균 `rmse_ss_cm` 및 `osc_sd_cm` 이 `Baseline PID (v2)` 대비 감소하고, 전 런에서 안전 정지(`safety_stop != none`)가 0건이면 「개선」으로 채택함.
- **중단 기준**: 어느 런에서든 `safety_stop != none` 또는 `peak_cm >= 38.0 cm` (`30 cm` 목표는 `>= 40.0 cm`) 발생 시 즉시 중단함.

## 2. 실행 기록

| 런 | 조건 | 목표 | 시각 | 로그 | 실제 적용값 (로그에서 읽음) | `check_log.py` |
|---|---|---|---|---|---|---|
| B1 | Baseline (v2) | 20 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-b1-20cm.csv` | 실물 측정 대기 | 실물 측정 대기 |
| Q1 | Q-Learning (v2) | 20 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-q1-20cm.csv` | 실물 측정 대기 | 실물 측정 대기 |
| B2 | Baseline (v2) | 20 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-b2-20cm.csv` | 실물 측정 대기 | 실물 측정 대기 |
| Q2 | Q-Learning (v2) | 20 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-q2-20cm.csv` | 실물 측정 대기 | 실물 측정 대기 |
| B3 | Baseline (v2) | 20 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-b3-20cm.csv` | 실물 측정 대기 | 실물 측정 대기 |
| Q3 | Q-Learning (v2) | 20 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-q3-20cm.csv` | 실물 측정 대기 | 실물 측정 대기 |
| Q-10 | Q-Learning 스폿 | 10 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-q-10cm.csv` | 실물 측정 대기 | 실물 측정 대기 |
| Q-30 | Q-Learning 스폿 | 30 cm | 실물 측정 대기 | `logs/2026-12-11-exp2-q-30cm.csv` | 실물 측정 대기 | 실물 측정 대기 |

## 3. 결과

| 조건 | n | `rmse_ss_cm` (mean ± sd) | `osc_sd_cm` (mean ± sd) | `overshoot_cm` (mean ± sd) | `settling_time_s` (mean ± sd) | `iae_cm_s` (mean ± sd) | baseline 대비 |
|---|---|---|---|---|---|---|---|
| Baseline PID (v2) | 0 (대기) | 실물 측정 대기 | 실물 측정 대기 | 실물 측정 대기 | 실물 측정 대기 | 실물 측정 대기 | 기준 |
| Q-Learning PID (v2) | 0 (대기) | 실물 측정 대기 | 실물 측정 대기 | 실물 측정 대기 | 실물 측정 대기 | 실물 측정 대기 | 실물 측정 대기 |

**판정**: 실물 측정 대기
**비고**: v2 실물 측정 후 집계함.

## 4. 다음

- v2 확증 비교 및 `10 / 30 cm` 스폿 확인 후 Phase 6 (ROS 2 Jazzy 6-노드 아키텍처 통합) 진행 여부를 결정함.
