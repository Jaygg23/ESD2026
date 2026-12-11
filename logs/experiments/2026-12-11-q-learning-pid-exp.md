# 실험: Phase 5 Q-Learning PID 이득 스케줄러 비교 검증

**파일명**: `logs/experiments/2026-12-11-q-learning-pid-exp.md` · **회의록**: 작성 예정 (`docs/meeting-notes/2026-12-11-*.md`)

<!-- 문체: 「~함」 체. 1 절은 실행 전에 쓰고 커밋함. 결과를 본 뒤 1 절을 고치지 않음. -->

## 1. 사전등재 (실행 전)

- **질문 / 가설**: `sim/plant.py` 기반 도메인 랜덤화 환경에서 오프라인 Q-learning으로 학습된 상태 기반 PID 이득 스케줄러(`QLearningPIDTuner`)를 적용하면, Phase 4 r2 고정 이득 Baseline PID 대비 정상상태 `rmse_ss_cm` 및 진동 표준편차 `osc_sd_cm` 이 감소하고 정착시간(`settling_time_s`)이 개선됨.
- **비교 대상**:
  - `Baseline PID`: Phase 4 r2 고정 이득 Smith-Predictor PID (`src/ctrl/pid_params.json`, `kp=0.02199, ki=0.00356, kd=0.00529, kw=1.8975`)
  - `Q-Learning PID`: 오프라인 학습된 Q-table (`src/rl/q_table.json`) 기반 상태 의존 `(kp, ki, kd)` 스케줄러 + 동일 Smith-Predictor PID 구조 (`src/rl/run_q_pid.py`)
- **정합 축**: 목표 높이 `20 cm` 단일 계단 입력, 실행 시간 `14.0 s`, 제어 주기 `30 Hz` (`n = 421` ticks), 실물 배터리 전압 강하 및 발열 편향을 상쇄하기 위한 교대 실행 순서(`B1 → Q1 → B2 → Q2 → B3 → Q3`).
- **공통 조건 (변수 하나로 양쪽에 같은 값)**:
  - 카메라: IMX708 `2304×1296` full-FOV → `1280×720` ROI 크롭 (`crop_uv_bounds=[196, 78, 1280, 552]`), `LensPosition=2.6`, `AeEnable=False`, `AwbEnable=False`, 실제 노출/아날로그 게인 값을 런마다 `.meta.json`에 기록함.
  - 구동기 및 안전 경계: `hw/limits.py` 동일 적용 (`GPIO12`, `250 Hz` PWM, `FAN_MAX_SLEW_PER_STEP=0.12`, `HEIGHT_MAX_CM=42.0`, `LOST_BALL_MAX_FRAMES=15`, `KP_BOUNDS=(0.002, 0.060)`, `KI_BOUNDS=(0.000, 0.030)`, `KD_BOUNDS=(0.000, 0.040)`).
  - 로그 무결성: 모든 런은 `python3 tools/check_log.py <로그> --rate 30` 으로 `PASS` 확인 후 유효 런으로 집계하며, 어긋난 런은 삭제하지 않고 `-voidN.csv` 로 보존함.
- **단계**: 시뮬레이터 오프라인 학습 및 복제 검증 (`n = 5` 서로 다른 seed + 3배 고외란 대조 실행) 완료 후, 실물 확증 실험 조건당 `n = 3` (총 6회) 수행함.
- **판정 기준**: 실물 확증 `n = 3` 비교에서 `Q-Learning PID` 의 평균 `rmse_ss_cm` 또는 평균 `osc_sd_cm` 이 `Baseline PID` 대비 감소하고, 안전 정지(`safety_stop != none`)가 0건이면 「개선」으로 채택함.
- **중단 기준**: 첫 Q-Learning 실물 런에서 과도한 진동·오버슈트(`peak_cm >= 38.0 cm`) 또는 안전 정지(`over_height`, `lost_ball`, `stall_timeout`)가 발생하면 즉시 중단하고 이득 탐색 범위를 재조정함.

## 2. 실행 기록

| 런 | 조건 | 시각 | 로그 | 실제 적용값 (로그에서 읽음) | `check_log.py` |
|---|---|---|---|---|---|
| B1 | Baseline PID | 21:20:34 | `logs/2026-12-11-exp-b1-20cm.csv` | `rmse=1.423cm`, `osc_sd=1.427cm`, `over=3.071cm`, `settle=inf`, `kp=0.02199, ki=0.00356, kd=0.00529`, `exp=22445us`, `gain=1.1228`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q1 | Q-Learning PID | 21:20:59 | `logs/2026-12-11-exp-q1-20cm.csv` | `rmse=1.102cm`, `osc_sd=1.031cm`, `over=2.124cm`, `settle=13.362s`, `kp=0.02199, ki=0.00356, kd=0.00529..0.01200` (`37회`), `exp=21991us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| B2 | Baseline PID | 21:21:31 | `logs/2026-12-11-exp-b2-20cm.csv` | `rmse=1.691cm`, `osc_sd=1.579cm`, `over=5.904cm`, `settle=12.262s`, 고정 이득, `exp=22526us`, `gain=1.1228`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q2 | Q-Learning PID | 21:21:57 | `logs/2026-12-11-exp-q2-20cm.csv` | `rmse=1.171cm`, `osc_sd=0.794cm`, `over=6.660cm`, `settle=12.862s`, `kp=0.02199..0.03399, ki=0.00356..0.00436, kd=0.00529..0.01200` (`37회`), `exp=22472us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| B3 | Baseline PID | 21:22:23 | `logs/2026-12-11-exp-b3-20cm.csv` | `rmse=1.478cm`, `osc_sd=1.482cm`, `over=7.783cm`, `settle=12.429s`, 고정 이득, `exp=22579us`, `gain=1.1228`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q3 | Q-Learning PID | 21:22:49 | `logs/2026-12-11-exp-q3-20cm.csv` | `rmse=0.699cm`, `osc_sd=0.539cm`, `over=8.264cm`, `settle=13.229s`, `kp=0.02199..0.03600, ki=0.00356..0.00436, kd=0.00529..0.01200` (`37회`), `exp=22392us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |

## 3. 결과

| 조건 | n | `rmse_ss_cm` (mean ± sd) | `osc_sd_cm` (mean ± sd) | `overshoot_cm` (mean ± sd) | `settling_time_s` (mean ± sd, 14s 상한) | `ss_err_cm` (mean ± sd) | baseline 대비 |
|---|---|---|---|---|---|---|---|
| Baseline PID | 3 | `1.531 ± 0.142` | `1.496 ± 0.077` | `5.586 ± 2.372` | `12.897 ± 0.959` | `-0.159 ± 0.401` | 기준 |
| Q-Learning PID | 3 | `0.991 ± 0.255` | `0.788 ± 0.246` | `5.683 ± 3.185` | `13.151 ± 0.259` | `-0.303 ± 0.645` | **RMSE -35.3% · Osc_SD -47.3% 개선** |

**판정**: **개선** — 사전등재 기준(평균 `rmse_ss_cm` 및 `osc_sd_cm` 감소, `safety_stop != none` 0건)을 모두 충족함. 특히 `rmse_ss_cm`(`1.531 ± 0.142 → 0.991 ± 0.255 cm`)과 `osc_sd_cm`(`1.496 ± 0.077 → 0.788 ± 0.246 cm`) 모두 mean ± sd 구간이 겹치지 않는 수준으로 감소했으며, `±1.5 cm` 목표 오차 대역 안으로 안정 진입함.
**비고**: 전 6회 모두 검출률 `100.0%`, 안전 정지 `none`, `check_log.py --rate 30 PASS` (`30.01 Hz`, `max_gap=33.3 ms`)를 기록함. B1은 14초 내 미정착(`inf`)으로 집계 시 14.0 s 상한을 적용함. `Q-Learning PID`는 `track` 구간에서 `kd`를 `0.01200`까지 자동 상향해 댐핑을 키우고(Q1~Q3 공통), 큰 편차 시 `kp`를 최대 `0.03600`까지 보강하여 정상상태 잔진동을 절반 수준으로 억제함. 검증 영상: `logs/raw/2026-12-11-exp-q1-20cm.jpg` (`19.46 cm`), `logs/raw/2026-12-11-exp-q3-20cm.jpg` (`20.61 cm`).

## 4. 다음

- Phase 5 Q-Learning PID 실물 비교 검증을 완료하고, Phase 6 (ROS 2 Jazzy 6-노드 아키텍처 통합) 진행 여부를 학생과 확정함.
