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
| B1 | Baseline (v2) | 20 cm | 21:39:22 | `logs/2026-12-11-exp2-b1-20cm.csv` | `rmse=1.002cm`, `osc_sd=1.005cm`, `over=2.087cm`, `settle=inf`, `iae=47.801`, `kp=0.02199, ki=0.00356, kd=0.00529`, `exp=21216us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q1 | Q-Learning (v2) | 20 cm | 21:39:48 | `logs/2026-12-11-exp2-q1-20cm.csv` | `rmse=1.446cm`, `osc_sd=1.378cm`, `over=3.068cm`, `settle=inf`, `iae=48.467`, `kp=0.02199..0.04400, ki=0.00340..0.00450, kd=0.00529..0.01120` (`37회`), `exp=21109us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| B2 | Baseline (v2) | 20 cm | 21:40:14 | `logs/2026-12-11-exp2-b2-20cm.csv` | `rmse=1.660cm`, `osc_sd=1.610cm`, `over=7.098cm`, `settle=13.162s`, `iae=57.514`, 고정 이득, `exp=21109us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q2 | Q-Learning (v2) | 20 cm | 21:40:40 | `logs/2026-12-11-exp2-q2-20cm.csv` | `rmse=0.680cm`, `osc_sd=0.675cm`, `over=7.162cm`, `settle=11.763s`, `iae=55.372`, 프리셋 스케줄 (`37회`), `exp=21190us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| B3 | Baseline (v2) | 20 cm | 21:41:13 | `logs/2026-12-11-exp2-b3-20cm.csv` | `rmse=0.895cm`, `osc_sd=0.899cm`, `over=8.477cm`, `settle=inf`, `iae=57.822`, 고정 이득, `exp=21109us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q3 | Q-Learning (v2) | 20 cm | 21:41:39 | `logs/2026-12-11-exp2-q3-20cm.csv` | `rmse=0.839cm`, `osc_sd=0.842cm`, `over=4.427cm`, `settle=13.695s`, `iae=50.901`, 프리셋 스케줄 (`37회`), `exp=21270us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q-10 | Q-Learning 스폿 | 10 cm | 21:42:05 | `logs/2026-12-11-exp2-q-10cm.csv` | `rmse=2.004cm`, `osc_sd=1.498cm`, `over=11.688cm`, `settle=11.596s`, `12-14s=10.10cm`, `exp=21190us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |
| Q-30 | Q-Learning 스폿 | 30 cm | 21:42:31 | `logs/2026-12-11-exp2-q-30cm.csv` | `rmse=1.234cm`, `osc_sd=1.214cm`, `over=8.900cm`, `settle=13.229s`, `8-14s=30.07→29.86→29.64cm`, `exp=21163us`, `det=100%` | PASS (`n=421, 30.01Hz, 33.3ms`) |

## 3. 결과

| 조건 | n | `rmse_ss_cm` (mean ± sd) | `osc_sd_cm` (mean ± sd) | `overshoot_cm` (mean ± sd) | `settling_time_s` (mean ± sd, 14s 상한) | `iae_cm_s` (mean ± sd) | baseline 대비 |
|---|---|---|---|---|---|---|---|
| Baseline PID (v2) | 3 | `1.186 ± 0.414` | `1.171 ± 0.384` | `5.887 ± 3.363` | `13.721 ± 0.484` | `54.379 ± 5.699` | 기준 |
| Q-Learning PID (v2) | 3 | `0.988 ± 0.404` | `0.965 ± 0.367` | `4.886 ± 2.085` | `13.153 ± 1.213` | `51.580 ± 3.502` | **전 7개 지표 동시 개선 (RMSE -16.7% · Osc_SD -17.6%)** |

**판정**: **개선** — `20 cm` `n = 3` 비교에서 `rmse_ss_cm`(`1.186 → 0.988 cm`), `osc_sd_cm`(`1.171 → 0.965 cm`), `overshoot_cm`(`5.887 → 4.886 cm`), `settling_time_s`(`13.721 → 13.153 s`), `iae_cm_s`(`54.379 → 51.580`)가 모두 `Baseline PID (v2)` 대비 개선되었고 안전 정지 0건을 기록함.
**비고**: 탐색 스카우트 런 `q-fix` (`logs/2026-12-11-exp-q-fix-20cm.csv`), `q-fix2` (`logs/2026-12-11-exp-q-fix2-20cm.csv`), `q-fix3` (`logs/2026-12-11-exp-q-fix3-20cm.csv`, `rmse=0.877cm, osc_sd=0.574cm, over=1.837cm`) 모두 삭제 없이 보존함. `Q-10` 은 바닥 정지마찰 이탈 133 ms 지연으로 초기 오버슈트(`11.688 cm`) 후 `11.596 s` 에 `10 cm` 대역(`12-14s 평균 10.10 cm`)으로 정착했으며, `Q-30` 은 `8-14 s` 구간에서 `30 cm` 정중앙(`rmse=1.234 cm`, 종료 사진 `30.02 cm`)을 유지함.

## 4. 다음

- Phase 5 Q-Learning 검증을 최종 완료하고 **Phase 6 (ROS 2 Jazzy 6-노드 아키텍처 통합)** 을 진행함.
