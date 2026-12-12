# v5 ROS 2 통합 명세 (phase 6) — rev 1, 2026-12-12

## 1. 목표 · 범위
- 과제 필수 항목 「ROS 2 노드 구조로 통합」 을 충족함. 기존 제어 코드 (`pid.py` · `q_tuner.py` · `vision.py`) 를 그대로 재사용하고 ROS 노드는 얇은 래퍼로 둠 (`src/ros2_ball_levitation/`).
- 하드웨어 안전 규칙은 그대로 `hw/limits.py` · `hw/fan_pwm.py` 에 있음 (듀티 한계 · 슬루율). ROS 쪽에는 상수 복제를 두지 않음.
- 비목표: 성능 개선 (phase 5 가 기준). 기존 `run_pid.py` 는 유지되며 평가 당일 기본 경로임.

## 2. 구조 (결정: 2026-12-09 학생 승인 「Docker `ros:jazzy-ros-core` + 호스트 저지연 브리지」)
```
 Pi 호스트 (Python 3.13)                      Docker  ros:jazzy-ros-core (--network host, repo 를 /ws 에 읽기 전용 마운트)
 ┌────────────────────────────┐   UDP 5601    ┌───────────── process "sense" ───────────────┐
 │ host_bridge.py             │ ───────────►  │ vision_node → /ball/raw → estimator_node    │
 │  카메라 + 검출 (cv2)       │               │        → /ball/state → supervisor_node      │
 │  FanPWMDriver (lgpio)      │   UDP 5602    ├───────────── process "control" ─────────────┤
 │  watchdog 0.2 s            │ ◄───────────  │ controller_node ⇄ q_tuner_node              │
 └────────────────────────────┘               │ fan_driver_node  (/fan/duty_cmd → UDP)      │
                                              └─────────────────────────────────────────────┘
```
- 6 노드: `vision_node`, `estimator_node`, `controller_node`, `q_tuner_node`, `fan_driver_node`, `supervisor_node`.
- 호스트 브리지를 두는 이유: 카메라 (`picamera2` · `cv2`) 와 GPIO (`lgpio`) 는 호스트에만 있고 ros-core 이미지에는 `cv2` 가 없음. 브리지는 `--sim` 이면 플랜트 시뮬레이터로 대체되어 팬 없이 전체 스택을 시험할 수 있음.
- 두 프로세스로 나눈 이유: 한 프로세스에 6 노드를 넣으면 Pi 3 의 한 코어가 100 % 포화되어 명령 지연이 평균 128 ms 까지 커짐. 둘로 나누자 평균 약 12 ms.

## 3. 토픽 (모두 `std_msgs`, 별도 빌드 불필요)
| 토픽 | 형식 | 내용 | 발행 → 구독 |
|---|---|---|---|
| `/ball/raw` | Float64MultiArray | t, tick, detected, height_cm, proc_ms, applied_duty | vision → estimator |
| `/ball/state` | Float64MultiArray | t, tick, detected, height_cm, h_est, v_est, applied_duty | estimator → controller, supervisor |
| `/control/target` | Float64 (transient_local) | 목표 높이 [cm] | supervisor → controller |
| `/control/debug` | Float64MultiArray | t, tick, err, u_cmd, mode, kp, ki, kd, ref, h_est, v_est | controller → q_tuner, supervisor |
| `/tuner/gains` | Float64MultiArray | kp, ki, kd | q_tuner → controller |
| `/fan/duty_cmd` | Float64MultiArray | t, duty | controller → fan_driver |
| `/safety/estop` | String (transient_local) | 정지 사유 (`done` 포함) | supervisor → controller, fan_driver |

## 4. 안전 (이중)
1. `supervisor_node`: `over_height` (`HEIGHT_MAX_CM`), `lost_ball` (`LOST_BALL_MAX_FRAMES`), `stall_timeout` (`STALL_TIMEOUT_S`) — `run_pid.py` 와 같은 조건 (`core.py::SupervisorCore`, 시험으로 양성 대조 확인). 정지 시 `/safety/estop` → controller 는 0 출력, fan_driver 는 estop 명령 3 회 전송.
2. 호스트 `watchdog`: 명령이 0.2 s 없으면 팬 0 으로 래치 (ROS 스택이 죽어도 팬이 멈춤). 브리지 종료 시 (`SIGTERM` · `SIGINT` · 예외) `finally` 에서 팬 0 + GPIO 해제.
3. 듀티 한계 · 슬루율은 호스트 `FanPWMDriver` 가 강제 (ROS 쪽 명령이 무엇이든).

## 5. 실행
```
scripts/ros_mission.sh <목표cm> <시간s> [--sim] [--no-q] [--pick 35=3,40=3]   # Pi 호스트에서
```
`--sim` 없이 실행하면 팬이 돌므로 **장치 옆에서 전원 스위치를 잡은 상태에서만** (AGENTS §3-1). 목표별 이득은 `gain_profiles.json` 을 `run_pid.py` 와 같은 규칙으로 적용함.

## 6. 검증 결과 (2026-12-12, 시뮬레이터 모드 — 팬 미구동)
- 단위 시험 `tests/test_ros_core.py`: 프로토콜 왕복 · 잘못된 크기 거부, 인메모리 6 노드 사슬이 20 · 30 · 35 · 40 cm 를 유지 (마지막 5 s 평균 오차 < 1 cm, sd < 1 cm), Q 튜너가 프로필대로 켜짐 / 꺼짐, 감독자 3 가지 정지 + 정상 종료, 호스트 watchdog 트립 · 래치. 양성 대조 포함.
- Pi 도커 통합 (`logs/2026-12-12-ros_*-sim-v2.csv`, 15 s, 시뮬레이터 모드 — 팬 미구동, `scripts/ros_sim_eval.sh`): 6 노드 기동 · 토픽 흐름 · `done` 종료 · 로그 기록 정상. 유지 구간 = 정지 (`done`) 직전 8 s.

| 목표 | 평균 [cm] | sd | RMSE |
|---|---|---|---|
| 20 | 19.98 | 0.06 | 0.06 |
| 30 | 29.97 | 0.11 | 0.12 |
| 35 | 35.04 | 0.15 | 0.15 |
| 40 | 39.95 | 0.23 | 0.24 |

- 같은 시뮬레이터의 인메모리 기준 (`run_pid` 순서, 지연 없음): sd 0.06 / 0.14 / 0.25 (20 / 35 / 40 cm) → ROS 스택이 같은 수준으로 유지함.
- 파이프라인 지연 (표본 전송 → 명령 도착, 호스트 측정, 프로세스 코어 고정 · nice 적용 후): 평균 약 10 ms, p95 약 10 ~ 12 ms, 최대 약 21 ~ 55 ms (기동 직후). 코어 고정 전 평균 약 12 ms, 최대 약 105 ms. 한 프로세스에 6 노드를 모두 넣었을 때는 CPU 한 코어가 100 % 포화되어 평균 128 ms.
- 인메모리 시험에서 명령을 1 tick (20 ms) 더 늦춰도 sd 는 0.08 / 0.25 / 0.38 cm 로 작음 → 현재 지연 수준은 성능에 큰 영향이 없음 (시뮬레이터 기준). 이에 따라 계획했던 「홉 줄이기」 「지연을 제어기 모델에 반영」 은 하지 않음.
- **정정 기록**: 같은 날 앞선 보고에서 「ROS 스택 sd 1 ~ 3.6 cm, 지연 때문에 성능이 떨어짐」 이라고 한 것은 오류였음. 분석 창이 `done` 이후의 팬 정지 낙하 (공이 바닥으로 떨어지는 구간) 를 포함해서 생긴 계측 오류이며, 정지 직전만 보면 위 표와 같이 sd 0.06 ~ 0.23 cm 임. 해당 로그 4 개 (`...-sim.csv`) 는 삭제하고 정정한 로그로 교체함.
- 실물 성능은 아직 측정하지 않음 (실제 카메라 · 팬 · 외란에서 `run_pid.py` 와 같은지는 미확인). 평가 당일 기본 경로는 `run_pid.py` 로 두고 ROS 경로는 아래 시험을 통과한 뒤에 사용.

## 7. 남은 일 (사람이 장치 옆에서)
1. 실물 1 회 시험: `scripts/ros_mission.sh 20 15` (낮은 높이부터), 정상이면 보일 동작 = 공이 20 cm 로 올라가 머무름, 15 s 후 팬 정지. 중단 기준 = 공이 관 위로 나가려 하거나 큰 진동.
2. 같은 조건에서 `run_pid.py` 와 n = 3 비교 (RMSE, 마지막 8 s).
