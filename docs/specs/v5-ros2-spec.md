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
- Pi 도커 통합 (`logs/2026-12-12-ros_*-sim.csv`, 15 s, 마지막 8 s): 6 노드 기동 · 토픽 흐름 · `done` 종료 · 로그 기록 정상.

| 목표 | 평균 [cm] | sd | RMSE | 비고 |
|---|---|---|---|---|
| 20 | 19.63 | 2.20 | 2.23 | 시뮬레이터, 외란 없음 |
| 30 | 30.28 | 1.03 | 1.07 | 12 s 런 |
| 35 | 34.44 | 3.62 | 3.67 | |
| 40 | 39.47 | 3.28 | 3.32 | |

- 파이프라인 지연 (표본 전송 → 명령 도착, 호스트 측정): 평균 약 12 ms, p95 약 10 ~ 12 ms, 최대 약 105 ms (기동 직후 1 회 부근).
- **한계 (측정에 근거)**: 외란이 없는 같은 시뮬레이터에서 인메모리 (`run_pid` 와 같은 순서) 는 sd ≈ 0 인데 ROS 스택은 sd 1 ~ 3.6 cm. 추가 지연 (약 0.6 tick @ 50 Hz) 과 지터가 제어 성능을 떨어뜨리는 것으로 보임 (원인 확정 아님, 제거 실험 안 함). 따라서 **실물 성능은 `run_pid.py` 보다 나쁠 가능성이 높고 아직 측정하지 않음.** 평가 당일 기본 경로는 `run_pid.py`.

## 7. 남은 일 (사람이 장치 옆에서)
1. 실물 1 회 시험: `scripts/ros_mission.sh 20 15` (낮은 높이부터), 정상이면 보일 동작 = 공이 20 cm 로 올라가 머무름, 15 s 후 팬 정지. 중단 기준 = 공이 관 위로 나가려 하거나 큰 진동.
2. 같은 조건에서 `run_pid.py` 와 n = 3 비교 (RMSE, 마지막 8 s).
