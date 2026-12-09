### 8-D. Vision-based 1D ball levitation + Q-learning PID + ROS 2 (영상 → 수직 관 내 공 높이 → 팬 PWM)

**좌표 · 단위 (한 번 정하고 바꾸지 않습니다)**
- 영상 좌표 `(u, v)` [px] (해상도 `640×360`, IMX708 `2304×1296` full-FOV 2×2 binned 모드 고정), 관 중심축 높이 `h` [cm] 를 씁니다
- 원점 `h = 0.0 cm` 은 팬 정지 시 탁구공(표준 직경 `4.0 cm`) 중심의 정지 위치이며, 위쪽(개방부, 영상 좌측 방향)이 `+h` 방향입니다. 좌표계 그림은 `docs/frames.md` 에 고정합니다
- 픽셀 `(u, v)` → 높이 `h` [cm] 변환(관 기울기 보정 축 투영 포함)은 `src/sensing/calib.py` 한 곳에만 둡니다. 보정 파라미터는 `src/sensing/calib_params.json` 으로 저장해 커밋합니다

**지표 (`docs/metrics.md` 와 보고서의 표 머리에 같은 이름을 씁니다)**
- 정상상태 오차 RMSE [cm] — 목표 높이 도달 후 유지 `10 s` 구간
- 정착시간 [s] — 계단 목표 변경 후 공 높이가 `±1.5 cm` 대역 안에 머무르기 시작한 시각
- 오버슈트 [cm] — 계단 목표 변경 후 목표 높이를 초과한 최대 편차
- 진동 표준편차 [cm] — 유지 구간 `10 s` 동안 높이의 표준편차 (`sd`)
- 루프 주기 실측 (평균 FPS · 최대 `Δt` [ms]) 및 검출 실패 프레임 비율 [%]

**안전 (STRICT)**
- 팬 PWM 듀티 한계 (`FAN_MIN_DUTY`, `FAN_MAX_DUTY`), 스텝당 최대 듀티 변화량 (`FAN_MAX_SLEW_PER_STEP`), 목표 높이 허용 범위 (`HEIGHT_MIN_CM`, `HEIGHT_MAX_CM`) 는 `hw/limits.py` 에만 둡니다
- 제어 종료 (`SIGINT`, `SIGTERM`, 예외 발생) 시 `finally` 블록에서 반드시 팬 듀티를 `0.0` 으로 내리고 GPIO 를 안전 해제합니다
- 연속 검출 실패가 `LOST_BALL_MAX_FRAMES` 를 넘으면 공이 관 밖으로 이탈했거나 가려진 것으로 간주해 듀티를 안전 정지(`0.0`) 또는 완만 감속시킵니다
- Q-learning 학습은 무작위 실물 팬 구동을 금지하고, 실측 기반 시뮬레이터 (`sim/plant.py`) 에서 사전 학습한 뒤 실물에서는 제한된 이득 범위 (`hw/limits.py`) 안에서만 미세 튜닝 · 검증합니다

**흔한 함정**
- IMX708 기본 `1536×864` 센서 모드는 중앙 크롭이라 관 상단이 잘립니다 → `sensor={"output_size": (2304, 1296)}` 전체 화각 모드를 강제합니다
- 자동 노출 · 자동 화이트밸런스로 주황색 임계가 흔들립니다 → 초기화 후 `AeEnable=False`, `AwbEnable=False` 로 잠그고 실제 노출 · 게인을 로그에 남깁니다 (§4-4)
- 관 외부 배경의 주황색 물체(점퍼선 · 배경 물체) 오검출 → 관 중심선 주변 띠 영역(tube band ROI) 밖의 픽셀은 마스킹 단계에서 제거합니다
- 33 Hz 소프트웨어 PWM 지터로 공이 상하 진동합니다 → DMA 기반 하드웨어 타이밍 PWM (`pigpiod`, GPIO12) 또는 하드웨어 PWM 을 쓰고 주파수를 고정합니다
- 배터리 전압 강하로 고정 듀티에서 공이 서서히 가라앉습니다 → 평형 듀티 Feedforward + Anti-windup 적분항(`Ki`)으로 보상하고, 목표 변경 시 미분 킥을 막기 위해 측정치 변화율(저역통과필터 적용)로 미분항(`Kd`)을 계산합니다

**로그 필드 (최소)**: `t, tick, u_px, v_px, detected, height_cm, ref_cm, err_cm, duty, clipped, kp, ki, kd, proc_ms`
