# 성능 평가 지표 정의 (`docs/metrics.md`)

모든 실험 (`logs/experiments/`) 및 최종 보고서에서 동일한 이름으로 사용하는 지표 정의임.

1. **정상상태 오차 RMSE (`rmse_ss_cm`) [cm]**
   - 목표 높이 도달(또는 계단 변경 후 `5.0 s` 경과 시점) 이후 `10.0 s` 유지 구간에서 `sqrt(mean((ref_cm - height_cm)^2))` 로 계산함.
2. **정착시간 (`settling_time_s`) [s]**
   - 목표 높이 계단 입력 시점부터 `|ref_cm - height_cm| <= 1.5 cm` 허용 대역에 진입하여 이후 이탈하지 않는 최초 시각까지의 경과 시간임. 구간 내 정착하지 못하면 `inf` (미정착) 로 기록함.
3. **최대 오버슈트 (`overshoot_cm`) [cm]**
   - 상승 계단 입력에서 `max(0.0, max(height_cm) - ref_cm)` 로 계산함.
4. **유지 구간 진동 표준편차 (`osc_sd_cm`) [cm]**
   - 정상상태 유지 `10.0 s` 구간에서 `height_cm` 의 표본 표준편차 (`sd`) 로 상하 진동 크기를 정량화함.
5. **루프 주기 및 검출 무결성 (`mean_rate_hz`, `max_gap_ms`, `detect_rate_pct`)**
   - `tools/check_log.py --rate 30` 통과 여부 (`PASS` / `VOID`), 평균 제어 주기 [Hz], 최대 샘플 간격 [ms], 유효 공 검출 비율 [%] 로 기록함.
