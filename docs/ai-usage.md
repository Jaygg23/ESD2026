# AI 사용 기록

이 파일은 **필수**입니다 (`AGENTS.md` §6-3). 에이전트와 일한 세션마다 한 줄을 추가합니다. 보고서의 「AI 사용 고지」 는 이 표에서 만듭니다.
세션 종료 절차 (`/session-close`) 에서 에이전트가 초안을 추가하고, 학생이 「검토한 범위」 를 직접 고칩니다. 항목은 「~함」 체로 적습니다.

- **한 일**: 에이전트가 만든 것 · 고친 것 · 조사한 것 (파일 이름이나 커밋으로)
- **학생이 검토한 범위**: 직접 읽고 확인한 부분. 「전부 검토」 처럼 쓰지 말고 무엇을 어떻게 확인했는지 적습니다
  (예: 「`ctrl/pid.py` 를 읽고 시뮬레이터 계단응답으로 확인함」, 「표 2 의 수치를 로그와 대조함」)
- 에이전트가 틀린 것을 학생이 잡았다면 그것도 적습니다 — 그 기록이 다음 규칙 개정의 근거가 됩니다

| 날짜 | 도구 · 모델 | 한 일 | 학생이 검토한 범위 | 회의록 |
|---|---|---|---|---|
| 2026-12-09 | Antigravity · Gemini 4 | `esd2026-starter` 이식(`AGENTS.md`, `hw/limits.py`), Pi OpenCV·Docker·ROS2 Jazzy 설치, `hw/fan_pwm.py` · `src/sensing/calib.py` · `src/sensing/vision.py` 작성 및 `30.01 Hz` 비전 정적 로그(`check_log.py` PASS) 검증, `Jaygg23/ESD2026` 생성·연동함 | 카메라 실시간 촬영 및 `docs/vision_calib_overlay.jpg` 눈금 오버레이를 육안 확인하고 `Jaygg23` GitHub 로그인·연동을 확인함 | `docs/meeting-notes/2026-12-09-1245-kickoff-and-vision.md` |
| 2026-12-12 | Claude Code · Claude Sonnet 5.5 | 보정표 · 이득 프로필 · 실험 A/B 분석, ROS 2 6 노드 + 호스트 브리지 구현 · 시험, 보고서 초안(`docs/report.md`), 회의록 · handoff 작성 | 실물 구동을 직접 실행 · 육안 확인하고 이득 후보를 선택함. 에이전트가 틀린 것 (분석 구간 오류로 ROS sd 오보고) 은 정정 기록 (`fec034d`). 보고서 · 코드 검토 범위는 검토 후 기입 | `docs/meeting-notes/2026-12-12-2102-phase5-6-tuning-ros.md` |
