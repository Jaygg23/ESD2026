# AI 사용 기록

이 파일은 **필수**입니다 (`AGENTS.md` §6-3). 에이전트와 일한 세션마다 한 줄을 추가합니다. 보고서의 「AI 사용 고지」 는 이 표에서 만듭니다.
세션 종료 절차 (`/session-close`) 에서 에이전트가 초안을 추가하고, 학생이 「검토한 범위」 를 직접 고칩니다. 항목은 「~함」 체로 적습니다.

- **한 일**: 에이전트가 만든 것 · 고친 것 · 조사한 것 (파일 이름이나 커밋으로)
- **학생이 검토한 범위**: 직접 읽고 확인한 부분. 「전부 검토」 처럼 쓰지 말고 무엇을 어떻게 확인했는지 적습니다
  (예: 「`ctrl/pid.py` 를 읽고 시뮬레이터 계단응답으로 확인함」, 「표 2 의 수치를 로그와 대조함」)
- 에이전트가 틀린 것을 학생이 잡았다면 그것도 적습니다 — 그 기록이 다음 규칙 개정의 근거가 됩니다

| 날짜 | 도구 · 모델 | 한 일 | 학생이 검토한 범위 | 회의록 |
|---|---|---|---|---|
| 2026-12-09 | Claude | `esd2026-starter` 이식(`AGENTS.md`, `hw/limits.py`), Pi OpenCV·Docker·ROS2 Jazzy 설치, `hw/fan_pwm.py` · `src/sensing/calib.py` · `src/sensing/vision.py` 작성 및 `30.01 Hz` 비전 정적 로그(`check_log.py` PASS) 검증, `Jaygg23/ESD2026` 생성·연동함 | 카메라 실시간 촬영 및 `docs/vision_calib_overlay.jpg` 눈금 오버레이를 육안 확인하고 `Jaygg23` GitHub 로그인·연동을 확인함 | `docs/meeting-notes/2026-12-09-1245-kickoff-and-vision.md` |
| 2026-12-12 | Claude Code · Claude Sonnet 5.5 | 보정표 · 이득 프로필 · Q-learning A/B · 10~40 cm 확증 분석, ROS 2 6 노드 + 호스트 브리지 구현 · 시험, 보고서 초안(`docs/report.md`), 회의록 · handoff 작성 | 학생이 실물 구동을 직접 실행 · 육안 확인하고 이득 후보를 선택함. 에이전트가 틀린 것: 분석 구간에 정지 후 낙하를 포함해 ROS 시뮬레이터 sd 를 부풀려 보고 → 정정 (`fec034d`); 재식별 모델 v6 는 학생이 「직전이 더 좋다」 로 잡아 폐기 | `docs/meeting-notes/2026-12-12-1716-tuning-q-learning-ros.md` |
| 2026-12-14 | Claude Code · Claude Sonnet 5.5 | 사용하지 않은 도구 파일 정리 · README 재작성, 교수님 형식에 맞춰 회의록 · ai-usage · `docs/retrospective.md` 재작성 (12-12 프롬프트를 대화 로그에서 다시 옮김), 12-09 도구 기록 정정; 오후: 미분 필터 시험 (테스트 파라미터 · Pi 실행 42 런 · 결과 기록), 성능 명세 초안 (`docs/specs/v6-performance-spec.md`), AGENTS §3-1 r5 개정 | 학생이 정리 대상 · 복원 범위 · 정정 사항을 직접 결정함. 프롬프트 기록의 빠졌던 부분을 대화 로그로 채웠음 (기존 문장은 고치지 않음); 오후 시험은 학생이 실행을 지시하고 두 번째 비교 (15 런) 를 직접 실행함. 결과 해석과 명세 채택은 학생이 결정함 (명세는 확정 아님) | `docs/meeting-notes/2026-12-14-1351-repo-cleanup-and-records.md` |
| 2026-12-15 | Claude Code · Claude Sonnet 5.5 | 시연장 재측정과 30 ~ 40 cm 개선 탐색 (후보 28 종 시험 · 실행 · 분석), 프로필 키 확장 · 파이 환경 기록 코드, 5 바퀴 확증 (n = 5) · 마지막 비교 · Q-learning 켬/끔 시연장 비교 (n = 3) · 보고서 §5 보강, 실험 기록 · 보고서 §4.1 · 명세 검증 결과 작성 · 최종 점검 | 학생이 장치 옆에서 입회해 실행을 지시하고 결과 해석 · 적용 여부를 결정함. 눈으로 확인한 결과를 로그와 대조했고 (3 바퀴), 에이전트의 지표 구간 정정을 확인함 | `docs/meeting-notes/2026-12-15-1047-demo-site-tuning.md` |
