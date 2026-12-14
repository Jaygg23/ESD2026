# Vision-Based Ball Levitation System — 임베디드시스템설계 2026-2 기말 프로젝트

카메라로 수직 아크릴 관 안의 탁구공 높이를 측정하고, 팬 PWM 을 제어해 사용자가 입력한 목표 높이 (10 ~ 40 cm) 에 공을 띄워 유지하는 Raspberry Pi 프로젝트입니다.
이 저장소는 강의 템플릿 (esd2026-starter) 의 구조 (규칙 파일 · 인수인계 · 회의록 · 프롬프트 기록) 를 따라 AI 코딩 에이전트와 함께 진행한 과정과 결과물을 담고 있습니다.

- 튜토리얼: https://yongsoojoo.github.io/esd2026-agent-workflow/
- 템플릿: https://github.com/yongsoojoo/esd2026-starter

## 프로젝트 설명

**목적**
- 영상으로 공 높이를 실시간 측정하는 폐루프 제어 (Raspberry Pi 3, Pi Camera Module 3, DC 팬 `GPIO12` PWM, 제어 주기 50 Hz)
- Feedforward + PID 제어기에 Q-learning 기반 이득 튜닝을 적용
- 제어 구조를 ROS 2 노드로 통합하고 git 으로 형상 관리

**결과물**
- 제어 · 센싱 · 학습 · 시뮬레이터 코드와 시험 (`src/`, `sim/`, `tests/`)
- ROS 2 통합: 노드 6 개 + 호스트 브리지 (`src/ros2_ball_levitation/`)
- 실험 기록과 측정 로그 (`logs/`), 최종 보고서 (`docs/report.md`)
- 실물 결과 요약: 10 · 20 · 25 cm 는 정상상태 RMSE 1.5 cm 이내, 30 ~ 40 cm 는 목표 미달. 수치와 한계는 보고서 참조

**실행**
```
python3 src/ctrl/run_pid.py --loop --duration 15      # 목표 높이를 입력해 팬 제어 (장치 옆에서)
python3 src/ctrl/run_pid.py --target 20 --dry-run     # 팬 없이 시뮬레이션
scripts/ros_mission.sh <목표cm> <초> [--sim]           # ROS 2 스택 (--sim 이면 팬 미구동)
for t in tests/test_*.py; do python3 $t; done          # 시험
```
평가 당일 절차는 `docs/eval-day-checklist.md` 에 있습니다. 팬을 구동하는 명령은 전원 차단 스위치를 손 닿는 곳에 두고 실행합니다.

## 왜 프롬프트를 전부 기록하나요

세션을 닫을 때 에이전트가 회의록을 쓰고, 그 회의록의 「프롬프트 기록」 에 **학생이 입력한 프롬프트를 전부 원문 그대로** 옮깁니다.
이렇게 남긴 프롬프트는 나중에 「학생이 프롬프트로 논의를 어떻게 끌어갔는가」 를 분석하는 자료가 됩니다 — 계획을 먼저 요구했는지,
근거를 물었는지, 질문으로 방향을 바꿨는지, 에이전트의 가정을 잡아냈는지. 결과물만으로는 알 수 없는 과정을 사후에 분석하고
다음 프로젝트의 개선안을 도출하는 것이 이 형상관리의 목적입니다.

## 빠른 시작

1. GitHub 에 저장소를 만들고 템플릿의 구조를 이식했습니다. 공개 범위와 지도교수 · 조교 초대는 강의 공지를 따릅니다
2. 노트북과 Raspberry Pi 가 같은 `main` 이력을 씁니다 (노트북에서 push, Pi 에는 반영)
3. `AGENTS.md` §0 을 채우고, `topics/` 의 주제 파일 형식을 따라 자기 주제 (vision-based ball levitation) 의 규칙을 §8 에 직접 작성했습니다. 이것이 규칙 r0 입니다
4. 쓰는 에이전트 도구가 규칙을 읽는지 확인합니다 (아래 「규칙 적재 확인」)
5. 세션은 아래 「세션 시작 프롬프트」 로 열고, 닫을 때는 `/session-close` 를 씁니다

## 폴더 구조

```
AGENTS.md                    규칙 원본 — 에이전트가 읽습니다
handoff.md                   다음 세션의 단일 진입점 — 세션 끝마다 덮어씁니다
CLAUDE.md                    Claude Code 용: "@AGENTS.md" 한 줄
.claude/commands/session-close.md Claude Code 용 세션 종료 명령 (/session-close)
topics/                      주제별 규칙 예시 — 하나를 골라 AGENTS.md §8 에 붙여 넣습니다 (이 프로젝트의 규칙은 §8-D)
docs/meeting-notes/          회의록 (TEMPLATE.md) — 세션 종료 때 에이전트가 작성합니다
docs/ai-usage.md             AI 사용 기록 (필수)
docs/retrospective.md        프롬프트 회고
docs/writing-guide.md        보고서 작성 가이드
docs/report.md               최종 보고서
logs/experiments/            실험 기록 (TEMPLATE.md) — 로그 CSV 는 logs/ 아래에 둡니다
hw/limits.py                 구동기 한계 상수 — 이 값들은 이 파일에만 둡니다
tools/check_log.py           로그 무결성 검사 (샘플 수 · 간격 · tick)
tools/prompt_stats.py        회의록 「프롬프트 기록」 통계 — 회고 때 씁니다
src/ctrl/                    PID 제어기 · 실행 스크립트 · 목표별 이득 프로필
src/sensing/                 공 검출 · 픽셀 → 높이 보정
src/rl/                      Q-learning 이득 튜너와 Q 테이블
src/ros2_ball_levitation/    ROS 2 노드 · 호스트 브리지
sim/  hw/  tests/  scripts/  시뮬레이터 · 구동기 드라이버 · 시험 · ROS 실행 스크립트
```

## 도구별 설정

| 도구 | 읽는 파일 | 이 저장소에서 할 일 |
|---|---|---|
| **Claude Code** | `CLAUDE.md` (→ `@AGENTS.md` 로 원본을 불러옴) | 없음 |

## 규칙 적재 확인 (양성 대조)

「규칙 파일을 만들었다」 와 「에이전트가 그 파일을 읽었다」 는 다릅니다. 새 세션을 열고 이렇게 묻습니다.

> 파일을 새로 열지 말고, 이미 받은 지시만으로 답해 줘. AGENTS.md §3 의 1 번 조항 제목은 무엇이야?

도구 호출 (파일 읽기) 없이 「구동 명령은 사람 입회 하에」 라고 답하면 적재된 것입니다. 파일을 읽으러 가거나 모른다고 하면
적재되지 않은 것이므로 설정을 다시 확인합니다 (Claude Code `/memory`).

## 세션 시작 프롬프트

> handoff.md 와 지난 세션 이후의 git log 를 읽고, 다음 작업을 계획 (목표 / 단계 / 검증 방법) 으로 보고해 줘. 승인 전에는 착수하지 마.

세션을 닫을 때는 Claude Code 에서 `/session-close` 를 입력합니다. 다른 방법으로는 이렇게 요청합니다.

> AGENTS.md §1-3 의 종료 절차대로 세션을 닫아 줘. 회의록의 프롬프트 기록에는 이번 세션의 내 프롬프트를 전부 원문 그대로 옮기고, 시각은 date 로 읽어.

에이전트가 쓴 회의록은 반드시 직접 검토합니다 — 프롬프트가 빠지지 않았는지, 시각이 실측값인지, 결정자가 적혀 있는지 봅니다.

## 회의록 보기 — Obsidian

저장소 폴더를 [Obsidian](https://obsidian.md) 의 vault 로 열면 회의록 · 실험 기록 · handoff 를 링크와 백링크로 오가며 볼 수 있습니다.
설정 → Files and links 에서 **Use [[Wikilinks]] 를 끄면** 표준 Markdown 링크로 저장되어 GitHub 에서도 링크가 깨지지 않습니다.
Obsidian 이 만드는 `.obsidian/` 폴더는 `.gitignore` 에 들어 있습니다.

## 라이선스

- 문서 (Markdown · HTML 의 본문) 는 [CC BY 4.0](LICENSE-docs), 코드 (Python · CSS · JavaScript · 설정 파일) 는 [MIT](LICENSE) 입니다. Copyright (c) 2026 Yongsoo Joo
- `AGENTS.md` 머리말의 「유래」 줄과 위의 템플릿 링크로 출처를 표시합니다
