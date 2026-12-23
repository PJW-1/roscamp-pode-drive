# 비상정지 브리지 · 화면(`feat/e-stop-bridge-web`) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 브리지가 `/safety/estop`을 받아 정지를 DB에 기록하고(PAUSE · `ESTOP` 줄), 정지 중이거나 값을 모를 때 [작업 시작]과 마감 종료의 RUN 복원을 막으며, 관리 명령 outbox로 해제를 보내고, 관리자 화면에 [비상정지] 버튼과 최소 비상조치 판을 둔다.

**Architecture:** 판단은 ROS를 모르는 새 모듈 `core/estop.py`(정지 값 · 기록)와 기존 core 함수(`set_run_mode` · `_finish` · `place_command` · `record_reply`)에 둔다. 브리지 노드는 토픽 값을 메모리(`EStopState`)에 먼저 넣고, DB 쓰기는 지금 1초 확인(`RunModeSender._tick`)에 붙인다. 해제 접수는 같은 `run_state` 잠금 아래 그 정지의 기록을 먼저 보장한다(빠른 해제에서 기록이 빠지지 않게). 웹은 같은 `EStopState`를 읽어 거절 · 스냅샷 · `work_state`에 쓰고, 화면 판단은 `admin/state.js` 순수 함수로 떼어 시험한다.

**Tech Stack:** Python 3.12 · rclpy · FastAPI · psycopg 3(`psycopg_pool`) · PostgreSQL 16 · 바닐라 ES 모듈(화면) · pytest · 헤드리스 브라우저 시험(`test/run_headless.sh`).

**Spec:** `docs/superpowers/specs/2026-12-15-sprint7-estop-design.md` v0.2 (4장 전부, 5-2 · 5-3, 6장, 8-1, 8-2 복제 정리 한 줄, 9장 차례 5, 10장 DB · 브리지 core · 화면 줄과 v0.2 시험 넷). 설계 v0.2와 이 계획이 다른 곳(`--estop-url` 표기, G-1 순서, 4-3 해제 트랜잭션, `[중단]` 시험 소속)은 Task 12에서 설계를 고친다.

**기준 코드:** worktree `/home/ane/dev_ws/roscamp-work`, `dev` `98aba33`(PR #82 시험 모드 병합 커밋). 코드는 `cbc8583`과 같으므로 **줄 번호는 `cbc8583` = `98aba33` 기준**이다. 읽기는 `git -C /home/ane/dev_ws/roscamp-work show 98aba33:<경로>`. 마감 보완 PR 1(`feat/sprint7-close-followup`)이 먼저 병합되므로 그 PR이 바꾼 `state.js` · `app.js` · `words.js` · `close_view.py` · `test_close.py` · `test_web.py` 줄은 Task 0에서 다시 적는다.

**브랜치:** `feat/e-stop-bridge-web`. 같은 worktree `/home/ane/dev_ws/roscamp-work`에서 `git switch -c feat/e-stop-bridge-web origin/dev`로 만든다(빌드 링크 `~/iponic_ws/src/roscamp-repo-2`가 이 worktree를 가리킴). PR #82 · #73 · 마감 보완 PR 1 병합 뒤. **리뷰:** 주문·운영 관제 담당(사용자) 자체 리뷰. `ci-ros` 라벨은 사용자가 붙임(에이전트는 붙이지 않음).

**계획 판:** v0.2 (2026-12-17)

## Global Constraints

- 문서 · 화면 글은 한국어. 화면 글에 내부 이름(fleet, central, bridge, DB, ESTOP, HELD, PAUSE, UUID, 날 코드)을 쓰지 않는다. 설계 6장의 바꿈말 "비상정지 장치" · "비상정지" · "주문 처리 보류" · "서비스 정지" · "관제"를 쓴다. 화면 시험은 최종으로 그려지는 글(뒤에 붙는 "다시 누르세요." · 괄호 코드 포함)까지 본다.
- contract는 `"1.10"` 그대로이고 판을 올리지 않는다. 이 PR은 1.10에 이미 있는 `EStop.msg` · `EStopRelease.srv` · `RobotStatus.lock` · 키 `estop` · `estop_release`만 쓴다. 이름 · QoS는 `contract.name(...)` · `contract.qos(...)`로 읽는다(IR-01). 인터페이스를 바꿔야 할 일이 생기면 멈추고 "사용자 확인 필요"로 보고한다.
- 명세는 코드보다 먼저(IR-91): 명세 3.1을 Task 0에서 고친다.
- `estop_lock_*` · `LOCK_RELEASED` · F-36 ① · 시험 6(결정 1 묶음)은 이 계획의 Task에 넣지 않는다(끝 메모).
- 정지 값을 **모를 때**는 DB에 쓰지 않는다. 모름의 효과는 [작업 시작] 거절, 해제 접수 거절, 마감 종료 PAUSE 유지뿐이다(설계 4-1 · 4-2 · 8-1). core 함수의 정지 값 인자 기본값은 늘 "모름"(안전한 쪽)이다.
- 비상정지 주소는 ROS 매개변수 `estop_url`(예 `-p estop_url:=http://<PC>:8100/estop`) 하나로 쓴다(사용자 결정 4, 12-17). estop 노드 기본 포트는 8100.
- C-14(DB 계정 · GRANT)가 `dev`에 없으면 필요한 권한은 es04에 두고, 서비스 계정 확인은 "미검증"으로 남겨 C-14 담당(TT-77)에게 넘긴다(사용자 결정 6, Q-25 결정 추가 6).
- 실제 실행에는 비상정지 발행기를 하나만 띄운다(대역과 실제 estop 노드를 함께 띄우지 않음, 사용자 결정 1). 대역을 고르는 실행 인자 · `estop_required` 전달은 다른 PR: `feat/e-stop-node`.
- 브리지 시험은 모듈 맨 위에서 `rclpy` · `fleet_interfaces`를 가져오지 않는다(CI pytest는 ROS 없이 돎). ROS가 필요한 시험 파일은 지금처럼 `pytest.importorskip("rclpy")` **뒤에서** ROS 메시지(`EStop` · `EStopRelease` · `Time`)를 가져온다. ROS 없는 파일(`test_estop.py` · `test_mode_switch.py` · `test_admin_commands.py` · `test_close.py` · `test_run_mode.py`)은 `service_bridge.core.*`만 가져온다.
- 시험 fixture는 기존 이름만 쓴다: `conn` · `conn2` · `pool` · `pool2` · `conn_factory` · `seeded`(관리자 계정은 `seeded["accounts"]["admin"]`, `test_close.py`는 그 값을 주는 `admin` fixture). `admin_id` fixture는 없다.
- 빌드: `cd ~/iponic_ws && colcon build --packages-select service_bridge`(`--symlink-install` 쓰지 않음).
- 실시간 ROS 시험: `ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DISCOVERY_SERVER` 해제. 도메인 6은 실운영이라 쓰지 않는다.
- 시험 명령(모두 `cd /home/ane/dev_ws/roscamp-work`에서):
  - 브리지 한 파일: `source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash && source ~/venv/iponic/bin/activate && export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_DISCOVERY_SERVER; IFP_PG_DSN=service=ifp_test_admin PYTHONPATH=pc/fleet_core:pc/service_bridge:$PYTHONPATH python -m pytest pc/service_bridge/test/<파일> -q -rs` (아래 "브리지 시험 `<파일>`"은 이 명령)
  - 브리지 전체(약 6.5분, 두 pytest를 동시에 돌리지 않음): 위 명령에서 `pc/service_bridge/test/<파일>` 대신 `pc/service_bridge/test`
  - **ROS 없는 CI와 같은 실행**(마지막 Task, 수집만이 아니라 실제로 돌림): `env -i HOME="$HOME" PATH=/usr/local/bin:/usr/bin:/bin IFP_PG_DSN=service=ifp_test_admin bash --noprofile --norc -c 'source ~/venv/iponic/bin/activate && cd /home/ane/dev_ws/roscamp-work && PYTHONPATH=pc/fleet_core python -m pytest pc/service_bridge/test -q -rs'` → 실패 0, rclpy 파일은 skip. `IFP_PG_DSN`이 없으면 `conftest.py:24-28`이 코드 2로 끝나므로 반드시 넣는다(CI `ci.yml:131`과 같은 뜻).
  - 주문 DB: `source ~/venv/iponic/bin/activate && IFP_PG_DSN=service=ifp_test_admin python -m pytest design/db/tests -q`
  - 화면: `cd pc/service_bridge/service_bridge/web/static && bash test/run_headless.sh` → "결과: 통과 N · 실패 0" (`node --test`는 쓰지 않음)
  - ruff: `uvx "ruff==0.17.6" check <바뀐 py 파일>` 새 지적 0
- 커밋: 경로를 적어 `git add`(`git add -A` · `commit -a` 금지). 끝 줄 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. `docs/설계/*` · `docs/superpowers/*` · `interfaces/*` · `design/db/*.dbml`을 만지는 커밋은 훅(spec-reviewer · decision-scout → `--mark`)을 거치므로 그 Task는 "커밋은 컨트롤러가 함"이다.
- `dev` 병합은 PR merge commit으로만. push · PR 만들기는 사용자 확인 뒤.
- 짧은 교육 프로젝트다. 설계에 없는 장치 · 경우별 설계를 더하지 않는다. 설계가 비운 곳은 기존 코드의 원칙을 따르고 "(계획 판단)"으로 표시했다.

## Review Focus

1. 브리지가 켜졌는데 estop 노드도 대역도 없음(값 모름) → [작업 시작]은 화면에서 꺼지고 API는 409 `ESTOP`(`detail.estop=UNKNOWN`), 해제도 409 `ESTOP`, 마감을 확정 · 취소해도 RUN으로 돌아가지 않는다. DB에는 아무 줄도 쓰지 않는다. (Task 3 `test_run_rejected_while_estop_unknown`, Task 5 `test_release_rejected_while_unknown`, Task 6 `test_close_finish_pause_by_value`, Task 2 `test_unknown_writes_nothing`)
2. 정지 → 해제가 첫 기록보다 빠름(첫 틱이 잠금 대기로 실패) → 해제 접수 트랜잭션이 같은 `run_state` 잠금 아래 그 `stamp`의 `ESTOP` 줄과 PAUSE를 먼저 쓰므로 `ESTOP_RELEASE`만 남는 일이 없다. (Task 5 `test_release_after_failed_first_tick_keeps_estop_row`, `test_release_from_run_commits_pause_and_outbox_together`)
3. 정지 → 해제 → 새 정지 사이에 해제 요청의 답이 늦어 다시 보냄 → 다시 보낼 때도 접수 때 고정한 `payload.stamp`만 쓰므로 앞 정지의 해제가 새 정지를 풀지 못한다. 무응답이면 같은 키 · 같은 `stamp`로 정확히 다섯 번. (Task 5 `test_release_resend_uses_stored_stamp`, `test_release_unanswered_five_times_is_unconfirmed`)
4. 같은 정지 값이 매초 · 브리지 재시작 · estop 노드 재시작으로 다시 옴, 그리고 정지 중 시험 ↔ 정상 전환이 겹침(바꾸기 직전에 옛 묶음을 잡은 틱, 옛 DB에 늦게 온 해제 답) → `ESTOP` 줄은 DB마다 정지 전이당 하나, 교착 없음, 정지 기록 커밋은 마감 ACK 갱신과 분리. (Task 2 `test_estop_audit_row_per_transition`, Task 4 `test_estop_during_switch_no_dup_rows` · `test_tick_records_estop_to_current_db` · `test_tick_estop_commit_separate_from_acks`)
5. 마감 도중 정지했다가 해제한 뒤에 확정 · 취소 → 시작 전이 RUN이어도 PAUSE로 남고 응답 · 감사 payload · `release_acked_at`은 실제로 쓴 값이다. 시작 전 기록은 세지 않는다. 마감 종료와 정지 기록이 `run_state` 잠금을 다툴 때 어느 쪽이 먼저든 끝 값은 PAUSE. (Task 6 `test_close_finish_by_rows` · `test_finish_and_estop_record_race`)
6. 비상정지 보류 건을 화면에서 정리함 → 5-2 표의 버튼만 보이고(파이썬 · 화면이 같은 사례 파일), 정리 보고 뒤 `RECEIVED` 복귀 · 출고 차감 한 번, 답 대기 · 늦은 보고 동안 보류 유지. 해제 거절은 판이 닫혀도 판 밖에서 지금 값으로 말하고, [작업 시작] 409 글 · 거절 사유 글에 날 코드나 "다시 누르세요."가 덧붙지 않는다. (Task 1 `test_estop_hold_cleanup_reports`, Task 9 `hold_buttons_cases.json` · `estop: 해제 결과 글 — 도착 순서` · `estop: 최종 글`)

## 다른 PR과 맞물리는 곳

### 마감 보완 PR 1(`feat/sprint7-close-followup`, 계획 `docs/superpowers/plans/2026-12-16-sprint7-close-followup.md` v0.2)과 같이 만지는 함수

마감 보완 PR 1은 이 PR보다 먼저 병합된다. 아래 "그 PR의 모양"은 12-17 그 브랜치 작업 트리(`/home/ane/dev_ws/roscamp-work`, `65ce0da`까지)에서 읽기만 해서 확인한 것이다. 그 PR의 남은 Task(반출 제한 `outboundAllowed` 등)가 아직 진행 중이므로 **병합 뒤 Task 0에서 다시 확인한다.**

| 파일 · 함수 | 그 PR의 모양(12-17 작업 트리) | 이 PR이 하는 일 | 겹침 처리 |
|---|---|---|---|
| `admin/state.js` `runModeBadge`(작업 트리 :518-525) | `parts` 배열: ① 작업 모드(`서비스 정지` · `서비스 정지 전달 중` · `작업 시작 전달 중`) ② `closing(s)`이면 `마감`, `" · "`로 이어 `{text, tone: "warn"}`. ③ 자리는 비어 있음 | ② 뒤에 `s.estop?.active === true`면 `"비상정지"`를 push, 그때 tone `bad` | 기대값을 조합 전체로 고정(Task 9): `서비스 정지 · 마감 · 비상정지`/`bad`, `서비스 정지 · 마감`/`warn`, RUN 반영됨 + 정지면 `비상정지`/`bad` |
| `admin/state.js` 반출 제한 `outboundAllowed(s)` | 그 계획 Task 5(작업 트리에는 아직 없음, 구현 예정): `!closing(s)`, `setState` 순서 고정 | 건드리지 않음. 마감 중 + 비상정지에서 반출 제한과 판이 함께 작동하는지 시험 한 줄 | 병합 뒤 함수가 없으면 그 시험 줄만 빼고 판 기록에 적음 |
| `admin/state.js` `initialState` · `applyMessage` snapshot · `work_state` | `closeCountsFor` 칸, 실사 다시 채우기 | `estop` · `estopUrl` · `estopNotice` 칸 | 칸만 더함 |
| `admin/app.js` `render()` · `confirmFlow`(작업 트리 :770) · `setState` | 확정 절차를 `confirmFlow` 하나로, `stock-out` 숨김 조건, `setState` 순서 | 판 그리기, `tripCardEl`로 카드 그리기 떼어 냄, 작업 모드 안내를 `runModeNote`로(작업 트리 :911-916의 식을 옮김) | `confirmFlow` · `setState`는 건드리지 않음. `render`는 병합된 줄 위에 더함 |
| `common/words.js` | `centralText` "주문 처리: …", 화면 글의 "DB 재고" → "재고", `CENTRAL_RESTART` "주문 처리 다시 시작" | `FSM_TEXT.ESTOP` · `HOLD_REASON_TEXT.ESTOP` · `ESTOP_TEXT` · `ABORT_REJECT_TEXT` 키, `commandRejectText`의 `ESTOP` 글 | 다른 줄 |
| `core/close_view.py` · `test_close.py` · `test_web.py` | 실사 한 줄에 `counted_qty`(`test_close.py` `test_count_view_carries_counted_qty`, `test_web.py` 같음 비교) | `test_close.py` 머리 · 새 시험, `test_web.py` `work_state` 같음 비교에 `estop` | 그 PR이 넣은 `counted_qty` 기대값을 지우지 않음 |
| `docs/superpowers/specs/2026-12-15-sprint7-closing-design.md` 7장 | 한계에 한 줄(그 계획 Task 7) | 사례 7 · 한계 4 · 5 되살림(Task 12) | 늦게 들어오는 쪽이 판 기록 줄을 이어 씀 |
| `docs/설계/인터페이스_명세.md` 판 | v0.24(`654fed0`, 실사 `counted_qty`) | 3.1 비상정지 줄 | 병합 직전 `dev` 최신 판의 다음 번호(v0.25) |
| `docs/superpowers/specs/2026-12-15-sprint7-estop-design.md` | 이 설계 v0.2를 커밋해 둠(`f155496`) | Task 12에서 고침 | Task 0은 이 계획 파일만 커밋 |

### 다른 비상정지 PR과의 병합 차례

| 상황 | 이 PR 쪽에서 되는 것 | 안 되는 것 · 처리 |
|---|---|---|
| 이 PR이 `feat/e-stop-node`보다 먼저 | 정지 값이 늘 모름. 화면 판이 "비상정지 상태를 확인하는 중입니다"로 열림 | [작업 시작] · 해제가 늘 409 `ESTOP`(한계 5, 의도한 동작). 개발 실행은 Task 11 · 13의 `ros2 topic pub` 대역 줄을 하나만 띄움. [비상정지]는 주소가 없거나 받을 곳이 없어 빨간 줄 |
| `feat/e-stop-node`가 먼저 | estop 노드 · 대역(`estop_stub`)과 실행 인자의 대역 선택이 있음(사용자 결정 1). 옛 브리지는 `/safety/estop`을 듣지 않음 | 화면에서 해제할 수 없음. 해제는 `ros2 service call /safety/release ...`로만 |
| `feat/e-stop-core-fleet` | 결정 1: `feat/e-stop-node` 뒤에 병합. 결정 3: 코드 병합과 실제 사용을 나눔. 실제 사용(활성 배포)은 es04(정상 · 시험 DB)와 이 PR이 들어온 뒤이고, 그 전 정지 시험은 격리된 시험 DB에서만 | 코드가 먼저 들어와도 es04 전에 `HELD(ESTOP)`이 오면 옛 CHECK에 걸려 `DB_ERROR` → 다시 보내기만 함(설계 4-5 배포 순서 DB → 브리지 → fleet) |
| 이 PR이 `feat/e-stop-core-fleet`보다 먼저 | 정지 기록 · 409 · 해제 · 판 · 마감 판정 모두 됨 | fleet이 `HELD(ESTOP)`을 만들지 않으므로 판의 "정리할 운반 건"이 비고 5-2 `ESTOP` 사례는 쓰이지 않음 |
| 마감 보완 PR 1 | 먼저 들어옴(위 표) | 늦어지면 Task 9의 배지 기대값을 그 PR 뒤로 미루고 이 PR은 "비상정지" 조각만 뒤에 붙임 |

---

### Task 0 (컨트롤러): 브랜치 · 문서 · 다시 볼 곳

- [ ] `cd /home/ane/dev_ws/roscamp-work && git status --short`가 비었는지 본다(다른 브랜치 작업이 남아 있으면 멈추고 보고). `git fetch origin`.
- [ ] `origin/dev`에 PR #82 · #73 · 마감 보완 PR 1이 들어 있는지: `git ls-tree origin/dev interfaces/fleet_interfaces/msg/EStop.msg interfaces/fleet_interfaces/srv/EStopRelease.srv` 둘 다 나오고 `git show origin/dev:interfaces/fleet_interfaces/contract.yaml | grep -n '^version'`이 `"1.10"`, `git log --oneline --merges origin/dev | grep -i -e test-mode -e close-followup` 둘 다 나옴. 하나라도 없으면 시작하지 않는다.
- [ ] `git switch -c feat/e-stop-bridge-web origin/dev`.
- [ ] **마감 보완 PR 1 병합 뒤 다시 확인**(위 표의 12-17 작업 트리 모양이 병합본과 같은지. 줄만 다르면 계획대로, 뜻이 다르면 멈추고 보고):
  - `grep -n "export function runModeBadge" -A8 pc/service_bridge/service_bridge/web/static/admin/state.js` → `parts` 배열, `마감` 조각, tone `warn`.
  - `grep -n "outboundAllowed" -r pc/service_bridge/service_bridge/web/static/admin` → 있으면 Task 9의 반출 제한 시험 줄을 둠, 없으면 뺌.
  - `grep -n "central\|DB 재고" pc/service_bridge/service_bridge/web/static/common/words.js` → 화면 글에 없음.
  - `grep -n "counted_qty" pc/service_bridge/service_bridge/core/close_view.py pc/service_bridge/test/test_close.py pc/service_bridge/test/test_web.py` → 있음(이 PR이 지우지 않을 기대값).
  - `grep -n "confirmFlow\|run-mode-error\|다시 누르세요" pc/service_bridge/service_bridge/web/static/admin/app.js` → Task 10이 옮길 작업 모드 안내 식의 줄.
  - 이 줄 번호를 Task 9 · 10 앞에 적어 둔다(아래 Task의 `state.js` · `app.js` 줄은 그 값으로 읽음).
- [ ] `98aba33` 뒤 바뀌었을 수 있는 백엔드 줄을 본다(같은 규칙): `core/mode_switch.py` `_do_switch`(:375-415, `_pause_and_bump` :392 → `stop_listener` :393 → `swap` :394 순서), `tools/clone_test_db.py` `cleanup`, `ros/run_mode_sender.py` `_tick`(:67-82), `ros/command_sender.py` `_send`(:219-244) · `_finish_rows`(:197-217), `core/close.py` `_finish`(:161-188, 행 잠금 :171).
- [ ] C-14 확인은 대상 ref의 실제 역할 정의로 한다: `git ls-tree -r --name-only origin/dev -- design/db/migrate | grep -i c14`, `git grep -n -E "CREATE ROLE|ifp_progress|ifp_ops" origin/dev -- design/db tools/db`. **12-17 `98aba33`에는 없음**(c13 마이그레이션의 `GRANT` 주석은 역할 정의가 아님). 있으면 Task 1 Step 3a를 하고, 없으면 사용자 결정 6대로 es04의 조건부 권한 + "미검증"(Task 1 · 13).
- [ ] 설계 v0.2는 마감 보완 PR 1 커밋 `f155496`으로 이미 `dev`에 있다: `git ls-tree origin/dev docs/superpowers/specs/2026-12-15-sprint7-estop-design.md`로 확인. 이 계획 파일만 커밋한다(없으면 설계도 함께). 훅(spec-reviewer · decision-scout → `--mark`) 뒤 `docs(비상정지): 브리지 · 화면 구현 계획 v0.2`.
- [ ] 명세 3.1(코드보다 먼저, IR-91). `docs/설계/인터페이스_명세.md`(줄 번호는 `98aba33`):
  - `POST /api/admin/run_mode`(:110): 오류에 409 `ESTOP` `{estop: "ACTIVE" | "UNKNOWN"}` — `mode=RUN`이고 브리지 정지 값이 정지 또는 모름. 같은 키 다시 보냄 뒤, `CLOSING` · `MODE_SWITCHING`보다 먼저. PAUSE는 받음. 화면 문구 두 줄(설계 6장).
  - `POST /api/admin/close/{close_id}/confirm`(:118) · `.../cancel`(:119): 답 `run_mode`를 "되돌린 작업 모드"에서 **"실제로 쓴 작업 모드"**로: 브리지 정지 값이 정지 · 모름이거나 이 마감의 `CLOSE_START` 뒤에 `ESTOP` · `ESTOP_RELEASE` 줄이 있으면 `PAUSE`, 아니면 시작 전 값. `CLOSE_CONFIRM` · `CLOSE_CANCEL` payload의 `run_mode_after`와 `stock_close.release_acked_at`도 이 값을 따름(PAUSE면 바로 적힘). `POST /api/admin/close`(:115)의 "취소 · 확정 때 되돌림"도 같은 뜻으로.
  - `POST /api/admin/commands/{command}`(:120): 명령 이름에 `estop_release`. 본문은 **명시적으로 보낸 칸이 `account_id` 하나뿐**이어야 함(`trip_id` · `robot_id` · `via` · `confirm` 등이 값이 `null`이어도 칸이 있으면 400 `BAD_REQUEST`). 오류 409 `ESTOP` `{estop: "UNKNOWN"}` · 409 `NOT_ESTOP`. 202 답의 `target`은 빈 글. 접수 트랜잭션은 `run_state` 잠금 아래 (아직 없으면) 그 정지의 PAUSE · `ESTOP` 줄을 쓰고 `ESTOP_RELEASE`(접수 때 브리지 정지 값의 `stamp`를 `payload.stamp`에 고정)를 함께 커밋. 다시 보낼 때도 그 `stamp`만 씀. 답이 곧 최종 결과.
  - `GET /api/admin/commands/{request_id}`(:121): `estop_release`도 같은 칸, `target`은 빈 글, `trip_status` 없음(대상이 운반 건이 아님).
  - WS `command_result`(:151): `estop_release`는 `ReportCommand`가 없고 estop 노드의 서비스 답을 받을 때(또는 다섯 번 무응답 · 보내지 못함 때) 브리지가 씀. `target`은 빈 글.
  - 관리자 스냅샷(:156): `estop_url`(글, 비면 설정 없음, 브리지 ROS 매개변수 `estop_url` 그대로).
  - WS `robots`(:148): 줄에 `lock`(bool, `RobotStatus.lock` 그대로).
  - WS `work_state`(:149): `estop {active: true | false | null, source, stamp: {sec, nanosec} | null}`(`null` = 브리지가 아직 값을 못 받음). 값이 바뀔 때 다시 보냄.
  - 머리 판을 병합 직전 `dev` 최신 판의 다음 번호(마감 보완 PR 1이 v0.24 → v0.25)로, 판 기록 한 줄. 훅 절차로 커밋 `docs(명세): 3.1 비상정지 — 작업 모드 409 ESTOP, estop_release, 마감 종료 run_mode, work_state.estop, robots.lock (ES-04 · ES-05)`.
- [ ] 병합 직전: `dev` 최신 명세 판을 다시 보고 번호가 겹치면 다시 매김.

### Task 1: 마이그레이션 es04와 새 DB 파일, `ReportTrip` 정리 반영

**Files:**
- Create: `design/db/migrate/2026-12-16-es04-estop.sql`
- Modify: `design/db/order_db_extra.sql:38-41`(`ck_status_history_reason`), `:49` 뒤(`admin_action` CHECK 묶음에 `ck_admin_action_account`)
- Modify: `design/db/order_db.dbml`(`status_history.reason` 노트 :113, `admin_action.account_id` :143 `not null` 빼고 노트, 머리 판 v1.3 → v1.4) → `bash design/db/tools/gen_sql.sh`로 `order_db.sql`
- Modify: `design/db/README.md:17`(마이그레이션 차례 한 줄), `pc/service_bridge/service_bridge/core/transitions.py:11-17`(`TRIP_REASONS`)
- Test: `design/db/tests/test_constraints.py`, `design/db/tests/test_close.py`(마이그레이션 두 번 시험 옆), `pc/service_bridge/test/test_reports.py`

**Interfaces:**
- Produces: DB CHECK `ck_status_history_reason`에 `ESTOP`(15개). `admin_action.account_id` NULL 허용 + `ck_admin_action_account`(설계 4-5 식 그대로). `TRIP_REASONS`에 `ESTOP`. es04의 조건부 권한(아래 Step 3).

- [ ] **Step 1: 실패하는 시험** (`design/db/tests/test_constraints.py`). 허용 · 거절 사례는 모듈 상수로 두어 새 DB 시험과 마이그레이션 시험이 같이 쓴다.

```python
NO_ACCOUNT_ALLOWED = [
    ("ESTOP", None, "LOCAL", {"source": "ADMIN", "stamp": {"sec": 1, "nanosec": 2}}),
    ("SERVICE_PAUSE", None, "LOCAL", {"from": "RUN", "to": "PAUSE", "via": "estop"}),
]
NO_ACCOUNT_REJECTED = [
    ("ESTOP", None, "LOCAL", {"source": "ADMIN"}),                       # stamp 없음
    ("ESTOP", "k-1", "LOCAL", {"stamp": {"sec": 1, "nanosec": 0}}),       # request_id 있음
    ("ESTOP", None, "SENT", {"stamp": {"sec": 1, "nanosec": 0}}),         # LOCAL 아님
    ("SERVICE_PAUSE", None, "LOCAL", {"from": "RUN", "to": "PAUSE"}),     # via 없음 (NULL → IS TRUE로 거절)
    ("SERVICE_PAUSE", None, "LOCAL", {"via": "close"}),                  # 다른 via
    ("SERVICE_RESUME", None, "LOCAL", {"via": "estop"}),                 # 다른 action
    ("ESTOP_RELEASE", None, "LOCAL", {"stamp": {"sec": 1, "nanosec": 0}}),
]
_NO_ACCOUNT = "insert into admin_action (account_id, action, request_id, result, payload) values (NULL, %s, %s, %s, %s)"

def check_no_account_rows(conn):
    for row in NO_ACCOUNT_ALLOWED:
        conn.execute(_NO_ACCOUNT, (*row[:3], Jsonb(row[3])))
    for row in NO_ACCOUNT_REJECTED:
        with pytest.raises(psycopg.errors.CheckViolation), conn.transaction():
            conn.execute(_NO_ACCOUNT, (*row[:3], Jsonb(row[3])))

def test_history_reason_estop(conn):
    _, _, order_id, _ = _base(conn)
    conn.execute("insert into status_history (order_id, to_status, reason, actor) "
                 "values (%s, 'HELD', 'ESTOP', 'SYSTEM')", (order_id,))

def test_admin_action_without_account(conn):
    check_no_account_rows(conn)
```

(`conn`이 autocommit이면 `conn.transaction()`이 거절마다 따로 되돌린다. 아니면 기존 시험의 savepoint 꼴을 씀.)

`design/db/tests/test_close.py`(`test_c13_migration_applies_twice_on_current_schema` 옆):

```python
ES04_MIGRATE = Path(__file__).resolve().parents[1] / "migrate" / "2026-12-16-es04-estop.sql"

def test_es04_migration_applies_twice_on_old_schema(conn, acc):
    # 옛 꼴로 되돌림: ESTOP 없는 사유 CHECK, account_id NOT NULL, 새 CHECK 없음
    conn.execute("alter table admin_action drop constraint if exists ck_admin_action_account")
    conn.execute("alter table admin_action alter column account_id set not null")
    conn.execute("alter table status_history drop constraint ck_status_history_reason, add constraint "
                 "ck_status_history_reason check (reason in ('OUT_OF_STOCK','PICK_FAILED','RECOGNITION_ERROR',"
                 "'ROBOT_FAULT','ARM_FAULT','FLEET_RESTART','USER_CANCEL','NOTHING_TO_FILL','STOCK_RECHECK',"
                 "'FORCED_SHIP','FORCED_PARTIAL','REASSIGN','RETURNED_TO_SHELF','OPERATOR_ABORT'))")
    sql = ES04_MIGRATE.read_text(encoding="utf-8")
    conn.execute(sql)
    conn.execute(sql)
    # 이력 사유 ESTOP이 실제로 들어감
    _, _, order_id, _ = _base(conn)
    conn.execute("insert into status_history (order_id, to_status, reason, actor) "
                 "values (%s, 'HELD', 'ESTOP', 'SYSTEM')", (order_id,))
    # 새 DB와 같은 허용 · 거절
    check_no_account_rows(conn)
    for action in ("CLOSE_COUNTING", "ALERT_RESOLVE", "ESTOP_RELEASE"):   # c13 CHECK 값 유지
        conn.execute("insert into admin_action (account_id, action, result) values (%s, %s, 'LOCAL')", (acc, action))
    assert conn.execute("select is_nullable from information_schema.columns where table_name='admin_action' "
                        "and column_name='account_id'").fetchone()[0] == "YES"
```

(`_base`는 `test_constraints.py`의 준비 함수. `test_close.py`에 없으면 그 모듈에서 가져온다. `check_no_account_rows`도 같은 모듈에서.)

`pc/service_bridge/test/test_reports.py`(정리 보고까지 이어서, 설계 5-2 · 10장):

```python
def _estop_held(pool, conn, seeded, placed):
    t = trip_of(seeded, conn, {"mentos": 2})
    rep = rep_for(t)
    apply_report(pool, rep(1, "FILLING", placed=placed), D())
    assert apply_report(pool, rep(2, "HELD", reason="ESTOP", placed=placed), D()) == ReportOut(True, "APPLIED")
    return t, rep

def test_held_estop_report_is_applied_with_history_reason(pool, conn, seeded):
    t, _ = _estop_held(pool, conn, seeded, {})
    assert _reasons(conn, t)[-1] == ("FILLING", "HELD", "ESTOP")
    data = conn.execute("select trip_event_data(%s)", (t,)).fetchone()[0]
    assert (data["hold_reason"], data["held_from"]) == ("ESTOP", "FILLING")

def test_estop_hold_cleanup_reports(pool, conn, seeded):
    mentos = seeded["products"]["mentos"]
    stock = lambda: conn.execute("select stock_qty from product where product_id=%s", (mentos,)).fetchone()[0]
    # [접수됨으로 되돌림]: 담은 수 0 → RECEIVED, 로봇 비움, 재고 그대로
    t, rep = _estop_held(pool, conn, seeded, {})
    before = stock()
    assert apply_report(pool, rep(3, "RECEIVED", robot_id=""), D()) == ReportOut(True, "APPLIED")
    assert _robot(conn, t) == ("RECEIVED", None) and stock() == before
    # [강제 출고 처리]: 담은 수 1 → PARTIAL(남은 1, 사유 빈 글, recovery.py:183), 재고 차감 한 번. 같은 보고를 다시 받아도 그대로
    t2, rep2 = _estop_held(pool, conn, seeded, {"mentos": 1})
    before = stock()
    ship = dict(placed={"mentos": 1}, missing={"mentos": 1})
    assert apply_report(pool, rep2(3, "PARTIAL", **ship), D()) == ReportOut(True, "APPLIED")
    assert apply_report(pool, rep2(4, "PARTIAL", **ship), D()) == ReportOut(True, "APPLIED")
    assert stock() == before - 1

def test_estop_hold_kept_on_late_report(pool, conn, seeded):
    t, rep = _estop_held(pool, conn, seeded, {})
    assert apply_report(pool, rep(3, "FILLING_PAUSE", reason="ESTOP", robot_id="pode1"), D()) == \
        ReportOut(True, "LATE_REPORT", "NOT_ALLOWED")
    data = conn.execute("select trip_event_data(%s)", (t,)).fetchone()[0]
    assert (data["status"], data["hold_reason"]) == ("HELD", "ESTOP")
    assert count(conn, "alert where code = 'LATE_REPORT'") == 1
```

(정리 보고의 상태 · 사유 · 수량 칸은 주문 코어 `_detached_command`(`recovery.py:159-187`)가 내는 것과 같게: 되돌림은 `RECEIVED`(로봇 빈 글, `orchestrator.py:886-890`), 강제 출고는 남은 수가 있으면 `PARTIAL` · 없으면 `SHIPPED`(사유 빈 글), `force_partial`은 `PARTIAL` + `FORCED_PARTIAL`. 재고 차감 쪽 같은 보고 재수신 규칙은 기존 `test_shipped_same_status_with_same_placed_is_applied`(:319)를 따른다. 답 대기 중 보류 유지는 화면 쪽 시험(Task 9)이 본다.)

- [ ] **Step 2: 실패 확인** 주문 DB 시험 → `CheckViolation`(사유 · 계정)과 파일 없음(`FileNotFoundError`)으로 FAIL. 브리지 시험 `test_reports.py -k estop` → `HELD` 사유 거절(`TRIP_REASONS` 밖, `LATE_REPORT` `INVALID_REPORT`)로 FAIL. `test_transitions.py`는 아직 통과(둘 다 14개).
- [ ] **Step 3: 구현**
  - `2026-12-16-es04-estop.sql`: 머리 주석(차례 c13 → es04 → C-14, 정상 · `_test` DB 둘 다, 두 번 돌려도 됨, 배포 순서 DB → 브리지 → fleet, 함수를 다시 만들지 않음(C-14 DEFINER), `admin_action.action` CHECK는 고치지 않음(c13에 이미 `ESTOP` 등 넷). C-14 · TM-06이 `admin_action` CHECK를 다시 만들면 c13 값과 이 넷을 모두 담을 것). 본문 `BEGIN;` · `ALTER TABLE status_history DROP CONSTRAINT IF EXISTS ck_status_history_reason, ADD CONSTRAINT ... ('...', 'OPERATOR_ABORT', 'ESTOP'))` · `ALTER TABLE admin_action ALTER COLUMN account_id DROP NOT NULL` · `ALTER TABLE admin_action DROP CONSTRAINT IF EXISTS ck_admin_action_account, ADD CONSTRAINT ck_admin_action_account CHECK (account_id IS NOT NULL OR (request_id IS NULL AND result = 'LOCAL' AND ((action = 'ESTOP' AND payload ? 'stamp') OR (action = 'SERVICE_PAUSE' AND payload->>'via' = 'estop'))) IS TRUE)`.
  - **권한(사용자 결정 6):** 같은 파일 끝, `COMMIT;` 앞에 `DO` 블록 하나. Q-25 결정 추가 1 · 2의 역할 이름 가운데 **있는 역할에만** 준다(`pg_roles`로 확인, 없으면 건너뜀. 그래서 C-14 전에도 · CI에서도 돈다): 브리지 ROS 쪽 `ifp_progress` · `ifp_progress_test`와 관리자 화면 `ifp_ops` · `ifp_ops_test`에 `SELECT, UPDATE ON run_state`, `SELECT, INSERT ON admin_action`, `USAGE ON SEQUENCE`(admin_action 번호 열의 시퀀스, `pg_get_serial_sequence`로 찾음). 주석에 "정지 기록(틱) · 해제 접수 · 마감 종료가 쓰는 권한, C-14가 들어오면 그 권한 표와 시험이 원본, 서비스 계정으로 확인한 결과는 미검증(12-17), C-14 담당 TT-77에 넘김". GRANT는 다시 돌려도 같다.
  - `order_db_extra.sql`: 같은 두 CHECK(새 DB용, 본문을 마이그레이션과 같게). 새 DB의 역할 · GRANT는 C-14 몫이라 넣지 않는다.
  - `order_db.dbml`: `account_id` 노트 "NULL은 비상정지 기록 줄만(`ck_admin_action_account`, 7회차 ES-04 D-02)", `reason` 노트에 `ESTOP`. `gen_sql.sh`로 `order_db.sql`을 다시 만들고 `git diff design/db/order_db.sql`이 `account_id`의 `NOT NULL`과 노트 글만 바뀌었는지 본다.
  - `README.md`: 마이그레이션 칸에 "`2026-12-16-es04-estop.sql`(7회차 ES-04, c13 뒤 · C-14 앞, 두 번 돌려도 됨, 배포 순서 DB → 브리지 → fleet): 이력 사유 `ESTOP`, `admin_action.account_id` NULL은 비상정지 기록 줄만, 있는 서비스 계정에 정지 기록 권한".
  - `transitions.py`: `TRIP_REASONS`에 `"ESTOP"`, 주석 "같은 14개" → "같은 15개".
- [ ] **Step 3a (Task 0에서 C-14 역할 정의가 `origin/dev`에 있을 때만):** C-14의 권한 시험 파일에 "브리지 계정이 `run_state`를 PAUSE로 갱신" · "브리지 계정이 계정 없는 `ESTOP` · `SERVICE_PAUSE(via=estop)` 줄을 씀" · "관리자 계정이 해제 접수(위 둘 + `ESTOP_RELEASE` 줄)를 씀" 세 시험을 C-14 시험 틀 그대로 더한다. 없으면 건너뛰고 Task 13 결과에 "서비스 계정 권한 미검증(C-14 없음), TT-77에 넘김".
- [ ] **Step 4: 통과 확인** 주문 DB 시험 전체, 브리지 시험 `test_reports.py` · `test_transitions.py` 통과.
- [ ] **Step 5: 커밋(컨트롤러가 함, `.dbml` 포함)** `git add design/db/migrate/2026-12-16-es04-estop.sql design/db/order_db_extra.sql design/db/order_db.dbml design/db/order_db.sql design/db/README.md design/db/tests/test_constraints.py design/db/tests/test_close.py pc/service_bridge/service_bridge/core/transitions.py pc/service_bridge/test/test_reports.py` → `feat(db): es04 — 이력 사유 ESTOP, 계정 없는 비상정지 기록 줄, 있는 서비스 계정 권한 (ES-04 D-02)`

### Task 2: 정지 값과 정지 기록 `core/estop.py`

**Files:**
- Create: `pc/service_bridge/service_bridge/core/estop.py`
- Test: `pc/service_bridge/test/test_estop.py`(새 파일, ROS 없음)

**Interfaces:**
- Consumes: `write_run_mode`(`core/run_mode.py:43-66`, `run_state FOR UPDATE`를 쥔 트랜잭션 안에서 부름).
- Produces:
  - `@dataclass(frozen=True) EStopView(active: bool | None, source: str = "", stamp: tuple[int, int] | None = None)`; `stamp_json() -> dict | None`(`{"sec", "nanosec"}`); `body() -> dict`(`{"active", "source", "stamp": stamp_json()}`, `work_state.estop` 모양).
  - `UNKNOWN = EStopView(None)`.
  - `class EStopState`: 잠금 하나로 지키는 마지막 값. `put(view) -> bool`(값이 바뀌었으면 True, 그때만 `version += 1`), `get() -> EStopView`, `active() -> bool | None`, 속성 `version: int`. 어느 스레드에서 불러도 됨.
  - `record_estop_locked(conn, view) -> bool`: **부르는 쪽 트랜잭션이 이미 `run_state FOR UPDATE`를 쥠**(트랜잭션을 열지 않음). `view.active is not True`면 False. 아니면 `write_run_mode(conn, "PAUSE", None, "estop")` → `payload->'stamp' = %s::jsonb`인 `ESTOP` 줄이 없을 때만 `INSERT admin_action (account_id, action, request_id, result, payload) VALUES (NULL, 'ESTOP', NULL, 'LOCAL', {source, stamp})`. 줄을 하나라도 썼으면 True. 해제 접수(Task 5)와 아래 `record_estop`이 함께 씀.
  - `record_estop(conn, view) -> bool`: `view.active is not True`면 DB를 건드리지 않고 False. 아니면 `with conn.transaction():` → `SELECT 1 FROM run_state WHERE id = 1 FOR UPDATE` → `record_estop_locked`. **열린 트랜잭션이 없는 연결에서 부른다**(풀에서 막 빌린 연결이나 autocommit 연결). 그래야 `conn.transaction()`이 savepoint가 아니라 바로 커밋되고, 같은 연결의 다음 일(마감 ACK의 `stock_close` 갱신)과 잠금이 이어지지 않는다(마감의 `stock_close → run_state`와 역순이 생기지 않음).
  - 상수 `SOURCE_TEXT`는 두지 않음(화면 몫).

- [ ] **Step 1: 실패하는 시험** (`test_estop.py`, fixture `conn` · `pool` · `seeded`. 시작 run_mode는 seed의 RUN. `service_bridge.core.*`만 가져옴)

```python
import service_bridge.core.run_mode as run_mode_mod
from service_bridge.core.estop import UNKNOWN, EStopState, EStopView, record_estop
from service_bridge.core.run_mode import read_run_mode

A = EStopView(True, "ADMIN", (100, 1))
B = EStopView(True, "TABLET", (200, 2))

def _rows(conn, action, via=None):
    sql = "select count(*) from admin_action where action = %s"
    args = [action]
    if via:
        sql += " and payload->>'via' = %s"
        args.append(via)
    return conn.execute(sql, args).fetchone()[0]

def test_first_stop_writes_pause_and_one_estop_row(pool, conn, seeded):
    with pool.connection() as c:
        assert record_estop(c, A) is True
    assert read_run_mode(conn) == "PAUSE"
    assert (_rows(conn, "SERVICE_PAUSE", "estop"), _rows(conn, "ESTOP")) == (1, 1)
    row = conn.execute("select account_id, request_id, result, payload from admin_action "
                       "where action='ESTOP'").fetchone()
    assert row == (None, None, "LOCAL", {"source": "ADMIN", "stamp": {"sec": 100, "nanosec": 1}})

def test_estop_audit_row_per_transition(pool, conn, seeded):
    admin = seeded["accounts"]["admin"]
    for _ in range(3):                      # 같은 stamp 매초 · 재시작 뒤 다시 받음
        with pool.connection() as c:
            record_estop(c, A)
    assert _rows(conn, "ESTOP") == 1
    with pool.connection() as c:            # 해제 뒤 RUN, 새 정지
        run_mode_mod.set_run_mode(c, "RUN", admin, str(uuid.uuid4()), estop=lambda: False)
    with pool.connection() as c:
        record_estop(c, B)
    assert _rows(conn, "ESTOP") == 2 and _rows(conn, "SERVICE_PAUSE", "estop") == 2

def test_already_paused_writes_no_service_pause(pool, conn, seeded):
    conn.execute("update run_state set run_mode = 'PAUSE'")
    with pool.connection() as c:
        record_estop(c, A)
    assert (_rows(conn, "SERVICE_PAUSE", "estop"), _rows(conn, "ESTOP")) == (0, 1)

@pytest.mark.parametrize("view", [UNKNOWN, EStopView(False, "ADMIN", (5, 0))])
def test_unknown_writes_nothing(pool, conn, seeded, view):
    with pool.connection() as c:
        assert record_estop(c, view) is False
    assert read_run_mode(conn) == "RUN" and _rows(conn, "ESTOP") == 0

def test_record_estop_commits_before_returning(pool, conn, seeded):
    with pool.connection() as c:
        record_estop(c, A)
        assert c.info.transaction_status == psycopg.pq.TransactionStatus.IDLE   # 열린 트랜잭션 없음
        assert _rows(conn, "ESTOP") == 1                                       # 다른 연결에서 이미 보임

def test_state_put_counts_changes_only():
    st = EStopState()
    assert st.get() == UNKNOWN and st.version == 0
    assert st.put(A) is True and st.put(A) is False and st.version == 1
    assert st.active() is True and st.get().body() == {
        "active": True, "source": "ADMIN", "stamp": {"sec": 100, "nanosec": 1}}
    assert UNKNOWN.body() == {"active": None, "source": "", "stamp": None}
```

(`set_run_mode`의 `estop=` 인자는 Task 3에서 생기므로 `test_estop_audit_row_per_transition`은 Task 3 뒤에 통과한다 — Step 4 참고.)

- [ ] **Step 2: 실패 확인** 브리지 시험 `test_estop.py` → `ModuleNotFoundError: No module named 'service_bridge.core.estop'`(FAIL).
- [ ] **Step 3: 구현** 위 Interfaces 그대로. ROS · fleet_interfaces를 가져오지 않는다. 주석은 설계 4-1과 이 계획 Interfaces의 "열린 트랜잭션 없는 연결"을 가리킨다.
- [ ] **Step 4: 통과 확인** `-k "not audit_row"`로 나머지 다섯이 통과. `test_estop_audit_row_per_transition`은 Task 3 Step 4에서 `TypeError`가 사라져 통과하는지 본다. ruff.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/core/estop.py pc/service_bridge/test/test_estop.py` → `feat(bridge): 정지 값 EStopState와 정지 기록 record_estop (ES-04 4-1)`

### Task 3: [작업 시작] 409 `ESTOP`

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/run_mode.py:81-99`(`set_run_mode`), `:102-134`(`_set`)
- Modify(기존 시험이 정지 없음 값을 넘기게): `pc/service_bridge/test/test_run_mode.py`, `test_close.py`(:21 import, 쓰는 곳 :248 · :772), `test_mode_switch.py`(:797 등 2곳), `test_run_mode_sender.py`(2곳)
- Test: `pc/service_bridge/test/test_run_mode.py`

**Interfaces:**
- Produces: `set_run_mode(conn, mode, account_id, key, *, switching=lambda: False, estop: Callable[[], bool | None] = lambda: None)`. `_set` 순서: `run_state FOR UPDATE` → 같은 키(처음 답) → **`mode == "RUN"`이고 `estop()`이 `True` 또는 `None`이면 `PlaceError(409, "ESTOP", "비상정지 중에는 작업을 시작할 수 없음", {"estop": "ACTIVE" | "UNKNOWN"})`** → `CLOSING`(:109-110) → `MODE_SWITCHING`(:111-112) → 쓰기. `estop()`은 잠금을 쥔 뒤에 부른다.

- [ ] **Step 1: 실패하는 시험** (`test_run_mode.py`. 새 시험은 모두 **원래 함수** `run_mode_mod.set_run_mode`를 부른다. 머리의 `partial`은 Step 3에서 더하므로 기본값 시험이 그것을 거치지 않는다. 마감 중 준비는 7001을 잡는 이 파일의 `_start_close`(:201-206))

```python
import service_bridge.core.run_mode as run_mode_mod
from unittest.mock import ANY

@pytest.mark.parametrize("value, code", [(True, "ACTIVE"), (None, "UNKNOWN")])
def test_run_rejected_while_estop(conn, seeded, value, code):
    admin = seeded["accounts"]["admin"]
    conn.execute("update run_state set run_mode = 'PAUSE'")
    out = run_mode_mod.set_run_mode(conn, "RUN", admin, _key(), estop=lambda: value)
    assert out == PlaceError(409, "ESTOP", ANY, {"estop": code})
    assert read_run_mode(conn) == "PAUSE" and _actions(conn) == []

def test_run_rejected_while_estop_unknown(conn, seeded):        # 인자를 빠뜨림 = 모름
    conn.execute("update run_state set run_mode = 'PAUSE'")
    out = run_mode_mod.set_run_mode(conn, "RUN", seeded["accounts"]["admin"], _key())
    assert (out.code, out.detail) == ("ESTOP", {"estop": "UNKNOWN"})

def test_pause_accepted_while_estop(conn, seeded):
    out = run_mode_mod.set_run_mode(conn, "PAUSE", seeded["accounts"]["admin"], _key(), estop=lambda: True)
    assert out == RunModeOut("PAUSE", True)

def test_replay_answers_before_estop_check(conn, seeded):
    admin, key = seeded["accounts"]["admin"], _key()
    conn.execute("update run_state set run_mode = 'PAUSE'")
    first = run_mode_mod.set_run_mode(conn, "RUN", admin, key, estop=lambda: False)
    again = run_mode_mod.set_run_mode(conn, "RUN", admin, key, estop=lambda: True)
    assert again == replace(first, replayed=True)

def test_estop_checked_before_closing(conn, seeded):             # 마감 중 RUN
    admin = seeded["accounts"]["admin"]
    _start_close(conn, admin)
    out = run_mode_mod.set_run_mode(conn, "RUN", admin, _key(), estop=lambda: True)
    assert out.code == "ESTOP"
    assert run_mode_mod.set_run_mode(conn, "RUN", admin, _key(), estop=lambda: False).code == "CLOSING"
```

(`replace`는 `dataclasses.replace`. `_start_close`는 파일 아래쪽에 있으므로 새 시험은 그 아래에 둔다.)

- [ ] **Step 2: 실패 확인** 브리지 시험 `test_run_mode.py -k estop` → `TypeError: set_run_mode() got an unexpected keyword argument 'estop'`(FAIL). `test_run_rejected_while_estop_unknown`은 `RunModeOut`이 나와 `AttributeError: 'RunModeOut' object has no attribute 'code'`(FAIL).
- [ ] **Step 3: 구현** 위 Interfaces. 그다음 기존 시험이 RUN을 기대하는 곳을 고친다(뜻은 "정지가 없는 상태에서"): 네 파일 머리의 import를 `import service_bridge.core.run_mode as run_mode_mod` + `set_run_mode = partial(run_mode_mod.set_run_mode, estop=lambda: False)`로 바꿔 기존 호출 줄은 그대로 둔다(계획 판단: 호출 37 · 18곳을 한 줄씩 고치지 않음). `test_close.py`의 `confirm_close` · `cancel_close` 묶음은 Task 6에서 같은 방식으로 한다. `test_run_mode_sender.py`는 `importorskip` 뒤에서 가져오는 지금 자리에서 바꾼다.
- [ ] **Step 4: 통과 확인** 브리지 시험 `test_run_mode.py` · `test_estop.py`(이제 여섯 모두) · `test_close.py` · `test_mode_switch.py` 통과. `test_run_mode_sender.py`는 ROS 시험이라 같은 명령으로 돌려 통과. ruff.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/core/run_mode.py pc/service_bridge/test/test_run_mode.py pc/service_bridge/test/test_close.py pc/service_bridge/test/test_mode_switch.py pc/service_bridge/test/test_run_mode_sender.py` → `feat(bridge): 정지 중 · 값 모름에 작업 시작 409 ESTOP (ES-04 4-2)`

### Task 4: 토픽 구독 · 1초 기록 · 전환과 겹칠 때

**Files:**
- Modify: `pc/service_bridge/service_bridge/ros/convert.py:139-146`(`robots`에 `lock`), 새 함수 `estop(msg)`
- Modify: `pc/service_bridge/service_bridge/ros/run_mode_sender.py:28`(`__init__`), `:67-82`(`_tick`)
- Modify: `pc/service_bridge/service_bridge/ros/bridge_node.py:45`(`__init__`, 구독 · 매개변수), `:166-173`(`_probe_db`의 `RunModeSender` 만들기)
- Modify(시험 도우미): `pc/service_bridge/test/test_mode_switch.py` `Rig`(:519-) — `on: dict[str, Callable]` 칸을 더해 `call(name)`이 기록 뒤 `self.on.get(name)`을 부름
- Test: `pc/service_bridge/test/test_convert.py`, `test_run_mode_sender.py`, `test_bridge_node.py`, `test_mode_switch.py`

**Interfaces:**
- Consumes: Task 2 `EStopView` · `EStopState` · `UNKNOWN` · `record_estop`. contract 키 `estop`(LATCHED).
- Produces:
  - `convert.estop(msg: EStop) -> EStopView`(`active=bool(msg.active)`, `source=msg.source`, `stamp=(msg.stamp.sec, msg.stamp.nanosec)`). `convert.robots` 줄에 `"lock": bool(r.lock)`.
  - `RunModeSender(node, db, contract, watch, on_run_mode=None, *, comm, estop: Callable[[], EStopView] = lambda: UNKNOWN)`. `_tick`은 `snap = self._db.current()`를 **한 번** 읽고 그 `bridge_pool`로: ① `view = self._estop()`가 `active is True`일 때만 **새 연결**(`with pool.connection(timeout=DB_TIMEOUT_SEC) as c: record_estop(c, view)`)에서 정지 기록을 커밋하고 반납(실패는 따로 잡아 경고 로그 "비상정지 기록 실패", 5초 묶음) ② 그다음 지금처럼 다른 `with pool.connection(...)`에서 `read_run_mode` · `_record_acks`. 정지 기록 트랜잭션은 `stock_close` 갱신과 이어지지 않는다.
  - `BridgeNode.__init__(..., estop_state: EStopState | None = None, ...)`(없으면 새로 만듦, 속성 `estop_state`). ROS 매개변수 `estop_url`(글, 기본 `""`, 속성 `estop_url`, 화면이 부를 주소 전체. 예 `http://localhost:8100/estop`, 사용자 결정 4). 구독 `EStop`, `contract.name("estop")`, `to_ros_qos(contract.qos("estop"))`, 자기 `MutuallyExclusiveCallbackGroup`. 콜백 `_on_estop_msg`: `view = convert.estop(msg)` → `changed = self._estop_state.put(view)`(메모리 먼저) → 바뀌었으면 INFO 로그 `비상정지 값 active=… source=… stamp=…` → `view.active is True`이면 `self.wake_run_mode()`(DB는 그다음 틱). `RunModeSender`에 `estop=self._estop_state.get`.

- [ ] **Step 1: 실패하는 시험**

`test_convert.py`(ROS 파일. `EStop` · `Time`은 `importorskip` 뒤에서 가져옴):

```python
def test_robots_carry_the_lock():
    msg = RobotStatusArray(robots=[RobotStatus(robot_id="pode1", lock=False), RobotStatus(robot_id="pode2", lock=True)])
    assert [r["lock"] for r in robots(msg)] == [False, True]

def test_estop_view_from_msg():
    m = EStop(active=True, source="TABLET", stamp=Time(sec=7, nanosec=9))
    assert convert.estop(m) == EStopView(True, "TABLET", (7, 9))
```

기존 `test_robots_renames_order_id`(:19-26)의 같음 비교에 `"lock": False`(메시지 기본값)를 더한다.

`test_mode_switch.py`(rig 사용, ROS 없음). 바꾸기 직전(`_pause_and_bump` 커밋 뒤 · `swap` 앞 = `stop_listener` 자리, `mode_switch.py:392-394`)에 옛 묶음을 잡은 틱과, 옛 DB에 늦게 온 해제 답을 이벤트로 실제로 겹친다:

```python
def test_estop_during_switch_no_dup_rows(rig, conn, conn2, seeded):
    r = rig()                                          # NORMAL(conn) → TEST(conn2), 두 DB 모두 seed RUN
    admin = seeded["accounts"]["admin"]
    view = EStopView(True, "ADMIN", (300, 0))
    def tick(snap):                                    # RunModeSender._tick의 정지 기록과 같음(새 연결, 자기 트랜잭션)
        with snap.bundle.bridge_pool.connection() as c:
            record_estop(c, view)
    tick(r.holder.current())                           # 출발 DB에 정지 기록
    with r.holder.current().bundle.bridge_pool.connection() as c:   # 출발 DB에 해제 접수(답은 바꾼 뒤에 옴)
        rel = place_command(c, AdminCommandIn("estop_release", _key(), admin, ""), estop=lambda: view)
    grabbed, swapped, done = threading.Event(), threading.Event(), []
    def gap_tick():                                    # 바꾸기 직전에 옛 묶음을 잡은 틱
        snap = r.holder.current(); grabbed.set()
        swapped.wait(5)
        tick(snap)                                     # 바꾼 뒤에 옛 DB에 씀
        with snap.bundle.bridge_pool.connection() as c:
            done.append(record_reply(c, rel.request_id, True, "", ""))   # 옛 DB에 늦은 해제 답
    gap = threading.Thread(target=gap_tick)
    r.on["stop_listener"] = lambda: (gap.start(), grabbed.wait(5))
    r.go()                                             # ① 정지(이미 PAUSE라 줄 없음) → ④ 도착 DB 정지 → 바꿈
    tick(r.holder.current())                           # 바꾼 뒤 틱: 도착 DB
    swapped.set(); gap.join(5)
    assert not gap.is_alive() and len(done) == 1       # 교착 없음, 옛 DB 답 기록됨
    def rows(c, action, via=None):
        q = "select count(*) from admin_action where action=%s" + (" and payload->>'via'=%s" if via else "")
        return c.execute(q, (action, via) if via else (action,)).fetchone()[0]
    # 출발 DB: 정지 기록이 먼저 PAUSE를 써서 ①의 via=mode_switch 줄은 없음. 옛 묶음 틱은 줄을 겹치지 않음
    assert (rows(conn, "ESTOP"), rows(conn, "SERVICE_PAUSE", "estop"), rows(conn, "SERVICE_PAUSE", "mode_switch")) == (1, 1, 0)
    assert conn.execute("select result, final_result from admin_action where request_id=%s",
                        (rel.request_id,)).fetchone() == ("ACCEPTED", "ACCEPTED")
    # 도착 DB: ④가 먼저 PAUSE(via=mode_switch)를 커밋한 뒤 틱 → ESTOP 줄 하나, via=estop 줄 없음, 해제 줄 없음
    assert (rows(conn2, "ESTOP"), rows(conn2, "SERVICE_PAUSE", "mode_switch"), rows(conn2, "SERVICE_PAUSE", "estop")) == (1, 1, 0)
    assert rows(conn2, "ESTOP_RELEASE") == 0 and read_run_mode(conn2) == "PAUSE"
```

(`place_command` · `AdminCommandIn` · `record_reply`는 Task 5에서 생기므로 이 시험은 Task 5 Step 4에서 통과를 확인한다(Step 4 참고). Rig의 출발 · 도착이 `conn` · `conn2`인지 `Rig.__init__`(:525-)에서 확인하고, 시작 값이 RUN이 아니면 시험 처음에 두 DB에 `update run_state set run_mode='RUN'`.)

`test_run_mode_sender.py`(ROS, `Env`에 `estop=` 인자를 더해 `RunModeSender(..., estop=lambda: env.estop)`으로 넘김):

```python
def test_tick_records_estop_to_current_db(make_env, seeded, pool, pool2, conn, conn2):
    holder = DbHolder.fixed(pool, pool, pool.conninfo, mode="NORMAL")
    env = make_env(holder=holder)
    env.estop = EStopView(True, "ADMIN", (400, 0)); env.sender.wake()
    assert env.wait(lambda: _count(conn, "ESTOP") == 1, 3)
    holder.swap("TEST", DbBundle(pool2.conninfo, pool2, pool2))     # 전환 ④와 같은 바꿈
    env.estop = EStopView(True, "ADMIN", (401, 0)); env.sender.wake()
    assert env.wait(lambda: _count(conn2, "ESTOP") == 1, 3)
    assert _count(conn, "ESTOP") == 1                                 # 옛 DB에는 더 쓰지 않음

def test_tick_unknown_writes_nothing(make_env, seeded, conn):
    env = make_env()                                                  # estop 기본 UNKNOWN
    env.sender.wake(); time.sleep(1.5)
    assert _count(conn, "ESTOP") == 0 and read_run_mode(conn) == "RUN"

def test_tick_estop_commit_separate_from_acks(make_env, seeded, conn, monkeypatch):
    monkeypatch.setattr(run_mode_sender, "record_acks", lambda *a, **k: (_ for _ in ()).throw(RuntimeError("ACK 실패 흉내")))
    env = make_env()
    env.estop = EStopView(True, "ADMIN", (402, 0)); env.sender.wake()
    assert env.wait(lambda: _count(conn, "ESTOP") == 1 and read_run_mode(conn) == "PAUSE", 3)   # ACK가 실패해도 정지 기록은 커밋됨
```

(`Env.__init__`이 `holder`를 받게 하고 없으면 지금처럼 `DbHolder.fixed(...)`. `_count`는 이 파일에 작은 헬퍼. `pool2` · `conn2`는 conftest의 두 번째 시험 DB fixture. `run_mode_sender`는 `service_bridge.ros.run_mode_sender` 모듈.)

`test_bridge_node.py`(DOMAIN 58):

```python
def test_estop_topic_reaches_state_and_wakes(spin, pool, conn, seeded):
    st = EStopState()
    bridge = BridgeNode(pool, estop_state=st, parameter_overrides=_mode("TEST"))
    pub = peer_publisher(EStop, "estop")        # contract 이름 · LATCHED QoS로 내는 시험 노드
    pub.publish(EStop(active=True, source="ADMIN", stamp=Time(sec=500, nanosec=0)))
    assert spin_until(bridge, lambda: st.active() is True)
    assert spin_until(bridge, lambda: conn.execute(
        "select count(*) from admin_action where action='ESTOP'").fetchone()[0] == 1, timeout=5)

def test_estop_url_parameter(ros, pool):
    b = BridgeNode(pool, parameter_overrides=[*_mode("TEST"), Parameter("estop_url", value="http://h:8100/estop")])
    assert b.estop_url == "http://h:8100/estop"
    assert BridgeNode(pool, parameter_overrides=_mode("TEST")).estop_url == ""
```

(`spin` · `spin_until` · 시험 발행 노드는 이 파일의 기존 헬퍼 이름을 따름. 없으면 `test_report_trip_round_trip`(:79)의 꼴로 만든다.)

- [ ] **Step 2: 실패 확인** 브리지 시험 `test_convert.py` → `AttributeError: module 'service_bridge.ros.convert' has no attribute 'estop'` · `KeyError: 'lock'`, `test_run_mode_sender.py -k estop` · `test_bridge_node.py -k estop` → `TypeError`(새 인자)로 FAIL. `test_mode_switch.py -k estop`은 `ImportError`(Task 5 이름)로 FAIL.
- [ ] **Step 3: 구현** 위 Interfaces. `_tick`의 지금 순서(`_collect` → DB → `_send` → `_notify`)는 그대로 두고 DB 칸 맨 앞에 정지 기록 연결 하나만 더한다. 그래서 같은 틱의 `read_run_mode`가 방금 커밋한 PAUSE를 읽어 바로 central에 보낸다. `Rig.on` 칸은 기본 빈 사전.
- [ ] **Step 4: 통과 확인** `test_convert.py` · `test_run_mode_sender.py` · `test_bridge_node.py` 통과(기존 시험 포함), `test_mode_switch.py`는 `-k "not estop_during_switch"`로 통과. `test_estop_during_switch_no_dup_rows`는 Task 5 Step 4에서 본다. ruff.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/ros/convert.py pc/service_bridge/service_bridge/ros/run_mode_sender.py pc/service_bridge/service_bridge/ros/bridge_node.py pc/service_bridge/test/test_convert.py pc/service_bridge/test/test_run_mode_sender.py pc/service_bridge/test/test_bridge_node.py pc/service_bridge/test/test_mode_switch.py` → `feat(bridge): /safety/estop 구독, 1초 확인에서 정지 기록(ACK와 다른 트랜잭션), robots.lock (ES-04 4-1)`

### Task 5: 해제 명령 `estop_release`(관리 명령 outbox)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/admin_commands.py:15-24`(`CommandSpec`), `:45-58`(`COMMANDS`), `:197-203`(`_view_of`), `:222-234`(`place_command`), `:323-353`(`SendItem` · `pending_sends`), `:365-389`(`_report` · `record_reply`)
- Modify: `pc/service_bridge/service_bridge/ros/convert.py:103-122`(`command_request`), `ros/command_sender.py:219-244`(`_send`)
- Test: `pc/service_bridge/test/test_admin_commands.py`, `test_command_sender.py`

**Interfaces:**
- Consumes: Task 2 `EStopView` · `UNKNOWN` · `record_estop_locked`.
- Produces:
  - `CommandSpec.target_field: str | None`, 새 칸 `final_on_reply: bool = False`.
  - `COMMANDS["estop_release"] = CommandSpec("EStopRelease", None, ("ESTOP_RELEASE",), final_on_reply=True)`.
  - `place_command(conn, req, *, estop: Callable[[], EStopView] = lambda: UNKNOWN)`. `req.command == "estop_release"`이면 `_place_release`(트랜잭션 하나): `run_state FOR UPDATE` → `_replay_or_conflict` → `view = estop()`; `view.active`가 `None`이면 `PlaceError(409, "ESTOP", "비상정지 값을 아직 모름", {"estop": "UNKNOWN"})`, `False`면 `PlaceError(409, "NOT_ESTOP", "비상정지 중이 아님")` → **`record_estop_locked(conn, view)`**(첫 틱이 늦거나 실패했어도 같은 잠금 아래 그 `stamp`의 PAUSE · `ESTOP` 줄을 먼저 씀. 이미 있으면 아무것도 안 씀) → `_insert_release(conn, req, view)`: `INSERT ... (account_id, 'ESTOP_RELEASE', NULL, NULL, NULL, request_id, 'SENT', {via, confirm, stamp: view.stamp_json()})`(같은 `_KeyRace` 처리). 답 `AdminCommandView(request_id, "estop_release", "", "SENT", "", None)`. 설계 4-3의 `write_run_mode(..., "estop_release")`는 `record_estop_locked`가 대신한다(PAUSE를 쓰는 길 하나, 4-1. Task 12에서 설계를 고침).
  - 대상이 없는 명령의 `target`은 어디서나 `""`(`_view_of` · `pending_sends` · `_report`: `target_field`가 `None`이면 `""`).
  - `SendItem.stamp: tuple[int, int] | None = None`(`pending_sends`가 `payload["stamp"]`에서 읽음).
  - `record_reply`: 명령의 `final_on_reply`가 참이고 `accepted`면 `result='ACCEPTED'`와 함께 `write_final(... "ACCEPTED", "", "")`(끝 상태가 NULL일 때만). 거절은 지금 길 그대로(`REJECTED` + `write_final`). 서명은 바꾸지 않는다.
  - `convert.command_request(srv, request_id, target, mark_missing=None, basket="", force=None, zone_ids=(), stamp=None)`: `srv == "EStopRelease"`면 `EStopRelease.Request(request_id=request_id, stamp=Time(sec=stamp[0], nanosec=stamp[1]))`. `_send`가 `item.stamp`를 넘긴다. `CommandSender.start`는 고치지 않는다(`ALL_COMMANDS`에서 클라이언트를 만들므로 `/safety/release` 클라이언트가 저절로 생김).

- [ ] **Step 1: 실패하는 시험** (`test_admin_commands.py`, ROS 없음. `_req(command, key, account, target="")`는 `AdminCommandIn(command, key, account, target)`을 만드는 이 파일의 기존 꼴. 시작 run_mode는 seed의 RUN)

```python
ACTIVE = EStopView(True, "ADMIN", (600, 7))

def _rows(conn, action, via=None): ...   # Task 2와 같은 꼴

def test_release_from_run_commits_pause_and_outbox_together(pool, conn, seeded):
    admin = seeded["accounts"]["admin"]
    with pool.connection() as c:                                            # 다른 연결에서 커밋을 봄
        out = place_command(c, _req("estop_release", "k-r1", admin), estop=lambda: ACTIVE)
    assert (out.command, out.target, out.result) == ("estop_release", "", "SENT")
    assert read_run_mode(conn) == "PAUSE"
    row = conn.execute("select action, trip_id, robot_id, account_id, payload from admin_action where request_id='k-r1'").fetchone()
    assert row[:4] == ("ESTOP_RELEASE", None, None, admin) and row[4]["stamp"] == {"sec": 600, "nanosec": 7}
    assert (_rows(conn, "SERVICE_PAUSE", "estop"), _rows(conn, "ESTOP")) == (1, 1)

def test_release_rolls_back_pause_when_outbox_fails(conn, seeded, monkeypatch):
    monkeypatch.setattr(admin_commands, "_insert_release", lambda *a: (_ for _ in ()).throw(RuntimeError("쓰기 실패 흉내")))
    with pytest.raises(RuntimeError):
        place_command(conn, _req("estop_release", "k-r1b", seeded["accounts"]["admin"]), estop=lambda: ACTIVE)
    assert read_run_mode(conn) == "RUN" and _rows(conn, "ESTOP") == 0      # 같은 트랜잭션이라 함께 되돌림

def test_release_after_failed_first_tick_keeps_estop_row(pool, conn, seeded):
    st = EStopState(); st.put(ACTIVE)                                       # 첫 틱은 잠금 대기로 실패해 아무것도 못 씀
    with pool.connection() as c:
        place_command(c, _req("estop_release", "k-r1c", seeded["accounts"]["admin"]), estop=st.get)
    st.put(EStopView(False, "ADMIN", (600, 7)))                             # 해제가 먼저 들어옴
    with pool.connection() as c:
        assert record_estop(c, st.get()) is False                           # 다음 틱은 False라 쓰지 않음
    ids = dict(conn.execute("select action, action_id from admin_action where action in ('ESTOP', 'ESTOP_RELEASE')").fetchall())
    assert set(ids) == {"ESTOP", "ESTOP_RELEASE"} and ids["ESTOP"] < ids["ESTOP_RELEASE"]
    assert conn.execute("select payload->'stamp' from admin_action where action='ESTOP'").fetchone()[0] == {"sec": 600, "nanosec": 7}

def test_release_rejected_while_unknown(conn, seeded):
    out = place_command(conn, _req("estop_release", "k-r2", seeded["accounts"]["admin"]))   # 기본 = 모름
    assert (out.status, out.code, out.detail) == (409, "ESTOP", {"estop": "UNKNOWN"})
    assert read_run_mode(conn) == "RUN" and _rows(conn, "ESTOP") == 0

def test_release_rejected_when_not_estop(conn, seeded):
    out = place_command(conn, _req("estop_release", "k-r3", seeded["accounts"]["admin"]), estop=lambda: EStopView(False))
    assert (out.status, out.code) == (409, "NOT_ESTOP")

def test_release_replay_before_estop_check(conn, seeded):
    admin = seeded["accounts"]["admin"]
    place_command(conn, _req("estop_release", "k-r4", admin), estop=lambda: ACTIVE)
    again = place_command(conn, _req("estop_release", "k-r4", admin), estop=lambda: EStopView(False))
    assert again.replayed and again.result == "SENT"

def test_pending_release_item_carries_stored_stamp(conn, seeded):
    place_command(conn, _req("estop_release", "k-r5", seeded["accounts"]["admin"]), estop=lambda: ACTIVE)
    [item] = [i for i in pending_sends(conn, 15.0) if i.request_id == "k-r5"]
    assert (item.command, item.target, item.stamp) == ("estop_release", "", (600, 7))

def test_release_reply_is_final(conn, seeded):
    place_command(conn, _req("estop_release", "k-r6", seeded["accounts"]["admin"]), estop=lambda: ACTIVE)
    record_reply(conn, "k-r6", True, "", "")
    assert conn.execute("select result, final_result from admin_action where request_id='k-r6'").fetchone() == ("ACCEPTED", "ACCEPTED")
    ev = conn.execute("select data from ws_event where type='command_result' order by seq desc limit 1").fetchone()[0]
    assert (ev["command"], ev["target"], ev["result"]) == ("estop_release", "", "ACCEPTED")

def test_release_invalid_request_is_rejected(conn, seeded):
    place_command(conn, _req("estop_release", "k-r7", seeded["accounts"]["admin"]), estop=lambda: ACTIVE)
    record_reply(conn, "k-r7", False, "INVALID_REQUEST", "stamp mismatch")
    assert conn.execute("select result, final_result from admin_action where request_id='k-r7'").fetchone() == ("REJECTED", "REJECTED")

def test_trip_command_reply_still_not_final(conn, seeded):   # 기존 동작 지킴
    key, _ = _held_force_ship(conn, seeded)                  # 이 파일의 기존 force_ship 준비 꼴
    record_reply(conn, key, True, "", "")
    assert conn.execute("select final_result from admin_action where request_id=%s", (key,)).fetchone()[0] is None
```

(`ws_event`의 순서 칸 이름은 스키마에서 확인. `_held_force_ship`이 없으면 기존 force_ship 시험의 준비를 그대로 옮긴 작은 헬퍼. `admin_commands`는 모듈.)

`test_command_sender.py`(ROS, DOMAIN 57). 이 파일의 `FakeFleet`(:57-117)에 `/safety/release`(`EStopRelease`, contract 이름) 서버를 더하고 `received`에 `("estop_release", request_id, (sec, nanosec))`를 적는다. `delay`는 수 또는 `delay(i) -> 초` 함수를 받게 한다(기존 `delay=3.0` 호출은 그대로). `EStopRelease`는 `importorskip` 뒤에서 가져온다.

```python
def _place_release(conn, seeded, view):
    key = str(uuid.uuid4())
    v = place_command(conn, AdminCommandIn("estop_release", key, seeded["accounts"]["admin"], ""), estop=lambda: view)
    assert not hasattr(v, "code"), v
    return key

def test_release_resend_uses_stored_stamp(spin, pool, conn, seeded):
    st = EStopState(); st.put(EStopView(True, "ADMIN", (700, 1)))
    key = _place_release(conn, seeded, st.get())
    st.put(EStopView(True, "ADMIN", (800, 2)))                    # 그사이 새 정지(메모리 값이 바뀜)
    fleet = FakeFleet(delay=lambda i: REPLY_TIMEOUT_SEC + 1.0 if i == 0 else 0.0)   # 첫 요청만 늦게 답함
    bridge = _bridge(pool, estop_state=st)
    spin(fleet.node, bridge)
    assert _until(lambda: _final(conn, key) == "ACCEPTED", 10)
    assert len(fleet.received) >= 2
    assert {r[2] for r in fleet.received} == {(700, 1)} and {r[1] for r in fleet.received} == {key}

def test_release_unanswered_five_times_is_unconfirmed(spin, pool, conn, seeded):
    key = _place_release(conn, seeded, EStopView(True, "ADMIN", (710, 3)))
    fleet = FakeFleet(delay=3.0)                                  # 받지만 한도(2 s) 안에 답하지 않음
    bridge = _bridge(pool)                                        # 기본 창 15 s
    spin(fleet.node, bridge)
    assert _until(lambda: _final(conn, key) == "UNCONFIRMED", 25)
    assert fleet.received == [("estop_release", key, (710, 3))] * 5
    assert _alerts(conn) == 1
    time.sleep(1.5)
    assert len(fleet.received) == 5                               # 여섯 번째 보냄 없음
```

(서버가 없는 경로는 보낸 횟수를 세지 않으므로(`command_sender.py:231-232`) 다섯 번 시험은 받기만 하고 늦게 답하는 대역으로 한다. 기존 `test_silent_fleet_gets_five_tries_then_unconfirmed`(:240)과 같은 꼴.)

- [ ] **Step 2: 실패 확인** 브리지 시험 `test_admin_commands.py -k release` → `KeyError: 'estop_release'` 또는 `TypeError`(`estop` 인자)로 FAIL. `test_command_sender.py -k release` → 같은 이유로 FAIL.
- [ ] **Step 3: 구현** 위 Interfaces. `_place`(`:236-284`)의 `else` 갈래(로봇 대상)는 `target_field`가 `None`인 명령을 받지 않으므로 `place_command`에서 먼저 `_place_release`로 가른다. `test_commands_and_arms_match_contract`(:159-165)는 그대로 통과해야 한다(contract `estop_release`의 타입이 `fleet_interfaces/srv/EStopRelease`).
- [ ] **Step 4: 통과 확인** 브리지 시험 `test_admin_commands.py` · `test_command_sender.py` · `test_command_sender_stale.py` · `test_commands.py` · `test_mode_switch.py`(이제 `test_estop_during_switch_no_dup_rows` 포함) 통과. ruff.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/core/admin_commands.py pc/service_bridge/service_bridge/ros/convert.py pc/service_bridge/service_bridge/ros/command_sender.py pc/service_bridge/test/test_admin_commands.py pc/service_bridge/test/test_command_sender.py` → `feat(bridge): 해제 명령 estop_release — 같은 잠금 아래 정지 기록 보장, 접수 때 stamp 고정, 답이 곧 최종 결과 (ES-04 4-3)`

### Task 6: 마감 종료 판정(부록 A 3번)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/close.py:86-90`(`cancel_close`), `:132-150`(`_cancel`), `:161-188`(`_finish`), `:484-491`(`confirm_close`), `:494-`(`_confirm`)
- Modify: `pc/service_bridge/test/test_close.py` 머리 import(정지 없음 묶음)
- Test: `pc/service_bridge/test/test_close.py`

**Interfaces:**
- Produces: `cancel_close(conn, close_id, account_id, key, note, *, estop: Callable[[], bool | None] = lambda: None)`, `confirm_close(conn, close_id, account_id, key, resolutions, *, estop=lambda: None)`. 둘 다 `_finish(..., estop)`로 넘긴다.
- `_finish`: `run_state FOR UPDATE`(지금 `close.py:171`) → `CLOSE_START`의 `action_id`와 `run_mode_before`를 읽음 → **잠금 뒤 `estop()`을 먼저 보고**, 그다음 별도 SELECT `SELECT 1 FROM admin_action WHERE action IN ('ESTOP', 'ESTOP_RELEASE') AND action_id > %s LIMIT 1` → 값이 `True` · `None`이거나 그 줄이 있으면 `restore = "PAUSE"`, 아니면 `restore = before`. `write_run_mode(conn, restore, ...)`, `release_acked_at = CASE WHEN restore = 'PAUSE' ...`, payload `{"run_mode_before": before, "run_mode_after": restore, **extra}`(지금은 두 칸 모두 `restore`), `CloseOk(..., restore, ...)`. 잠금 순서(7001 → `stock_close` → `run_state`)는 바꾸지 않는다.

- [ ] **Step 1: 실패하는 시험** (`test_close.py`. 이 파일의 `admin` fixture, `_counting`(:280, 마감 시작 + 실사 열기), `_save_all`(:307, 전 상품 저장. 없으면 확정이 `_finish` 전에 `NOT_COUNTED`로 막힘), `_actions`, `_set_mode`, `_wait_lock_waiters`(:203), `_run`(:214), `conn_factory`를 쓴다. `close_mod`는 원래 모듈)

```python
import service_bridge.core.close as close_mod
from service_bridge.core.estop import EStopView, record_estop

def _ready(conn, admin, seeded) -> int:
    cid = _counting(conn, admin)
    _save_all(conn, admin, cid, seeded)
    return cid

def _finish(conn, cid, admin, how, estop):
    if how == "confirm":
        return close_mod.confirm_close(conn, cid, admin, _key(), {}, estop=estop)
    return close_mod.cancel_close(conn, cid, admin, _key(), None, estop=estop)

def _end(conn, cid, how):
    action = "CLOSE_CONFIRM" if how == "confirm" else "CLOSE_CANCEL"
    p = conn.execute("select payload from admin_action where close_id=%s and action=%s", (cid, action)).fetchone()[0]
    acked = conn.execute("select release_acked_at is not null from stock_close where close_id=%s", (cid,)).fetchone()[0]
    return (p["run_mode_before"], p["run_mode_after"]), acked

def _estop_row(conn, sec):
    record_estop(conn, EStopView(True, "ADMIN", (sec, 0)))

def _release_row(conn, admin, sec):
    conn.execute("insert into admin_action (account_id, action, request_id, result, payload) values "
                 "(%s, 'ESTOP_RELEASE', %s, 'SENT', %s)", (admin, _key(), Jsonb({"stamp": {"sec": sec, "nanosec": 0}})))

@pytest.mark.parametrize("how", ["confirm", "cancel"])
@pytest.mark.parametrize("value", [True, None])
def test_close_finish_pause_by_value(conn, admin, seeded, how, value):
    cid = _ready(conn, admin, seeded)
    out = _finish(conn, cid, admin, how, lambda: value)
    assert out.run_mode == "PAUSE" and read_run_mode(conn) == "PAUSE"
    assert _end(conn, cid, how) == (("RUN", "PAUSE"), True)

@pytest.mark.parametrize("how", ["confirm", "cancel"])
@pytest.mark.parametrize("case, want", [("before", "RUN"), ("estop_after", "PAUSE"), ("release_after", "PAUSE")])
def test_close_finish_by_rows(conn, admin, seeded, how, case, want):
    if case == "before":                                   # 시작 전 기록은 세지 않음
        _estop_row(conn, 900); _release_row(conn, admin, 900); _set_mode(conn, "RUN")
    cid = _ready(conn, admin, seeded)
    if case == "estop_after":
        _estop_row(conn, 901)                              # ESTOP 줄만
    if case == "release_after":
        _release_row(conn, admin, 902)                     # ESTOP_RELEASE 줄만
    out = _finish(conn, cid, admin, how, lambda: False)
    assert out.run_mode == want and read_run_mode(conn) == want
    assert _end(conn, cid, how) == (("RUN", want), want == "PAUSE")

@pytest.mark.parametrize("how", ["row", "value"])
def test_finish_reads_estop_after_lock(conn, conn_factory, admin, seeded, how):
    cid = _ready(conn, admin, seeded)
    holder, closer = conn_factory(), conn_factory()
    flag, out = [False], []
    with holder.transaction():
        holder.execute("SELECT 1 FROM run_state WHERE id = 1 FOR UPDATE")
        t = _run(lambda: close_mod.cancel_close(closer, cid, admin, _key(), None, estop=lambda: flag[0]), out)
        _wait_lock_waiters(conn, 1)                        # 종료가 run_state를 기다림
        if how == "row":
            _estop_row(holder, 903)                        # 기다리는 동안 정지 기록이 커밋됨
        else:
            flag[0] = True                                 # 기다리는 동안 메모리 값이 정지로
    t.join(10)
    assert not t.is_alive() and out[0].run_mode == "PAUSE"

@pytest.mark.parametrize("first", ["finish", "estop"])
def test_finish_and_estop_record_race(conn, conn_factory, admin, seeded, first):
    cid = _ready(conn, admin, seeded)
    holder, closer, rec = conn_factory(), conn_factory(), conn_factory()
    out_f, out_e = [], []
    view = EStopView(True, "TABLET", (904, 0))
    jobs = {"finish": lambda: _run(lambda: close_mod.cancel_close(closer, cid, admin, _key(), None,
                                                                 estop=lambda: False), out_f),
            "estop": lambda: _run(lambda: record_estop(rec, view), out_e)}
    second = "estop" if first == "finish" else "finish"
    with holder.transaction():
        holder.execute("SELECT 1 FROM run_state WHERE id = 1 FOR UPDATE")
        t1 = jobs[first](); _wait_lock_waiters(conn, 1)
        t2 = jobs[second](); _wait_lock_waiters(conn, 2)
    t1.join(10); t2.join(10)
    assert not t1.is_alive() and not t2.is_alive()         # 교착 없음
    assert read_run_mode(conn) == "PAUSE"                  # 어느 쪽이 먼저든 끝 값은 PAUSE
    want = "RUN" if first == "finish" else "PAUSE"         # 종료가 먼저면 RUN을 쓰고, 정지 기록이 곧 PAUSE로
    assert out_f[0].run_mode == want and _end(conn, cid, "cancel") == (("RUN", want), want == "PAUSE")
```

(`conn`은 autocommit이라 `record_estop(conn, …)`의 `conn.transaction()`이 바로 커밋된다. `holder.transaction()` 안의 `_estop_row(holder, …)`는 savepoint가 되고 바깥 커밋에 함께 커밋된다. `record_estop`은 `holder`가 이미 쥔 `run_state` 잠금을 다시 잡아도 같은 트랜잭션이라 기다리지 않는다.)

- [ ] **Step 2: 실패 확인** 브리지 시험 `test_close.py -k "finish_pause or finish_by_rows or after_lock or record_race"` → `TypeError: cancel_close() got an unexpected keyword argument 'estop'`(FAIL).
- [ ] **Step 3: 구현** 위 Interfaces. 기존 시험 묶음은 Task 3과 같은 방식으로 머리에서 `confirm_close = partial(close_mod.confirm_close, estop=lambda: False)` · `cancel_close = partial(...)`(호출 줄은 그대로. "정지 없음"에서 RUN 복원을 보는 :118-135 · :602-641 같음 비교가 그대로 통과). 마감 보완 PR 1이 넣은 `counted_qty` 기대값(`test_count_view_carries_counted_qty` 등)은 손대지 않는다.
- [ ] **Step 4: 통과 확인** 브리지 시험 `test_close.py` 전부 통과. ruff.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/core/close.py pc/service_bridge/test/test_close.py` → `feat(bridge): 마감 종료 — 정지 중 · 값 모름 · 마감 중 정지 기록이면 PAUSE 유지 (D-01, 부록 A 3)`

### Task 7: 웹 묶기(작업 모드 · 마감 · 해제 · 스냅샷 · `work_state`)

**Files:**
- Modify: `pc/service_bridge/service_bridge/main.py`(`build`)
- Modify: `pc/service_bridge/service_bridge/core/snapshot.py:95-102`(`work_state`), `:105-127`(`admin_snapshot`)
- Modify: `pc/service_bridge/service_bridge/web/app.py:266`(`create_app`), `:450-494`(`robots_ticker`), `:660-707`(`post_admin_command`), `:709-738`(`post_run_mode`), `:916-938`(마감 확정 · 취소), `:981-988`(`GET /api/admin/commands/{request_id}`), `_admin_snapshot`과 `get_snapshot`(:990-1008), WS 첫 스냅샷
- Test: `pc/service_bridge/test/test_web.py`, `test_bridge_node.py`(`test_build_wires_switcher_ports` 옆)

**Interfaces:**
- Consumes: Task 2 · 3 · 5 · 6.
- Produces:
  - `work_state(mode, central, run_mode, close=None, switch=None, estop: EStopView = UNKNOWN)` → 기존 칸 + `"estop": estop.body()`. `admin_snapshot(..., estop=UNKNOWN, estop_url="")` → 기존 칸 + `"estop_url": estop_url`, `work_state`에 `estop`.
  - `create_app(db, wake_dispatch, wake_commands=..., wake_run_mode=..., switcher=None, estop: EStopState | None = None, estop_url: str = "")`(없으면 새 `EStopState()` = 모름). `app.state.estop`.
  - `post_run_mode`: `set_run_mode(..., estop=estop.active)`. 마감 확정 · 취소: `confirm_close(..., estop=estop.active)` · `cancel_close(..., estop=estop.active)`.
  - `post_admin_command`: `spec.target_field`가 `None`이면 **`body.model_fields_set - {"account_id"}`가 비어 있지 않을 때 400 `BAD_REQUEST`**(값이 `null`이어도 칸을 보냈으면 거절. `_CommandBody`(:166-175)의 기본값 칸 `via` · `confirm`도 보냈으면 거절), `target = ""`, `place_command(conn, req, estop=estop.get)`.
  - `GET /api/admin/commands/{request_id}`: 대상 없는 명령은 `target` `""`, `trip_status` 칸 없음(지금 대상이 운반 건일 때만 넣는 규칙 그대로).
  - `robots_ticker`: 비교 값에 `estop.version`을 더해 바뀌면 `work_state`를 다시 보냄(`work_state(..., estop=estop.get())`).
  - `main.build`: `estop = EStopState()`; `BridgeNode(db, ..., estop_state=estop, **node_kwargs)`; `create_app(..., estop=estop, estop_url=node.estop_url)`.

- [ ] **Step 1: 실패하는 시험** (`test_web.py`. `_make_client`(:40-56)에 `estop=None` 인자: 없으면 `EStopState()`에 늘 `EStopView(False, "ADMIN", (1, 0))`를 넣음(기존 [작업 시작] 시험이 그대로 통과), `create_app(..., estop=st, estop_url="http://localhost:8100/estop")`, `c.estop = st`)

```python
def test_run_mode_run_rejected_while_estop(client, seeded):
    client.estop.put(EStopView(True, "ADMIN", (10, 0)))
    r = _run(client, seeded, mode="RUN")
    assert r.status_code == 409 and r.json()["code"] == "ESTOP" and r.json()["detail"] == {"estop": "ACTIVE"}

def test_run_mode_run_rejected_while_unknown(seeded, ...):
    c = _make_client(..., estop=EStopState())                      # 값 모름
    r = _run(c, seeded, mode="RUN")
    assert (r.status_code, r.json()["detail"]) == (409, {"estop": "UNKNOWN"})

def test_estop_release_command(client, conn, seeded):
    admin = seeded["accounts"]["admin"]
    client.estop.put(EStopView(True, "ADMIN", (11, 5)))
    r = client.post("/api/admin/commands/estop_release", json={"account_id": admin}, headers=_key_header())
    assert r.status_code == 202 and r.json()["target"] == "" and client.wake_cmd.count == 1
    g = client.get(f"/api/admin/commands/{r.json()['request_id']}")
    assert g.status_code == 200 and g.json()["target"] == "" and "trip_status" not in g.json()
    client.estop.put(EStopView(False, "ADMIN", (12, 0)))
    r2 = client.post("/api/admin/commands/estop_release", json={"account_id": admin}, headers=_key_header())
    assert (r2.status_code, r2.json()["code"]) == (409, "NOT_ESTOP")

@pytest.mark.parametrize("extra", [{"robot_id": "pode1"}, {"trip_id": None}, {"via": "button"}, {"confirm": {}}])
def test_estop_release_takes_account_only(client, seeded, extra):
    client.estop.put(EStopView(True, "ADMIN", (14, 0)))
    r = client.post("/api/admin/commands/estop_release", json={"account_id": seeded["accounts"]["admin"], **extra},
                    headers=_key_header())
    assert (r.status_code, r.json()["code"]) == (400, "BAD_REQUEST")

def test_snapshot_has_estop_url_and_state(client, seeded):
    d = client.get("/api/snapshot", params={"view": "admin"}).json()
    assert d["estop_url"] == "http://localhost:8100/estop"
    assert d["work_state"]["estop"] == {"active": False, "source": "ADMIN", "stamp": {"sec": 1, "nanosec": 0}}

def test_estop_change_sends_work_state(client, seeded):
    with client.websocket_connect("/ws/admin") as wa:
        recv(wa)
        t = threading.Thread(target=client.estop.put, args=(EStopView(True, "TABLET", (13, 0)),)); t.start(); t.join(2)
        m = recv_until(wa, "work_state")
        assert m["data"]["estop"] == {"active": True, "source": "TABLET", "stamp": {"sec": 13, "nanosec": 0}}

def test_close_confirm_keeps_pause_while_estop_web(client, conn, seeded):
    # 기존 마감 확정 시험(:1412 근처) 꼴로 RUN에서 마감 → 실사 열기 → 전 상품 수량 저장 → 정지 값 True → 확정 답 run_mode == "PAUSE"
```

기존 같음 비교(:249 · :334 · :428 · :992 근처 `work_state` 사전)에 `"estop": {"active": False, "source": "ADMIN", "stamp": {"sec": 1, "nanosec": 0}}`를 더한다(마감 보완 PR 1이 넣은 `counted_qty` 칸은 그대로 둠). `test_bridge_node.py`의 `test_build_wires_switcher_ports`(:275)에 `app.state.estop is node.estop_state` 확인 한 줄.

- [ ] **Step 2: 실패 확인** 브리지 시험 `test_web.py -k estop` → `TypeError: create_app() got an unexpected keyword argument 'estop'`(FAIL).
- [ ] **Step 3: 구현** 위 Interfaces. `estop.active`는 메서드 그대로 넘긴다(요청마다 잠금 뒤에 읽히게). `BUSY_ERRORS` 처리 · `wake_commands()`는 다른 명령과 같다.
- [ ] **Step 4: 통과 확인** 브리지 시험 `test_web.py` · `test_web_loop.py` · `test_snapshot_events.py` · `test_bridge_node.py` 통과. ruff.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/main.py pc/service_bridge/service_bridge/core/snapshot.py pc/service_bridge/service_bridge/web/app.py pc/service_bridge/test/test_web.py pc/service_bridge/test/test_bridge_node.py` → `feat(bridge): 웹 — 작업 모드 · 마감 · 해제에 정지 값, work_state.estop, 스냅샷 estop_url (ES-04 · ES-05)`

### Task 8: 복제 정리 한 줄(R2-12 ㉮)

**Files:**
- Modify: `pc/service_bridge/service_bridge/tools/clone_test_db.py:171-186`(`cleanup`), 머리 주석
- Test: `pc/service_bridge/test/test_clone_test_db.py`

**Interfaces:**
- Produces: `cleanup` 트랜잭션 안, `pause_by_tool(conn)` 앞에 `conn.execute("UPDATE admin_action SET final_result = 'UNCONFIRMED' WHERE result = 'SENT' AND final_result IS NULL")`. 돌려주는 사전의 키는 바꾸지 않는다(`test_cleanup_result`의 `out ==` 비교 그대로, 계획 판단).

- [ ] **Step 1: 실패하는 시험**

```python
def test_clone_closes_pending_safety_commands(conn, seeded):
    admin = seeded["accounts"]["admin"]
    conn.execute("insert into admin_action (account_id, action, request_id, result, payload) values "
                 "(%s, 'ESTOP_RELEASE', 'k-c1', 'SENT', %s)", (admin, Jsonb({"stamp": {"sec": 1, "nanosec": 0}})))
    conn.execute("insert into admin_action (account_id, action, robot_id, request_id, result) values "
                 "(%s, 'REINSTATE', 'pode1', 'k-c2', 'SENT')", (admin,))
    cleanup(conn)
    assert conn.execute("select count(*) from admin_action where result='SENT' and final_result is null").fetchone()[0] == 0
    assert conn.execute("select final_result from admin_action where request_id='k-c1'").fetchone()[0] == "UNCONFIRMED"
```

- [ ] **Step 2: 실패 확인** 브리지 시험 `test_clone_test_db.py -k pending` → 남은 행 2(`assert 2 == 0`, FAIL).
- [ ] **Step 3: 구현** 위 한 줄과 머리 주석 한 줄(덤프 15초 안의 `SENT` 행이 시험 DB에서 다시 보내지지 않게, 설계 8-2).
- [ ] **Step 4: 통과 확인** `test_clone_test_db.py` 전부 통과. ruff.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/tools/clone_test_db.py pc/service_bridge/test/test_clone_test_db.py` → `fix(bridge): 시험 DB 복제 정리에서 끝나지 않은 관리 명령 닫기 (R2-12)`

### Task 9: 화면 판단(`state.js` · `words.js`)

줄 번호는 `98aba33` 기준이고, 마감 보완 PR 1이 바꾼 함수는 Task 0에서 적은 병합본 줄로 읽는다(`runModeBadge`는 12-17 작업 트리 :518-525).

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/hold_buttons.py:33-43`, `web/static/admin/state.js:232-243`(`holdButtons`) — `ESTOP`을 `ROBOT_FAULT` 두 분기에
- Modify: `web/static/test/hold_buttons_cases.json`(사례 4줄)
- Modify: `web/static/admin/state.js` — `initialState`(:17-28), `applyMessage`(:57-103), `commandView`(:167-182, [장애 처리 완료]), `confirmOf`(:302-321), `runModeButton`(:508-515), `runModeBadge`, `applyRunModeReply`(:539-550), `abortResultText`(:670-676), `columns`(:795-829 카드 칸), `robotCards`(:831-837), 새 함수들
- Modify: `web/static/common/words.js` — `FSM_TEXT`(:56-66), `REJECT_REASON_TEXT` · `commandRejectText`(:149-160), `HOLD_REASON_TEXT`(:320), `ABORT_REJECT_TEXT`(:481-484), 새 `ESTOP_TEXT`
- Test: `web/static/test/admin.test.js`, `web/static/test/words.test.js`, `pc/service_bridge/test/test_hold_buttons.py`(사례 파일을 읽으므로 고칠 것 없음)

**Interfaces:**
- Produces(모두 `state.js` export, 순수 함수):
  - 상태 칸: `estop`(`work_state.estop` 그대로, 스냅샷 전 `null`), `estopUrl`(글, 스냅샷의 `estop_url`, 다음 스냅샷에 칸이 없으면 지난 값), `estopNotice`(bool). `applyMessage`의 snapshot · `work_state`가 `estop`을 읽는다. 지난 값 `active === true` → 새 값 `false`면 `estopNotice = true`. 새 값 `active === true`이면(새 정지) `estopNotice = false`(지난 해제 안내를 지움). `runMode`가 `RUN`이 되면 `false`.
  - `sameStamp(a, b) -> bool`: 둘 다 있고 `sec` · `nanosec` 값이 같음(객체가 달라도).
  - `estopPanel(s) -> null | {head, robots: [{robotId, text, tone, lock, note}], robotsNote, trips: [card], release: {enabled, note}}`: `s.estop`이 `null`이거나 `active === false`면 `null`. `head`: 정지 중 `"비상정지 중 · 누른 곳: 관리자 화면 · 14:32:05"`(`TABLET` "태블릿", `BOOT`는 `"비상정지 중 · 정지 상태로 시작함 · 14:32:05"` (계획 판단)), 모름 `"비상정지 상태를 확인하는 중입니다"`. 시각은 `stamp.sec`의 지역 시각 `HH:MM:SS`. 로봇 줄은 `estopRobotRow(r)`: `fault === "COMM_LOST"`이면 `{text: ESTOP_TEXT.robotLost, tone: "bad"}`(보고가 끊겨 마지막 값이 오래됨), `fsm_state === "ESTOP"`이면 `FSM_TEXT.ESTOP`(로봇이 실제로 보고한 정지), 그 밖은 `{text: ESTOP_TEXT.notReported, tone: "bad"}` — 카드의 `robotWord`(fault 먼저)를 쓰지 않는다(계획 판단). `lock`은 `"락 잠김"` · `"락 풀림"`, `note`는 `arm_left` · `arm_right`에 `ESTOP_TEXT.armPair`, `arm_ship`에 `ESTOP_TEXT.armShip`. `robotsNote`는 늘 `ESTOP_TEXT.robotsCaveat`(관제가 멈춰도 브리지는 마지막 목록을 보관함, 한계 4). `trips`: `columns(s)` 네 칸의 카드 가운데 `status === "HELD" && holdReason === "ESTOP"`. `release.enabled`: `active === true`이고 `commands.estop`이 보내는 중 · 기다리는 중이 아님.
  - `ESTOP_KEY = "estop"`(명령 칸 키), `startRelease(s, requestId)` = `startCommand(s, ESTOP_KEY, "estop_release", requestId)` + 칸 `stamp: s.estop.stamp`.
  - `estopReleaseRequest(s, confirmFn) -> {account_id} 본문을 만들 신호 | null`: 확인 창 글 `ESTOP_TEXT.releaseConfirm`, 취소면 `null`.
  - `releaseResultText(s) -> string | null`: **판과 따로 판 밖 자리에 그린다**(Task 10). `commands.estop`이 없으면 `null`. `error`이고 사유 `ESTOP` → `ESTOP_TEXT.releaseUnknown`; `error` 사유 `NOT_ESTOP` 또는 (`rejected` · `unknown` · `error`이고 `s.estop.active === false`) → `ESTOP_TEXT.alreadyReleased`; `rejected`이고 `s.estop.active === true`이고 `!sameStamp(s.estop.stamp, 칸.stamp)` → `ESTOP_TEXT.newStop`; 그 밖의 `rejected` · `unknown` · `error` → `ESTOP_TEXT.releaseCheck` (계획 판단); `sending` · `waiting`은 `commandText`; `done`은 `null`(해제 알림이 대신함). `command_result`와 `work_state` `false`가 어느 순서로 와도 끝 글이 같다.
  - `estopPressText(url, status) -> {text, tone}`: `url`이 비면 `{ESTOP_TEXT.noUrl, "bad"}`, `200`이면 `{ESTOP_TEXT.sent, "ok"}` (계획 판단), 그 밖(0 · 시간 초과 포함) `{ESTOP_TEXT.pressFailed, "bad"}`.
  - `runModeButton`: 지금 값이 PAUSE(버튼이 `RUN`을 보냄)이고 `!s.estop || s.estop.active !== false`면 `{..., disabled: true, note: active === true ? ESTOP_TEXT.runBlocked : ESTOP_TEXT.runUnknown}`. 이 검사는 전환 · 마감 검사보다 먼저(서버 순서와 같음). [서비스 정지] 쪽은 그대로.
  - `applyRunModeReply`: 409 `ESTOP`이면 `detail.estop === "UNKNOWN"`에 따라 두 글을 `runModeError`에, `runModeRetry: false`. 그 밖의 오류는 `runModeRetry: true`(지금 동작).
  - `runModeNote(s, {gotState, accountId}) -> string`: `app.js`(작업 트리 :911-916)의 식을 옮김. 버튼 안내가 먼저, 그다음 `runModeError`(`runModeRetry`일 때만 뒤에 " 다시 누르세요."), 그다음 계정 안내. 화면은 이 글을 그대로 그린다.
  - `runModeBadge`(병합본): ② 뒤 `s.estop && s.estop.active === true`면 `parts.push("비상정지")`, 그때 tone `bad`, 아니면 지금 `warn` (계획 판단).
  - `commandView`: `FAULT_RESOLVED_ARMS`의 [장애 처리 완료] 버튼은 `s.estop?.active === true`면 `disabled: true`, `note: ESTOP_TEXT.faultBlocked`(팔이 마지막으로 `ERROR`를 보고한 뒤 정지 신호가 먼저 와도 꺼짐, 설계 5-3).
  - `columns` 카드에 `holdReason`(HELD일 때 `t.hold_reason`, 아니면 `null`)과 `placed`(수).
  - `confirmOf`: `kind`가 `force_ship` · `requeue_trip`이고 `card.holdReason === "ESTOP" && card.placed === 0`이면 줄 끝에 `ESTOP_TEXT.emptyBasket`.
  - `robotCards`: `arm_ship`이 고장(`fsm_state === "ERROR"` 또는 `fault`가 있고 `NONE`이 아님)이면 `note: ESTOP_TEXT.armShipError`(평소 고장에도 같은 글, 설계 6장).
  - `abortResultText`: 거절(`rejected` · `error`)이고 사유가 `ORDER_STATE` · `FORCE_NOT_HELD` 가운데 하나이고 `s.trips[tripId].hold_reason === "ESTOP"`이면 `ESTOP_TEXT.abortHeld`. `ABORT_REJECT_TEXT`에 실제 사유 코드 `ORDER_STATE` · `NOT_FOUND`도 더함(`fleet_core/common/commands.py:14-16`의 `FORCE_NOT_HELD = "ORDER_STATE"`, `FORCE_UNKNOWN_ORDER = "NOT_FOUND"`, 계획 판단).
- `words.js`:
  - `commandRejectText("ESTOP")`는 코드 괄호 없이 `REJECT_REASON_TEXT.ESTOP` 글만, `commandText`는 사유가 `ESTOP`이면 관제가 붙인 원문(`detail`)을 붙이지 않는다(계획 판단, 화면 글 규칙).
  - `ESTOP_TEXT`(설계 6장 글 그대로, 괄호 계획 판단 표시는 위):
    - `runBlocked` "비상정지 중이라 작업을 시작할 수 없습니다. 먼저 비상정지를 해제하세요." / `runUnknown` "비상정지 상태를 아직 확인하지 못해 작업을 시작할 수 없습니다."
    - `noUrl` "비상정지 장치 주소가 설정되지 않았습니다." / `pressFailed` "비상정지 신호를 보내지 못했습니다. 다시 누르고, 그래도 안 되면 Pode는 전원을 끄세요. 팔은 전원을 끄지 말고 작업 구역에서 물러나세요." / `sent` "비상정지 요청을 보냈습니다. 로봇 상태 칸에서 멈췄는지 확인하세요."
    - `releaseConfirm` "비상정지를 해제합니다. 해제해도 서비스는 정지 상태로 남고, 위쪽 [작업 시작]을 눌러야 배정이 다시 시작됩니다."
    - `alreadyReleased` "비상정지는 이미 해제되어 있습니다." / `newStop` "새 비상정지가 있었습니다. 지금 상태를 확인하고 다시 해제하세요." / `releaseUnknown` "비상정지 상태를 아직 확인하지 못해 해제할 수 없습니다." / `releaseCheck` "비상정지 해제를 확인하지 못했습니다. 지금 상태를 확인하고 다시 누르세요."
    - `released` "비상정지를 해제했습니다. 서비스는 정지 상태입니다. 정리가 끝나면 [작업 시작]을 누르세요."
    - `armPair` "비상정지 중에는 팔 락을 풀 수 없습니다. 해제한 뒤 장애 처리로 정리합니다."
    - `armShip` "팔은 힘을 유지한 채 멈춰 있음. 바구니만 정리. 팔이 Pode 위에 있으면 Pode를 움직이지 않음. 해제 뒤 출고 팔이 고장으로 남으면 락을 풀었다가 다시 잠가야 대기로 돌아옵니다. 비상정지 중에 락을 바꿨어도 해제 뒤 한 번 더 합니다."
    - `armShipError` "바구니를 정리한 뒤 출고 팔 락을 풀었다가 다시 잠그면 대기로 돌아옵니다."
    - `emptyBasket` "되돌리기 전에 바구니가 비었는지 현장에서 확인하세요."
    - `abortHeld` "비상정지로 보류된 건은 중단할 수 없습니다. 주문 진행 칸의 정리 버튼으로 끝내세요." (계획 판단)
    - `faultBlocked` "비상정지 중에는 누를 수 없습니다. 해제한 뒤 누르세요." (계획 판단)
    - `notReported` "비상정지 보고 없음 · 현장에서 확인" / `robotLost` "연결 끊김 · 멈췄는지 현장에서 확인" / `robotsCaveat` "로봇 상태는 관제가 마지막으로 보낸 값입니다. 멈췄는지 현장에서도 확인하세요." (계획 판단)
    - `source` `{ADMIN: "관리자 화면", TABLET: "태블릿"}`, `boot` "정지 상태로 시작함", `checking` "비상정지 상태를 확인하는 중입니다", `lockOn` "락 잠김", `lockOff` "락 풀림", `releaseLabel` "비상정지 해제".
  - `HOLD_REASON_TEXT.ESTOP = "비상정지"`, `FSM_TEXT.ESTOP = {text: "비상정지", tone: "bad"}`.

- [ ] **Step 1: 실패하는 시험**

`hold_buttons_cases.json`에 4줄(설계 5-2 표, 단 Q6 결정 12-17: `ESTOP` 보류는 담은 수 0이면 [강제 출고 처리]를 보이지 않음 — fleet이 확정 `placed`만 세어 거절하므로. `ROBOT_FAULT` 사례는 그대로):

```json
{"status": "HELD", "hold_reason": "ESTOP", "held_from": "TRANSPORTING", "revived": false, "placed": 2, "buttons": ["force_ship"]},
{"status": "HELD", "hold_reason": "ESTOP", "held_from": "TRANSPORTING", "revived": false, "placed": 0, "buttons": ["requeue_trip"]},
{"status": "HELD", "hold_reason": "ESTOP", "held_from": "FILLING", "revived": false, "placed": 0, "buttons": ["requeue_trip"]},
{"status": "HELD", "hold_reason": "ESTOP", "held_from": "FILLING_PAUSE", "revived": false, "placed": 1, "buttons": ["force_ship", "force_partial"]}
```

`admin.test.js`(기존 헬퍼 `snap` · `wsOf`(:257) · `modeOf`(:1119)는 `work_state`에 `estop: {active: false, source: "ADMIN", stamp: {sec: 1, nanosec: 0}}`를 기본으로 넣게 고침 — 기존 [작업 시작] 시험이 그대로 통과하도록. `withClose`는 이 파일의 마감 헬퍼):

```js
const ACTIVE = { active: true, source: "ADMIN", stamp: { sec: 1765950000, nanosec: 0 } };
const OFF = { ...ACTIVE, active: false };
const at = sec => { const d = new Date(sec * 1000); return [d.getHours(), d.getMinutes(), d.getSeconds()].map(n => String(n).padStart(2, "0")).join(":"); };
const withEstop = (s, e) => applyMessage(s, { type: "work_state", data: { ...ws(s.runMode || "RUN"), estop: e } });

test("estop: 판은 정지 · 모름에 열리고 해제 상태에 닫힘", () => {
  eq(estopPanel(initialState()), null);                                   // 스냅샷 전
  const s = applyMessage(initialState(), snap({ work_state: { ...ws(), estop: ACTIVE } }));
  eq(estopPanel(s).head, `비상정지 중 · 누른 곳: 관리자 화면 · ${at(ACTIVE.stamp.sec)}`);
  ok(estopPanel(s).release.enabled);
  const u = withEstop(s, { active: null, source: "", stamp: null });
  eq(estopPanel(u).head, "비상정지 상태를 확인하는 중입니다"); ok(!estopPanel(u).release.enabled);
  eq(estopPanel(withEstop(s, OFF)), null);
});

test("estop: 해제 알림은 해제를 본 때만, 작업 시작 · 새 정지에 지움", () => {
  let s = applyMessage(initialState(), snap({ work_state: { ...ws("PAUSE"), estop: ACTIVE } }));
  s = withEstop(s, OFF); ok(s.estopNotice);
  ok(!withEstop(s, { ...ACTIVE, stamp: { sec: ACTIVE.stamp.sec + 9, nanosec: 0 } }).estopNotice);   // PAUSE 중 새 정지
  ok(!applyMessage(s, { type: "work_state", data: { ...ws("RUN"), estop: OFF } }).estopNotice);
  ok(!applyMessage(initialState(), snap({ work_state: { ...ws(), estop: OFF } })).estopNotice);
});

test("estop: 작업 시작 버튼, 409 글은 최종 글 그대로", () => {
  const s = applyMessage(initialState(), snap({ work_state: { ...ws("PAUSE"), estop: ACTIVE } }));
  eq(runModeButton(s).disabled, true);
  eq(runModeNote(s, { gotState: true, accountId: 1 }), "비상정지 중이라 작업을 시작할 수 없습니다. 먼저 비상정지를 해제하세요.");
  eq(runModeNote({ ...s, estop: { active: null, source: "", stamp: null } }, { gotState: true, accountId: 1 }),
     "비상정지 상태를 아직 확인하지 못해 작업을 시작할 수 없습니다.");
  const off = withEstop(s, OFF);                                           // 화면은 해제로 봤는데 서버는 아직 정지
  const r = applyRunModeReply(off, 409, { code: "ESTOP", detail: { estop: "ACTIVE" } });
  eq(runModeNote(r, { gotState: true, accountId: 1 }), "비상정지 중이라 작업을 시작할 수 없습니다. 먼저 비상정지를 해제하세요.");
  ok(runModeNote(applyRunModeReply(off, 503, {}), { gotState: true, accountId: 1 }).endsWith(" 다시 누르세요."));   // 기존 동작
  const run = applyMessage(initialState(), snap({ work_state: { ...ws("RUN"), estop: ACTIVE } }));
  ok(!runModeButton(run).disabled);                                       // [서비스 정지]는 그대로
});

test("estop: 배지 조각 조합(마감 보완 PR 1 병합본)", () => {
  const p = withEstop(wsOf("PAUSE", true), ACTIVE);                       // wsOf는 상태를 돌려줌(:257, 기존 배지 시험 :272)
  eq(runModeBadge(withClose(p, "COUNTING")), { text: "서비스 정지 · 마감 · 비상정지", tone: "bad" });
  eq(runModeBadge(withClose(withEstop(p, OFF), "COUNTING")), { text: "서비스 정지 · 마감", tone: "warn" });
  eq(runModeBadge(withEstop(wsOf("RUN", true), ACTIVE)), { text: "비상정지", tone: "bad" });
  eq(runModeBadge(withEstop(wsOf("RUN", true), OFF)), null);
  const both = withClose(p, "COUNTING");                                   // 마감 중 반출 제한과 판이 함께
  ok(estopPanel(both) !== null); eq(outboundAllowed(both), false);         // outboundAllowed가 병합본에 없으면 이 줄만 뺌(Task 0)
});

test("estop: 해제 결과 글 — 거절 사유", () => {
  const base = applyMessage(initialState(), snap({ work_state: { ...ws("PAUSE"), estop: ACTIVE } }));
  const sent = startRelease(base, "r-1");
  eq(releaseResultText(applyCommandReply(sent, ESTOP_KEY, 409, { code: "ESTOP" })), "비상정지 상태를 아직 확인하지 못해 해제할 수 없습니다.");
  eq(releaseResultText(applyCommandReply(sent, ESTOP_KEY, 409, { code: "NOT_ESTOP" })), "비상정지는 이미 해제되어 있습니다.");
  const waiting = applyCommandReply(sent, ESTOP_KEY, 202, {});
  const rej = applyMessage(waiting, { type: "command_result", data: { request_id: "r-1", command: "estop_release", target: "", result: "REJECTED", reason: "INVALID_REQUEST", detail: "" } });
  eq(releaseResultText(rej), "비상정지 해제를 확인하지 못했습니다. 지금 상태를 확인하고 다시 누르세요.");
  const sameCopy = withEstop(rej, { ...ACTIVE, stamp: { ...ACTIVE.stamp } });          // 같은 값의 별도 객체 = 같은 정지
  eq(releaseResultText(sameCopy), "비상정지 해제를 확인하지 못했습니다. 지금 상태를 확인하고 다시 누르세요.");
  const newer = withEstop(rej, { ...ACTIVE, stamp: { sec: ACTIVE.stamp.sec + 5, nanosec: 0 } });
  eq(releaseResultText(newer), "새 비상정지가 있었습니다. 지금 상태를 확인하고 다시 해제하세요.");
  for (const t of [releaseResultText(newer), releaseResultText(rej)]) ok(!/실패|거절/.test(t));
});

test("estop: 해제 결과 글 — 도착 순서", () => {
  const waiting = applyCommandReply(startRelease(applyMessage(initialState(), snap({ work_state: { ...ws("PAUSE"), estop: ACTIVE } })), "r-2"), ESTOP_KEY, 202, {});
  const rejected = { type: "command_result", data: { request_id: "r-2", command: "estop_release", target: "", result: "REJECTED", reason: "INVALID_REQUEST", detail: "" } };
  const offFirst = applyMessage(withEstop(waiting, OFF), rejected);          // 해제 값 먼저, 거절 나중
  const rejFirst = withEstop(applyMessage(waiting, rejected), OFF);          // 거절 먼저, 해제 값 나중
  for (const s of [offFirst, rejFirst]) {
    eq(estopPanel(s), null);                                              // 판은 닫혀도
    eq(releaseResultText(s), "비상정지는 이미 해제되어 있습니다.");          // 판 밖 글은 남음
  }
});

test("estop: 누름 결과 글", () => {
  eq(estopPressText("", 0).text, "비상정지 장치 주소가 설정되지 않았습니다.");
  eq(estopPressText("http://h:8100/estop", 0).tone, "bad");
  ok(estopPressText("http://h:8100/estop", 0).text.startsWith("비상정지 신호를 보내지 못했습니다."));
  eq(estopPressText("http://h:8100/estop", 200).tone, "ok");
});

test("estop: 담은 수 0 비상정지 보류의 확인 창 줄", () => {
  const line = "되돌리기 전에 바구니가 비었는지 현장에서 확인하세요.";
  for (const kind of ["force_ship", "requeue_trip"]) {
    ok(confirmOf(kind, { holdReason: "ESTOP", placed: 0 }).lines.includes(line));
    ok(!confirmOf(kind, { holdReason: "ESTOP", placed: 1 }).lines.includes(line));
    ok(!confirmOf(kind, { holdReason: "ROBOT_FAULT", placed: 0 }).lines.includes(line));
  }
});

test("estop: 정리 명령 답 대기 동안 보류 카드 유지 · 버튼 꺼짐", () => {
  const trip = { trip_id: "T-1", status: "HELD", hold_reason: "ESTOP", held_from: "TRANSPORTING", revived: false, items: [{ qty_placed: 0 }] };
  let s = applyMessage(initialState(), snap({ work_state: { ...ws("PAUSE"), estop: ACTIVE }, trips: [trip] }));
  s = applyCommandReply(startCommand(s, "T-1", "requeue_trip", "q-1"), "T-1", 202, {});
  const v = commandView(s, "T-1", "trip", "HELD");
  eq(v.enabled, false); ok(v.text);                                       // 기다리는 글
  eq(estopPanel(s).trips.map(c => c.tripId), ["T-1"]);
});

test("estop: 출고 팔 고장 안내 줄 · 판의 로봇 줄 · 장애 처리 완료 끔", () => {
  const robots = [{ robot_id: "arm_ship", kind: "ARM", fsm_state: "ERROR", fault: "NONE", lock: true },
                  { robot_id: "arm_left", kind: "ARM", fsm_state: "ERROR", fault: "ERROR", lock: true },   // 정지 신호보다 먼저 ERROR 보고
                  { robot_id: "pode1", kind: "POD", fsm_state: "ESTOP", fault: "NONE", lock: false },
                  { robot_id: "pode2", kind: "POD", fsm_state: "MOVING", fault: "NONE", lock: true },
                  { robot_id: "pode3", kind: "POD", fsm_state: "ESTOP", fault: "COMM_LOST", lock: true }];
  const s = applyMessage(applyMessage(initialState(), snap({ work_state: { ...ws(), estop: ACTIVE } })), { type: "robots", data: { robots } });
  eq(robotCards(s).find(r => r.robotId === "arm_ship").note, "바구니를 정리한 뒤 출고 팔 락을 풀었다가 다시 잠그면 대기로 돌아옵니다.");
  for (const st of ["IDLE", "ESTOP"]) eq(robotCards({ ...s, robots: [{ ...robots[0], fsm_state: st }] })[0].note, undefined);
  const p = estopPanel(s), row = id => p.robots.find(r => r.robotId === id);
  eq([row("pode1").text, row("pode1").lock], ["비상정지", "락 풀림"]);
  eq(row("pode2").text, "비상정지 보고 없음 · 현장에서 확인");
  eq(row("pode3").text, "연결 끊김 · 멈췄는지 현장에서 확인");
  eq(p.robotsNote, "로봇 상태는 관제가 마지막으로 보낸 값입니다. 멈췄는지 현장에서도 확인하세요.");
  ok(row("arm_ship").note.endsWith("해제 뒤 한 번 더 합니다."));
  ok(row("arm_left").note.startsWith("비상정지 중에는 팔 락을 풀 수 없습니다."));
  const fr = commandView(s, "arm_left", "robot", "ERROR").buttons[0];
  eq([fr.command, fr.disabled], ["fault_resolved", true]);
  eq(commandView(withEstop(s, OFF), "arm_left", "robot", "ERROR").buttons[0].disabled, undefined);   // 해제 뒤 켜짐(H-15)
});

test("test_abort_trip_on_estop_hold_is_explained", () => {
  const trips = { "T-1": { trip_id: "T-1", status: "HELD", hold_reason: "ESTOP" } };
  let s = { ...initialState(), trips };
  s = applyCommandReply(startCommand(s, abortKey("T-1"), "abort_trip", "a-1"), abortKey("T-1"), 202, {});
  s = applyMessage(s, { type: "command_result", data: { request_id: "a-1", command: "abort_trip", target: "T-1", result: "REJECTED", reason: "ORDER_STATE", detail: "T-1: 로봇에서 떨어진 보류" } });
  eq(abortResultText(s, "T-1"), "비상정지로 보류된 건은 중단할 수 없습니다. 주문 진행 칸의 정리 버튼으로 끝내세요.");
  ok(!/ORDER_STATE|FORCE_|HELD|ESTOP/.test(abortResultText(s, "T-1")));
  const other = { ...s, trips: { "T-1": { ...trips["T-1"], hold_reason: "ROBOT_FAULT" } } };
  eq(abortResultText(other, "T-1"), "지금은 중단할 수 없는 상태입니다. 실행 안내의 손 정리를 따르세요");
});
```

`words.test.js`:

```js
test("words: 비상정지 거절 글에 코드 · 원문이 붙지 않음", () => {
  eq(commandText({ phase: "rejected", reason: "ESTOP", detail: "estop active" }), "거절: 비상정지 중 · 해제 뒤 다시 누르세요");
  ok(commandText({ phase: "rejected", reason: "ORDER_STATE", detail: "" }).includes("(ORDER_STATE)"));   // 다른 사유는 지금 그대로
});
```

(헬퍼 `ws(runMode = "RUN")`은 `work_state` 기본 사전을 만드는 이 파일의 기존 꼴, `wsOf(mode, applied)`의 모양도 이 파일 그대로 따름. 이름이 다르면 그것을 씀. `startCommand`의 키 · 이름 인자 순서는 `state.js:109`를 따른다. `columns` 같음 비교가 있는 기존 시험은 새 칸 `holdReason` · `placed`를 기대값에 더한다.)

- [ ] **Step 2: 실패 확인** `bash test/run_headless.sh` → 새 시험 import 오류(`estopPanel` 등 없음) · 실패(FAIL). 브리지 시험 `test_hold_buttons.py` → `ESTOP` 사례 FAIL.
- [ ] **Step 3: 구현** 위 Interfaces. `hold_buttons.py`와 `holdButtons`는 조건 두 곳(`v.revived or v.hold_reason in ("ROBOT_FAULT", "ESTOP")`, 담은 수 0에 `force_ship`을 함께 보이는 분기에서 `ESTOP`은 빼서 [접수됨으로 되돌림]만, Q6)만 고치고 머리 주석에 "`ESTOP` 보류는 치움 · 격리와 같은 줄(5-2), 담은 수는 확정 `placed`"를 더한다.
- [ ] **Step 4: 통과 확인** `run_headless.sh` "결과: 통과 N · 실패 0", 브리지 시험 `test_hold_buttons.py` · `test_admin_commands.py`(HOLD 409) 통과. ruff(`hold_buttons.py`).
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/core/hold_buttons.py pc/service_bridge/service_bridge/web/static/admin/state.js pc/service_bridge/service_bridge/web/static/common/words.js pc/service_bridge/service_bridge/web/static/test/hold_buttons_cases.json pc/service_bridge/service_bridge/web/static/test/admin.test.js pc/service_bridge/service_bridge/web/static/test/words.test.js` → `feat(admin): 비상정지 판 · 해제 · 작업 시작 막기 판단과 화면 글, 비상정지 보류 정리 버튼 (ES-05)`

### Task 10: 화면 그리기(`app.js` · `index.html` · 출처 · 데모 장면)

**Files:**
- Modify: `web/static/admin/index.html:29`(버튼 켬, `id="estop"`), `:42` 앞(현황 맨 위 `<div id="estop-box" hidden>`: 머리 · 로봇 줄 · 로봇 줄 안내 · 운반 건 · [비상정지 해제]), 머리에 `<span id="estop-msg" class="mode" hidden>`(누름 결과)과 **판 밖** `<span id="estop-release-msg" class="mode" hidden>`(해제 결과), 알림 자리 `<div id="estop-notice" class="mode warn" hidden>`
- Modify: `web/static/admin/app.js` — `render()`(:867-962), 작업 모드 안내 식(작업 트리 :911-916)을 `runModeNote`로, 카드 만드는 부분을 `tripCardEl(c)`로 떼어 냄(주문 진행 칸과 판이 같이 씀), 새 `onEstopClick` · `onEstopReleaseClick`, 시작 줄(:983-998)에 이벤트
- Modify: `web/static/common/live.js`(새 `postEstop(url)`), `web/static/common/demo.js`(같은 이름, 기본 `{status: 200}`), `web/static/common/demo_scenes.js`(장면 `estop_off_first` · `estop_reject_first`)
- Modify: `web/static/admin/style.css`(판 · 빨간 줄. 기존 `close-panel` · `mode bad` 꼴을 다시 씀. 지도 자리 `.map-box` 한 규칙)
- Modify: `web/static/admin/index.html` 현황 본문 `#robots` 바로 아래 · `#cols` 위에 지도 자리 `<div id="map-box" class="map-box"><p class="map-wait">네비게이션 화면 준비 중</p></div>`(TT-123 자리 예약, 사용자 결정 12-17). 늘 보이고 상태와 상관없이 글 한 줄만. TT-123이 이 칸 안을 지도로 바꾼다
- Test: `web/static/test/demo.test.js`(출처 모양 · 장면 순서)

**Interfaces:**
- Consumes: Task 9 함수 전부.
- Produces:
  - `live.postEstop(url)`: `fetch(url, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify({source: "ADMIN"}), signal: AbortSignal.timeout(3000)})` → `{status}`(예외 · 시간 초과는 `{status: 0}`). WS · 계정과 상관없이 부름. 브라우저는 다른 출처라 미리 보내기(`OPTIONS`)를 먼저 하고, CORS 머리는 다른 PR: `feat/e-stop-node`.
  - [비상정지]: 늘 켜 둠(`disabled` 없음, `gotState` · `accountId`와 무관). 누르면 확인 없이 `postEstop(s.estopUrl)`(주소가 비면 부르지 않음) → `estopPressText`를 `#estop-msg`에 띄움(빨간 줄은 `bad`).
  - [비상정지 해제]: `estopPanel(s).release.enabled && accountId !== null`일 때 켬. 누르면 `estopReleaseRequest(s, confirm)` → `startRelease` → `source.postCommand("estop_release", {account_id: accountId}, requestId)` → `applyCommandReply(s, ESTOP_KEY, ...)` → 202면 기존 `checkCommand` 30초 확인.
  - `#estop-release-msg`: `releaseResultText(s)`가 `null`이 아니면 보임. 판(`#estop-box`)이 닫혀도 남는다.
  - `#run-mode-error`: `runModeNote(s, {gotState, accountId})` 그대로(app.js에서 글을 덧붙이지 않음).
  - `#estop-notice`: `s.estopNotice`이면 `ESTOP_TEXT.released`.
  - `#map-box`: 정적 자리(app.js가 그리지 않음). `.map-box`는 본문 너비, 높이 고정(예 `min-height: 120px`, 테두리 점선, 글 가운데 회색). 비상조치 판 · 마감 판이 열려도 순서는 판 → 로봇 카드 → 지도 자리 → 주문 진행 칸. 브리지 로봇 정보의 `yaw`(방향)는 넣지 않음(명세 3.x 변경이라 TT-123에서)
  - 판의 운반 건: `estopPanel(s).trips`를 `tripCardEl`로 그림(버튼 · 확인 창은 주문 진행 칸과 같은 `commandBox`). 로봇 줄 아래 `robotsNote` 한 줄.
  - 데모 장면 둘(관리자 화면만): 처음 스냅샷에 `estop: ACTIVE`와 비상정지 보류 건 하나. [비상정지 해제]의 `postCommand`에 202를 답한 뒤 `estop_off_first`는 `work_state`(`active=false`) → 0.5초 뒤 `command_result` `REJECTED`, `estop_reject_first`는 그 반대 순서로 낸다.
- [ ] **Step 1: 실패하는 시험** (`demo.test.js`)

```js
test("demo: postEstop은 기본 200", async () => {
  const d = makeDemo();                         // 이 파일의 기존 꼴
  eq((await d.src.postEstop("http://h:8100/estop")).status, 200);
});

for (const [scene, order] of [["estop_off_first", ["work_state", "command_result"]], ["estop_reject_first", ["command_result", "work_state"]]]) {
  test(`demo: ${scene} 해제 뒤 메시지 순서`, async () => {
    const d = makeDemo({ view: "admin", scene });
    await d.src.postCommand("estop_release", { account_id: 1 }, "r-1");
    await d.clock.advance(1000);
    eq(d.types().filter(t => order.includes(t)), order);
  });
}
```

(`makeDemo` · 시계 · 받은 메시지 종류 목록은 이 파일의 기존 헬퍼 꼴을 씀.)

- [ ] **Step 2: 실패 확인** `run_headless.sh` → `postEstop is not a function` · 장면 없음(FAIL).
- [ ] **Step 3: 구현** 위 Interfaces. 판은 접는 버튼을 두지 않는다(설계 6장). `render()`의 기존 순서는 바꾸지 않고 판 그리기를 `switch-box` 앞에 한 덩이로 더한다. 화면 글은 모두 `words.js` · `state.js`에서 가져온다(app.js에 글을 적지 않음).
- [ ] **Step 4: 통과 확인** `run_headless.sh` 통과. 브라우저(Playwright MCP 또는 손)로 `?demo=estop_off_first` · `?demo=estop_reject_first`를 열어 [비상정지 해제]를 누르고, 두 장면 모두 판이 닫힌 뒤 `#estop-release-msg`에 "비상정지는 이미 해제되어 있습니다."가 남는지, 콘솔 오류가 없는지 본다.
- [ ] **Step 5: 커밋** `git add pc/service_bridge/service_bridge/web/static/admin/index.html pc/service_bridge/service_bridge/web/static/admin/app.js pc/service_bridge/service_bridge/web/static/admin/style.css pc/service_bridge/service_bridge/web/static/common/live.js pc/service_bridge/service_bridge/web/static/common/demo.js pc/service_bridge/service_bridge/web/static/common/demo_scenes.js pc/service_bridge/service_bridge/web/static/test/demo.test.js` → `feat(admin): [비상정지] 버튼 켬, 비상조치 판 · [비상정지 해제] · 판 밖 해제 결과 그리기 (ES-05)`

### Task 11: `test_central_restart.sh` S5와 README

**Files:**
- Modify: `tools/net/test_central_restart.sh:199-226`(S5), 머리 주석
- Modify: `pc/service_bridge/README.md`(:25 실행 표, :199 "작업 모드" 절, :208 "마감 손 시험" 사례 1 앞)

**Interfaces:**
- Produces: S5가 브리지를 띄우기 전에 `spawn s5.estop "$DOM" "$LIST" ros2 topic pub -r 1 --qos-reliability reliable --qos-durability transient_local /safety/estop fleet_interfaces/msg/EStop "{active: false, source: ADMIN}"`(estop 노드 패키지에 기대지 않는 대역, 계획 판단). 브리지를 띄운 뒤 `wait_estop_off 15`(새 작은 함수: 1초마다 `curl -s http://localhost:$WEB_PORT/api/snapshot?view=admin`의 `work_state.estop.active`가 `false`인지 `python3 -c`로 봄, 횟수 한도) — 실패면 `fail S5 "브리지가 비상정지 해제 값을 받지 못함"`. 나머지 단계는 그대로. S6은 PAUSE만 보내므로 그대로.

- [ ] **Step 1:** S5에 위 두 줄(대역 띄우기, 브리지 수신 대기)과 `wait_estop_off`. 머리 주석에 "브리지는 정지 값을 모르면 [작업 시작]을 409 `ESTOP`으로 거절하므로(설계 4-2 · 한계 5) S5는 `active=false` 대역을 함께 띄우고 브리지가 받은 것을 스냅샷으로 확인함. 단독 실행 `SCENARIOS=s5 tools/net/test_central_restart.sh`".
- [ ] **Step 2:** `bash -n tools/net/test_central_restart.sh`(문법만). 스크립트 실행은 도메인 · DB를 쓰므로 Task 13에서 사용자에게 묻고 돈다.
- [ ] **Step 3:** README:
  - 실행 표 브리지 줄: `python -m service_bridge.main --ros-args -p mode:=NORMAL -p estop_url:=http://<estop PC>:8100/estop`(비면 [비상정지]가 "주소가 설정되지 않았습니다", 사용자 결정 4).
  - 새 절 "비상정지 (7회차 ES-04 · ES-05)": 브리지는 `/safety/estop`을 듣고 값을 모르면 [작업 시작] · 해제를 거절함(한계 5). estop 노드가 없는 개발 · 시험 실행은 대역을 **하나만** 띄움: `feat/e-stop-node` 병합 뒤에는 그 PR의 `estop_stub`(또는 그 PR이 실행 파일에 둔 대역 선택 인자), 그 전에는 `ros2 topic pub -r 1 --qos-reliability reliable --qos-durability transient_local /safety/estop fleet_interfaces/msg/EStop "{active: false, source: ADMIN}"`. 실제 estop 노드와 같은 실행에 대역을 띄우지 않음(진짜 정지를 덮음, 사용자 결정 1). 실제 장치로 바꾸기 전에 띄운 대역을 모두 끔. 해제는 화면 [비상정지 해제]만(브리지가 `payload.stamp`를 고정). 띄운 뒤 `curl -s localhost:<웹 포트>/api/snapshot?view=admin`의 `work_state.estop.active`가 `false`인지 봄.
  - "마감 손 시험" 사례 1 앞에 한 줄: 대역을 먼저 띄우고 브리지가 받았는지 위처럼 확인.
- [ ] **Step 4: 커밋** `git add tools/net/test_central_restart.sh pc/service_bridge/README.md` → `docs(bridge): 비상정지 실행 안내 · 대역, central 재시작 S5에 정지 해제 값과 수신 확인 (ES-04)`

### Task 12 (컨트롤러): 설계 문서 고침 — 마감 설계 되살림, 비상정지 설계 v0.2 정정

**Files:**
- Modify: `docs/superpowers/specs/2026-12-15-sprint7-closing-design.md` 3장 "비상정지와 마감 종료 (보류)"(:54), 6장 사례 7(:112), 7장 한계 4 · 5(:124-125), 부록 A(:140-), 판 기록
- Modify: `docs/superpowers/specs/2026-12-15-sprint7-estop-design.md` 2장 정지 1번(:40), 4-1 G-1(:96), 4-3 해제 트랜잭션 줄(:114), 10장 v0.2 시험 표의 `test_abort_trip_on_estop_hold_is_explained` 줄, 판 기록

- [ ] 마감 설계 6장 사례 7을 "마감 도중 비상정지 후 확정 · 취소 → PAUSE 유지"로 되살리고 자동 시험 이름(Task 6의 `test_close_finish_pause_by_value` · `test_close_finish_by_rows` · `test_finish_and_estop_record_race`)을 적는다.
- [ ] 마감 설계 7장 한계 4를 v0.4 뜻대로 되살린다: "estop 노드나 대역이 없어 정지 값을 모르는 실행에서는 마감을 확정 · 취소해도 PAUSE가 남음(비상정지 설계 4-1 · 8-1, 한계 5와 같음) → [작업 시작]도 막히므로 대역을 띄움". 종료 직후의 짧은 RUN은 비상정지 설계 한계 9를 가리키기만 한다. 한계 5는 D-02 결과로 고친다: "비상정지 PAUSE에 줄 없음" → "비상정지 PAUSE는 계정 없는 `SERVICE_PAUSE`(`via=estop`) 줄과 `ESTOP` 줄을 남김(es04)".
- [ ] 마감 설계 3장 :54의 "(보류)" 글과 부록 A를 v0.2 종료 판정에 맞춘다: 3장은 "종료 판정은 비상정지 설계 8-1(`feat/e-stop-bridge-web`)", 부록 A 머리에 "되살림(12-16), 구현은 `feat/e-stop-bridge-web`", 부록 A 2번의 "(값을 모를 때는 거절하지 않음, 7장 한계 4)"를 "값을 모를 때도 거절(비상정지 설계 4-2)"로, 1번의 "기록 줄 없음"을 D-02(계정 없는 줄)로.
- [ ] 비상정지 설계 2장 정지 1번의 "브리지 실행 인자 `--estop-url`"을 "브리지 ROS 매개변수 `estop_url`(예 `-p estop_url:=http://<PC>:8100/estop`, 사용자 결정 4 12-17)"로.
- [ ] 비상정지 설계 4-1 G-1의 순서를 코드대로: "전환 ④는 도착 DB `_pause_and_bump`(`mode_switch.py:417-432`)에서 PAUSE를 커밋한 **뒤** 묶음을 바꾼다(`:394`). 바꾸기 전에 옛 묶음을 잡은 틱은 바꾼 뒤에도 옛 DB에 쓰고(줄은 DB마다 stamp당 하나), 출발 DB에서 정지 기록이 먼저 PAUSE를 쓰면 전환 ①(`_begin_tx` `:241-262`)의 `via=mode_switch` 줄이 생략된다. 정지 기록은 새 연결의 자기 트랜잭션으로 커밋해 마감 ACK(`stock_close`)와 잇지 않는다". 시험 이름 `test_estop_during_switch_no_dup_rows`는 그대로.
- [ ] 비상정지 설계 4-3 해제 트랜잭션 줄을: "`run_state FOR UPDATE` → 같은 키 → 거절 검사 → 그 정지의 PAUSE · `ESTOP` 줄을 (아직 없으면) 씀(4-1과 같은 길, 첫 틱이 늦어도 기록이 빠지지 않게) → `ESTOP_RELEASE` 줄 → 커밋".
- [ ] 비상정지 설계 5-2 표의 담은 수 0 줄에서 `ESTOP` 보류의 [강제 출고 처리]를 뺀다(Q6 결정 12-17: fleet은 확정 `placed`만 세어 `ORDER_STATE`로 거절하므로 화면에서 숨김. `ROBOT_FAULT`는 그대로).
- [ ] 비상정지 설계 10장 v0.2 표의 `test_abort_trip_on_estop_hold_is_explained` 층 · PR을 "화면 · `feat/e-stop-bridge-web`"로(시험 모드 PR에 없었음). 5-2 끝 문장의 "시험 모드 PR 몫"도 같이.
- [ ] 두 설계의 판 기록에 한 줄씩(비상정지 설계는 v0.3 "구현 계획 반영: `estop_url` 매개변수, G-1 순서, 해제 트랜잭션, 시험 소속"). 마감 보완 PR 1(그 계획 Task 7)이 마감 설계 7장을 먼저 고쳤으면 그 뒤에 이어 씀.
- [ ] 훅 절차로 커밋 `docs(설계): 마감 사례 7 · 한계 4 · 5 되살림, 비상정지 설계 estop_url · G-1 · 해제 트랜잭션 정정 (D-01, 결정 4)`.

### Task 13: 전체 시험 · CI와 같은 실행 · 빌드 · 손 확인

- [ ] 주문 DB 시험 전체, 브리지 전체(약 6.5분, 한 번), `run_headless.sh`, `python tools/ci/check_contract.py`(심각 0), 바뀐 py 파일 ruff.
- [ ] ROS 없는 CI와 같은 실행(Global Constraints의 `env -i ... IFP_PG_DSN=... PYTHONPATH=pc/fleet_core python -m pytest pc/service_bridge/test -q -rs`) 실패 0. 새 파일 `test_estop.py` · 새 시험이 든 `test_admin_commands.py` · `test_close.py` · `test_mode_switch.py`가 실제로 돌고(skip 아님), rclpy 파일만 skip인지 `-rs` 줄로 본다.
- [ ] `cd ~/iponic_ws && colcon build --packages-select service_bridge`(symlink 없이).
- [ ] 마이그레이션: 사용자에게 물은 뒤 시험 DB 둘(`_test` 포함)에 `psql ... -f design/db/migrate/2026-12-16-es04-estop.sql`. 운영 DB 적용은 사용자가 정함(배포 순서 DB → 브리지 → fleet). 서비스 계정 권한은 C-14가 없으면 "미검증(C-14 없음), TT-77에 넘김"으로 적음(사용자 결정 6).
- [ ] 브리지 다시 켜기 · 손 확인은 사용자에게 묻고 한다(다른 세션이 DB와 ROS 도메인을 씀). 도메인 77, 디스커버리 서버 해제, `IPONIC_DB_DSN`은 시험 DB. 발행기(대역 또는 estop 노드)는 언제나 하나만, 띄운 PID를 적어 두고 그 PID로만 끈다.
  1. **값 모름(한계 5):** 시험 DB는 seed가 RUN이라 먼저 `psql ... -c "update run_state set run_mode='PAUSE'"`(또는 [서비스 정지])로 PAUSE에서 시작. 브리지만 켬 → 화면 판 "비상정지 상태를 확인하는 중입니다", [작업 시작] 꺼짐 + 안내 글, `curl -X POST .../api/admin/run_mode`(RUN) 409 `ESTOP` `UNKNOWN`. `select count(*) from admin_action where action='ESTOP'` = 0.
  2. **대역(`active=false`):** `feat/e-stop-node`가 들어왔으면 `ros2 run estop estop_stub`, 아니면 Task 11의 `ros2 topic pub` 줄 → 스냅샷 `work_state.estop.active == false`를 확인한 뒤 판 닫힘, [작업 시작] 켜짐 → 누름 → RUN.
  3. **정지:** 대역을 그 PID로 끄고 `ros2 topic pub -r 1 --qos-reliability reliable --qos-durability transient_local /safety/estop fleet_interfaces/msg/EStop "{active: true, source: TABLET, stamp: {sec: 1765950000, nanosec: 0}}"` → 1초 안에 `run_state` PAUSE, `ESTOP` 1줄 · `SERVICE_PAUSE(via=estop)` 1줄, 10초 뒤에도 그대로 1줄. 판 머리 "누른 곳: 태블릿", 배지 "서비스 정지 · 비상정지".
  4. **[비상정지] 버튼:** `estop_url`을 비운 브리지에서 누름 → "주소가 설정되지 않았습니다". `-p estop_url:=http://localhost:8100/estop`이고 estop 노드가 없으면 → 빨간 긴 줄. estop 노드로 바꿀 때는 **3번의 시험 발행기를 먼저 모두 끄고**(`ros2 topic info /safety/estop`의 발행자 0 확인) `ros2 run estop estop_node`를 띄움 → 200 → 판이 열림.
  5. **해제(estop 노드가 있을 때만):** [비상정지 해제] → 확인 창 글 → 202 → `ESTOP_RELEASE` 줄 `final_result=ACCEPTED`, 판 닫힘, 위쪽 해제 알림, 서비스 정지 그대로. 대역뿐이면 "미검증(estop 노드 없음)"으로 적음. 가짜 출고 팔이 해제 뒤 `ERROR`로 남고 락으로 복귀하는 절차는 "미검증"(사용자 결정 5, 다른 PR: `feat/e-stop-core-fleet` 뒤 가짜 팔 PR).
  6. **마감:** RUN에서 마감 시작 → 3번처럼 정지 → (estop 노드가 있으면 해제) → 실사 저장 → 확정 → 작업 모드 PAUSE 그대로.
  7. **S5:** 사용자 확인 뒤 `SCENARIOS=s5 bash tools/net/test_central_restart.sh` 통과(스크립트가 대역을 띄우고 브리지 수신을 확인함).
  8. **지도 자리(TT-123 예약):** 현황 본문에서 로봇 카드 아래 · 주문 진행 칸 위에 "네비게이션 화면 준비 중" 한 줄이 보이고, 비상조치 판 · 마감 판이 열려도 그 순서가 그대로임
- [ ] Playwright MCP를 썼으면 `.playwright-mcp`를 지움. 띄운 대역 · 브리지 · estop 노드 프로세스를 끈다(띄운 PID로만).
- [ ] 결과를 PR 본문 초안에 적음: 자동 확인 · 손 확인 · 미검증(이유 한 줄: 서비스 계정 권한, estop 노드 해제, 가짜 출고 팔 락 복귀). PR 만들기 · push는 사용자 확인 뒤.

## 설계 절 → Task 대응

| 설계 | 내용 | Task |
|---|---|---|
| 4-1 정지 기록 | 구독 · 메모리 먼저 · 1초 틱(새 연결, ACK와 다른 트랜잭션) · `ESTOP` 줄 하나 · 모름은 안 씀 | 2 · 4 |
| 4-1 G-1 | 정지 중 전환, 지금 DB에만 · 겹침 없음 · 교착 없음, 설계 순서 정정 | 4 · 12 |
| 4-1 D-02 | 계정 없는 줄 | 1 · 2 |
| 4-2 | [작업 시작] 409 `ESTOP` | 3 · 7 · 9 |
| 4-3 해제 | `CommandSpec` 두 칸, 같은 잠금 아래 정지 기록 보장, `payload.stamp` 고정, 답 = 최종, 409 `ESTOP` · `NOT_ESTOP`, 본문 `account_id`만 | 5 · 7 · 12 |
| 4-3 락 명령 · `LOCK_RELEASED` · estop 노드 기록 | 결정 1 묶음 | 끝 메모 |
| 4-3 estop 노드 답 규칙 · CORS | | 다른 PR: `feat/e-stop-node` |
| 4-4 잠금 순서 | 정지 기록 · 작업 모드 · 해제는 `run_state` 하나, 마감은 그대로 | 2 · 3 · 5 · 6 (순서를 바꾸지 않음, Task 6 경합 시험) |
| 4-5 마이그레이션 · 새 DB · `TRIP_REASONS` · 권한 | 권한은 있는 역할에만(사용자 결정 6) | 1 |
| 4-5 C-14 허용 시험 | | 1 Step 3a(C-14가 있을 때) · 없으면 미검증 |
| 5-1 `HELD(ESTOP)` 만들기 | | 다른 PR: `feat/e-stop-core-fleet` |
| 5-2 정리 기준 · 사례 파일 · 확인 창 줄 · 정리 보고 반영 | | 1 · 9 |
| 5-2 `recovery.py:169` 확정 `placed`만 | 주문 코어 | 다른 PR: `feat/e-stop-core-fleet`. 브리지 `HoldView.placed`는 이미 `qty_placed`(확정)만 셈 |
| 5-2 [중단] 거절 설명 | `test_abort_trip_on_estop_hold_is_explained` | 9 · 12(시험 소속 정정) |
| 5-3 막는 것 표 | [작업 시작] 꺼짐 · 409(9 · 3), 정리 버튼 켜짐(9), [장애 처리 완료] 끔(9, 브리지 정지 값으로), [복구]는 화면에 없음, [락 *] 없음(결정 1), [다시 투입] 서버 거절은 다른 PR: `feat/e-stop-core-fleet`, 마감 · 반출 · 전환 막지 않음 | 3 · 9 |
| 6장 [비상정지] · 판 · 해제 · 글 · 해제 뒤 알림 · 출고 팔 `ERROR` 줄 · `robots.lock` · `estop_url` | | 4 · 7 · 9 · 10 |
| 6장 위쪽 배지 | ③ 자리 "비상정지" 조각(계획 판단) | 9 |
| 6장 미룸: 팔 [복구] 버튼, 판 다듬기, 스토리보드 9번 탭, 화면 고정 · 체크리스트 | | 넣지 않음 |
| 8-1 `_finish` 판정 · 자동 시험 · 마감 설계 되살림 | | 6 · 12 |
| 8-2 복제 정리 한 줄 | | 8 |
| 8-2 `GATE_ESTOP` 완료 판정 제외 | | 다른 PR: `feat/e-stop-core-fleet` |
| 8-2 전환 순간 답 기록(㉯) | 시험 모드 5초 대기 고침(병합됨) | Task 4 시험이 옛 DB 답 기록을 함께 봄 |
| 9장 차례 5 "깨지는 시험" | `test_run_mode.py` 등 정지 없음 묶음, S5 | 3 · 6 · 11 |
| 명세 3.1 | | 0 |
| 10장 DB 줄 | | 1 |
| 10장 브리지 core 줄(정지 기록 · `set_run_mode` · 해제 · 사례 파일 · `ReportTrip` · D-01) | | 2 · 3 · 5 · 9 · 1 · 6 |
| 10장 화면 줄 둘 | | 9 · 10 |
| 10장 v0.2: `test_release_resend_uses_stored_stamp` · `test_estop_audit_row_per_transition` · `test_close_finish_by_rows`(옛 `..._keeps_pause_after_release`) · `test_clone_closes_pending_safety_commands` · `test_estop_during_switch_no_dup_rows` · `test_abort_trip_on_estop_hold_is_explained` | | 5 · 2 · 6 · 8 · 4 · 9 |
| 10장 v0.2 나머지(`test_release_bound_to_stamp` 등 estop 노드 · fleet · 주문 코어) | | 다른 PR |
| 7장 로봇 규칙 · ES-10 · 가짜 팔 · 대역 선택 인자 · `estop_required` 전달 | | 다른 PR: `feat/e-stop-node`(결정 1) · `feat/e-stop-core-fleet` |

## 계획 판단과 열린 질문

**계획 판단**

| 판단 | 까닭 |
|---|---|
| 정지 값은 `EStopState` 하나를 `main.build`가 만들어 노드와 웹에 같이 넘김(웹의 `LatestBox`를 쓰지 않음) | `LatestBox`는 값이 이벤트 루프에서 늦게 바뀐다. [작업 시작] 거절 · 해제 접수 · 마감 종료는 "메모리 값 먼저"(부록 A 1번)를 읽어야 하므로 노드가 넣는 순간의 값을 바로 읽는 쪽을 골랐다. ticker는 `version`만 본다 |
| `stamp`는 `{sec, nanosec}` JSON으로 DB · 화면에 둠, 화면 비교는 값으로(`sameStamp`) | contract `Time`과 같은 모양이고 JS 수로 잃는 값이 없다. `ESTOP` 줄 겹침 판정은 `payload->'stamp'` 같음 |
| core 함수의 정지 값 인자 기본값 = 모름 | 깜빡 넘기지 않은 호출이 RUN을 쓰지 않게(안전한 쪽). 기존 시험은 파일 머리 `partial(..., estop=lambda: False)`로 "정지 없음"을 밝히고, 새 시험은 원래 함수를 부른다 |
| 해제 접수가 같은 `run_state` 잠금 아래 그 정지의 기록을 먼저 보장(`record_estop_locked`), 설계 4-3의 `write_run_mode(..., "estop_release")`는 이것이 대신함 | 토픽 콜백은 최신 값 하나만 두고 틱은 `True`일 때만 쓰므로, 첫 틱이 실패한 채 해제가 먼저 들어오면 `ESTOP` 줄이 영영 빠진다(codex Critical). PAUSE를 쓰는 길을 4-1 하나로 두는 설계 원칙과도 맞다. 그래서 PAUSE 줄은 계정 없는 `via=estop`이고 해제 계정은 `ESTOP_RELEASE` 줄에 남는다. Task 12에서 설계를 고침 |
| 틱의 정지 기록은 새 연결 · 자기 트랜잭션, 마감 ACK와 분리 | 같은 트랜잭션으로 이어지면 `run_state → stock_close`가 되어 마감의 `stock_close → run_state`와 역순(codex Important 1) |
| `estop_url`은 ROS 매개변수 `-p estop_url:=`, 값은 `/estop`까지 담은 주소 | 사용자 결정 4(12-17). 브리지 실행이 `--ros-args -p mode:=`를 쓰고 있어 같은 길로 받는다. estop 노드 기본 포트 8100 |
| `record_reply` 서명은 그대로, 명령 표의 `final_on_reply`로 가름 | 부르는 곳(`CommandSender._record_resp`)을 고치지 않으려고. `ROBOT_TIMEOUT` → `UNCONFIRMED`는 락 명령(결정 1) 몫이라 넣지 않음 |
| 해제 본문은 "명시적으로 보낸 칸"으로 검사(`model_fields_set`) | 값 검사만으로는 `trip_id: null` · 기본값 칸(`via` · `confirm`)이 지나간다(codex Important 8) |
| 해제 거절의 그 밖 경우는 "확인하지 못했습니다 … 다시 누르세요"로, 결과 글은 판 밖 자리 | 설계가 세 경우만 글을 정했다. 판은 `active=false`에 닫히므로 "이미 해제" 글을 판 안에 두면 읽을 수 없다(codex Important 4) |
| [비상정지] 200에 "요청을 보냈습니다 · 멈췄는지 확인" 한 줄 | WS가 끊겨 판이 열리지 않을 때도 누른 결과를 알 수 있게. 설계 2장 "누름의 성공은 요청을 받음일 뿐"과 같은 뜻 |
| 판은 스냅샷 전에는 그리지 않고, 모름이면 "확인하는 중"으로 엶 | 처음 열 때 잠깐 깜빡이지 않게. 모름은 설계 6장대로 엶 |
| 해제 알림은 화면이 정지 → 해제를 본 때만, [작업 시작] · 새 정지로 지움 | 새로 연 화면은 앞 일을 모른다. PAUSE 중 새 정지에 지난 안내가 남지 않게 |
| `BOOT` 머리는 "비상정지 중 · 정지 상태로 시작함 · 시각" | "누른 곳: 정지 상태로 시작함"은 말이 어색함 |
| 위쪽 배지 ③ "비상정지" 조각, tone `bad`, 기대값은 조합 전체 | 시험 화면을 보는 동안 현황의 판이 안 보인다(설계 6장이 이 PR에 맡김). 마감 보완 PR 1 병합본의 `parts` 배열에 붙임 |
| 판의 로봇 줄은 로봇이 보고한 `fsm_state === "ESTOP"`만 "비상정지", `COMM_LOST`는 "연결 끊김", 나머지는 "보고 없음", 아래에 "마지막으로 보낸 값" 안내 한 줄 | 정지 신호와 로봇 보고는 다른 길이라 카드의 `robotWord`(fault 먼저)로는 정지 확인이 가려진다. 브리지는 로봇 목록에 받은 시각이 없고 관제가 멈춰도 마지막 목록을 보관하므로(한계 4) 새 장치 대신 안내 한 줄로 둠(codex Important 5) |
| [장애 처리 완료]는 브리지 정지 값이 `True`일 때만 끔(모름에는 켬) | 팔이 마지막으로 `ERROR`를 보고한 뒤 정지 신호가 먼저 오면 보일 수 있다(codex Important 5). 모름은 estop 노드 없는 개발 실행의 평소 상태라 막으면 평소 장애 처리가 막힘. 로봇도 `ESTOP`으로 거절(규칙 3) |
| 거절 사유 `ESTOP` 글은 코드 괄호 · 관제 원문 없이 | 화면 글 규칙(내부 이름 없음). 다른 사유는 지금 그대로 |
| 작업 모드 안내는 `runModeNote` 순수 함수로, 409 `ESTOP`에는 "다시 누르세요."를 붙이지 않음 | 지금 app.js가 모든 오류 뒤에 붙여 설계 문구와 달라진다. 최종 글을 시험하려고 함수로 뗌 |
| `test_abort_trip_on_estop_hold_is_explained`를 이 PR에 넣음, 실제 `command_result`로 시험 | 설계는 시험 모드 PR 몫으로 적었지만 그 PR에 없다(Task 12에서 설계 정정). `abortResultText`가 거절 사유를 `FORCE_NOT_HELD`로 찾는데 실제 코드는 `ORDER_STATE`(`fleet_core/common/commands.py:14`)라 지금은 화면 글이 나오지 않는다. 실제 코드도 표에 더함 |
| 출고 팔 고장 조건 = 카드가 "오류"로 보이는 조건(`fsm_state` `ERROR` 또는 `fault`) | 설계 "고장(`ERROR`)이면 이유와 상관없이"를 카드 글과 같게 |
| 판의 운반 건은 주문 진행 칸 카드를 그대로(`tripCardEl`) | 설계 "같은 카드 · 버튼". 두 곳에 보여도 명령 칸 키가 같아 상태가 하나 |
| 설계 4-1 G-1 순서 | `98aba33`에서 전환은 도착 DB `_pause_and_bump`(`FOR UPDATE` `mode_switch.py:421`)를 **먼저** 커밋하고 `swap`(:394)을 나중에 한다(설계 글은 반대). 결론(교착 없음, 줄 겹침 없음)은 같고, `via=mode_switch` 줄이 빠지는 곳은 출발 DB의 ① 정지(`_begin_tx` :241-262)다. Task 4 시험이 이 순서로 기대를 적고 Task 12가 설계를 고침 |
| 설계 줄 번호 고침(나머지) | `run_mode_sender.py:62-76` → `:67-82`, `run_mode.py:42-61` → `:43-66`, `_set :83-113` → `:102-134`, `app.py:570-599` → `:709-738`, `admin_commands.py:40-51` → `:45-58`, `:59` → `:140`, `command_sender.py:188-193` → `:197-217`, `close.py:159-186` → `:161-188`(행 잠금 `:171`), `index.html:23` → `:29`, `state.js:194 · 195 · 200` → `:232 · 233 · 238`, `state.js:160` → `:198`, `state.js:147-148` → `:173`, `transitions.py:13-17` → `:11-17` |
| es04의 권한은 있는 역할에만 주는 `DO` 블록 | 사용자 결정 6: C-14 없이도 필요한 권한을 es04에 두되, 역할이 없는 지금 · CI에서도 돌아야 함. 확인은 미검증으로 넘김 |
| `test_central_restart.sh` S5 대역은 `ros2 topic pub`, 수신은 스냅샷으로 확인 | estop 노드 패키지 병합 순서와 상관없이 돌게. `sleep`은 브리지 수신을 보장하지 않음(codex Important 10) |
| 해제 결과 도착 순서를 데모 장면 둘로 화면에서 확인 | 순수 함수 시험만으로는 판 밖 자리에 실제로 남는지 모름(codex Important 4). 데모 출처는 이미 장면 틀이 있음 |
| tmuxp 실행 파일은 고치지 않음 | README에 대역 줄만. 대역 선택 인자는 다른 PR: `feat/e-stop-node`(결정 1) |
| Task 1 · 12 커밋은 컨트롤러 | `design/db/*.dbml` · `docs/superpowers/*`가 훅의 규격 검토 대상 |

**열린 질문 (사용자 · 담당자)**

| 상황 | 제안 |
|---|---|
| 1. C-14(DB 계정 · GRANT)가 `98aba33` · `origin/dev`에 없다. 설계 4-5는 "C-14 허용 시험"을 이 PR에 둔다 | **결정(12-17, 사용자 결정 6)**: 필요한 권한은 es04에(있는 역할에만), 서비스 계정 확인은 "미검증"으로 남기고 C-14 담당(TT-77)에게 넘김. C-14가 먼저 들어오면 Task 1 Step 3a |
| 2. `estop_url` 이름 · 모양이 설계(`--estop-url`)와 다름 | **결정(12-17, 사용자 결정 4)**: ROS 매개변수 `estop_url`, 값은 `http://<estop PC>:8100/estop`. 설계 표기는 Task 12에서 고침 |
| 3. 이 PR이 estop 노드 · 대역보다 먼저 예행 · 시험 실행에 들어가면 [작업 시작]을 못 누름(한계 5) | **결정(12-17, 사용자 결정 1)**: 대역 선택 인자와 `estop_required` 전달은 `feat/e-stop-node`, 실제 실행은 발행기 하나. 이 PR은 README · S5 · Task 13에 대역 한 줄과 수신 확인을 둠 |

## 결정 1 묶음을 넣기로 하면 더할 곳 (본문 Task 아님)

- `core/admin_commands.py` `COMMANDS`: `estop_lock_release` · `estop_lock_engage` = `CommandSpec("SetLock", "robot_id", ("LOCK_RELEASE",) | ("LOCK_ENGAGE",), targets=PODES, final_on_reply=True)`(contract 키 `estop_set_lock` 하나를 둘이 씀 → `CommandSender.start`의 `contract.name(name)`을 명령 표의 contract 키 칸으로 바꿔야 함). `_place`에 409 `NOT_ESTOP`(정지 값 `False`), `confirm` → `confirm_drop`.
- `record_reply`: `final_on_reply`이고 거절 사유가 `ROBOT_TIMEOUT`이면 `final_result=UNCONFIRMED`.
- `_place_release`: 409 `LOCK_RELEASED`(이번 정지 중 `LOCK_RELEASE` 줄 뒤 `ACCEPTED`된 `LOCK_ENGAGE`가 없는 Pode, 또는 마지막 `/fleet/robots`의 Pode `lock=false`). 판정용으로 노드의 마지막 로봇 목록을 웹이 읽음(`app.state.robots`).
- 화면: 판 Pode 줄에 [락 해제] · [락 잠금](확인 창 "출고 팔이 Pode 위에 있으면 Pode를 움직이지 마세요."), 락 풀린 Pode가 있으면 [비상정지 해제] 끔 + "락을 푼 Pode가 있습니다. 먼저 [락 잠금]을 누르세요.", 손으로 옮긴 Pode 안내 줄. 시험 `test_release_blocked_when_lock_unobservable`.
- F-36 ①은 `feat/e-stop-core-fleet`.

## 계획 판 기록

| 판 | 날짜 | 내용 |
|---|---|---|
| v0.1 | 2026-12-17 | 처음 씀 |
| v0.2 | 2026-12-17 | codex 계획 검토 반영(Critical 1 · Important 10 · Minor 4 모두), 사용자 결정 1 ~ 6. 기준을 worktree `roscamp-work` `dev` `98aba33`로, 브랜치는 `git switch -c … origin/dev`. **머리 · 제약:** `estop_url` 매개변수(결정 4), C-14 없으면 es04 권한 + 미검증(결정 6), 발행기 하나(결정 1), fixture 이름, ROS 메시지는 `importorskip` 뒤, ROS 없는 CI와 같은 실행에 `IFP_PG_DSN`. **다른 PR 표:** 마감 보완 PR 1 작업 트리 모양(`parts` 배열 · `words.js` central/DB 뺌 · `counted_qty` · `confirmFlow` · `outboundAllowed` 예정)으로 고치고 병합 뒤 다시 확인, `feat/e-stop-core-fleet` 차례 · 실제 사용(결정 1 · 3). **Task 0:** worktree · `origin/dev` 확인, 병합 뒤 다시 볼 목록, C-14는 역할 정의로 확인, 설계는 이미 `dev`(`f155496`)라 계획만 커밋, 명세 3.1에 마감 종료 `run_mode` · 해제 본문 · GET · `command_result`. **Task 1:** 허용 · 거절 사례를 마이그레이션 시험이 함께 씀 · 이력 `ESTOP` 실제 쓰기, 조건부 권한, 정리 보고(`RECEIVED` · 출고 차감 한 번) · 늦은 보고 보류 유지 시험. **Task 2:** `record_estop_locked` 분리, 열린 트랜잭션 없는 연결 조건과 시험. **Task 3:** 새 시험은 원래 함수 · `_start_close`. **Task 4:** 틱의 정지 기록을 새 연결로 ACK와 분리(시험 더함), 전환 시험을 `Rig.on` 이벤트로 바꾸기 직전 틱 · 옛 DB 해제 답과 실제로 겹침. **Task 5:** 해제 접수가 같은 잠금 아래 정지 기록 보장(Critical), RUN에서 동시 커밋 · 되돌림 · 첫 틱 실패 시험, 다섯 번 시험을 받고 늦게 답하는 대역으로(같은 키 · stamp, 여섯 번째 없음). **Task 6:** `_save_all`로 확정까지, 시작 전 · `ESTOP`만 · `ESTOP_RELEASE`만 분리, 응답 · payload · `release_acked_at`, 잠금 뒤 읽기와 종료 · 정지 기록 경합을 두 연결로, 행 잠금 `:171`. **Task 7:** 해제 본문은 보낸 칸으로 검사, GET 답, 값 모름 409, `counted_qty` 기대값 지킴. **Task 9:** 해제 결과 판 밖 · 도착 순서 · `sameStamp`, 새 정지에 해제 안내 지움, 판 로봇 줄(보고한 정지 · 끊김 · 보고 없음 + 안내), [장애 처리 완료] 끔, `ESTOP` 거절 글, `runModeNote`, 배지 조합 전체 · 반출 제한, `[중단]` 실제 `command_result`, 답 대기 보류 유지. **Task 10:** 판 밖 결과 자리, `runModeNote` 사용, 데모 장면 둘과 브라우저 확인. **Task 11:** S5 수신 확인 · 단독 실행, README 발행기 하나 · 결정 1 · 4. **Task 12:** 마감 한계 4를 값 모름 PAUSE로 바로잡음 · 3장 · 부록 A, 비상정지 설계 `estop_url` · G-1 · 4-3 · 시험 소속 정정. **Task 13:** CI와 같은 실행, 모름 시험은 PAUSE에서, 실제 장치 전 발행기 끔, S5 명령, 미검증 셋. 열린 질문 셋을 결정(12-17)으로 |
| v0.2 (12-17 보탬) | 2026-12-17 | Q6 결정(사용자 "제안대로", `feat/e-stop-core-fleet` 계획 열린 질문): Task 9 사례 파일의 `ESTOP` · `FILLING` · 담은 수 0 줄을 [접수됨으로 되돌림]만으로, Task 12에 설계 5-2 표 고침 한 줄. 판 그대로 |
| v0.2 (12-17 보탬 2) | 2026-12-17 | TT-123 지도 자리 예약(사용자 결정 12-17): Task 10에 현황 본문 로봇 카드 아래 `#map-box`(안내 "네비게이션 화면 준비 중")와 `.map-box` 규칙, 손 확인 1줄. `yaw`는 넣지 않음 |
