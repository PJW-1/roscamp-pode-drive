# 7회차 시험 모드 마무리(C-15 나머지: TM-01 ~ TM-07, TM-13) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** DEV가 웹에서 [시험 모드로] · [정상 운영으로]를 누르면 브리지를 다시 켜지 않고 DB 묶음과 `/system/mode`가 바뀌고, central · fleet이 따라온 것을 확인한 뒤 두 DB 모두 정지(PAUSE)로 끝나게 한다. 시험 DB는 운영 DB 복제로 준비하고, 시험 화면에서 강제 입력을 넣는다.

**Architecture:** 브리지 안 쥐개 `DbHolder`가 `(세대, 모드, 묶음)` 한 값을 내주고, 요청 하나 · 보내기 하나는 처음 읽은 값을 끝까지 쓴다(P7). ROS 없는 `core/mode_switch.py`의 `ModeSwitcher`가 전환 상태(메모리)를 쥐고 ①은 웹 요청 스레드에서, ② · ④ · ⑥은 BridgeNode 1초 타이머에서 진행한다. 리스너 · 화면 끊기 · `/system/mode` 발행 · central 판정은 `SwitchPorts`(함수 묶음)로 넘겨 core 시험에서 가짜로 바꾼다. central은 모드가 바뀌면 SYNCING으로 다시 들어가고 목록 부르기를 1.5초 미룬다. contract는 바뀌지 않는다.

**Tech Stack:** Python 3 · psycopg 3 · psycopg_pool · FastAPI, rclpy(브리지 · central), 바닐라 JS(관리자 화면) · headless chromium 시험, PostgreSQL 16(컨테이너 `db-pg-1`).

**Spec:** [7회차 시험 모드 마무리 설계 v0.4](../specs/2026-12-16-sprint7-test-mode-design.md). 8장(결정 기록)은 바꾸지 않는다. 계획이 설계와 다른 코드 사실을 따른 곳은 끝의 "설계안과 다른 사실", 사용자가 12-16에 정한 것은 끝의 "결정 기록"에 있다.

**기준 판:** `feat/sprint7-close` `a7a79b0`에서 딴 `feat/sprint7-test-mode`, 작업 트리 `/home/ane/dev_ws/roscamp-test-mode`. contract 1.9.

**범위 밖:** ES-09 `GATE_ESTOP` 한 줄(ES-09 PR), contract 파일(`interfaces/fleet_interfaces/*`)과 `SystemMode.msg` 주석(다음 contract 판), fleet 쪽 파일(`pc/fleet_manager/*`, `pc/fleet_core/*`), C-13b(진입 · 해제 마감, 판단 C), 모의 주문(OMS-21), 팀원 일감 TM-08 · TM-11 · TM-18. 설계 7장 가운데 로드맵 · 남은 항목 문서 · 담당자 요청 문서 3판 · 스토리보드 · 기능 목록 시트는 사용자 · 담당자 몫이라 이 계획에 넣지 않는다(Task 14 끝에 목록만 남김).

## Global Constraints

- **시험 명령 (12-16 이 작업 트리에서 돌려 봄).** 터미널마다 먼저 `source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash && source ~/venv/iponic/bin/activate`, 저장소 뿌리에서:
  - `$CENTRAL_TEST` = `PYTHONPATH=pc/central:pc/fleet_core:$PYTHONPATH timeout 300 python -m pytest pc/central/test -q -p no:cacheprovider`
  - `$BRIDGE_TEST` = `PYTHONPATH=pc/fleet_core:pc/service_bridge:$PYTHONPATH IFP_PG_DSN=service=ifp_test_admin timeout 900 python -m pytest pc/service_bridge/test -q -p no:cacheprovider` (파일 · `-k`를 뒤에 붙여 좁힘)
  - `$JS_TEST` = `timeout 150 bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` → 통과 줄은 `결과: 통과 N · 실패 0`
  - contract: `python tools/ci/check_contract.py --base origin/dev` → `심각 0`
- **시험 DB.** 브리지 시험 틀은 `IFP_PG_DSN`(관리 계정, DB `postgres`)으로 `sb_tmpl`을 지우고 만든 뒤 시험마다 `t_<8자>` DB를 복사한다. 운영 DB `ifp_test`와 시험 모드 DB `ifp_mode_test`는 건드리지 않는다. 새 시험도 이 틀의 DB만 쓴다(복제 도구 시험 포함). `sb_tmpl`을 지우므로 **한 번에 하나만** 돌린다.
- **손 시험 DB.** 판단 A · 손 확인은 운영 DB를 쓰지 않고 `IPONIC_DB_DSN="service=ifp_test dbname=ifp_tma_test"`, `IPONIC_DB_DSN_TEST="service=ifp_test dbname=ifp_tmb_test"`를 `setup_db`로 만든다(문자열의 `dbname`이 서비스보다 이김, `setup_db.py:42`).
- **이 PC에는 `psql` · `pg_dump`가 없다.** SQL은 `python -c` + psycopg로, 덤프는 `docker exec -i db-pg-1 pg_dump …`로 한다(`design/db/README.md:74-83`과 같은 길).
- **빌드.** `~/iponic_ws/src`는 본 checkout(`roscamp-repo-2`)을 가리킨다. 이 작업 트리의 central · 브리지는 설치본이 아니라 위 `PYTHONPATH`로 띄운다(`ros2 run central central`은 옛 central을 띄움). 빌드가 필요하면 `cd ~/iponic_ws && colcon build`(symlink 없이), 저장소 안에서는 빌드하지 않는다. ROS 패키지 시험은 `timeout 3000 bash tools/ci/run_ros_local.sh central service_bridge`(빌드는 `~/.cache/iponic_ci`).
- 대기는 모두 `timeout`을 둔다. `pkill -f` · `pgrep -f` 루프를 쓰지 않는다(PID로 `kill -0`).
- **명세 먼저(IR-91).** API · 오류 코드 · WS 칸 · 키 표는 Task 1에서 명세에 적은 뒤 코드에 쓴다. contract · `SystemMode.msg`는 바꾸지 않는다. DB 스키마도 바뀌지 않는다.
- **모드 원본은 브리지(P1).** 같은 모드로 바꾸기는 아무것도 하지 않음(P3). 브리지가 다시 켜지면 켤 때 모드(ROS 매개변수 `mode`)로 돌아옴(P4). 전환은 출발 · 도착 DB를 모두 정지로 둔다(P2). 끝나도 작업 모드는 정지 그대로.
- **값.** central 목록 미룸 `RESYNC_LIST_DELAY_SEC = 1.5`, 완료 판정 빠진 쪽 표시 `CONFIRM_MISSING_SEC = 60.0`(⑥에 들어간 T부터), 옛 묶음 닫기 대기 `OLD_BUNDLE_DRAIN_SEC = 5.0`, 절차 타이머 `SWITCH_TICK_SEC = 1.0`. ②에는 시간 제한이 없다.
- **DB 이름 · 환경 변수.** 운영 `ifp_test`(`IPONIC_DB_DSN`), 시험 모드 `ifp_mode_test`(`IPONIC_DB_DSN_TEST`, 없으면 전환 409 `SWITCH_UNAVAILABLE{reason: NO_TEST_DB}`, 전환 시작 때 붙지 못하면 `{reason: TEST_DB_UNREACHABLE}`, 같은 DB면 `{reason: SAME_DB}` — 사용자 결정 12-16). 켤 때 시험 DB에 붙지 못해도 브리지는 켜진다. 브리지는 "이름이 `_test`로 끝남" 규칙을 쓰지 않고 같은 DB(서버 · 포트 · `current_database()`)만 거절한다.
- **거절 코드.** 전환: 400 `BAD_REQUEST`, 403 `NOT_ADMIN` · `NOT_DEV`, 404 `UNKNOWN_ACCOUNT`, 409 `CLOSING` · `MODE_SWITCHING` · `SWITCH_UNAVAILABLE` · `IDEMPOTENCY_CONFLICT`, 503 `BUSY`. 취소: 403 · 404, 409 `NOT_SWITCHING` · `NOT_CANCELLABLE` · `IDEMPOTENCY_CONFLICT`. 전환 중 [작업 시작](`RUN`): 409 `MODE_SWITCHING`(`PAUSE`는 받음). 전환 중 마감: 409 `CLOSE_BLOCKED{MODE_SWITCHING}`(있음), 시험 모드 마감: 409 `TEST_MODE`(먼저).
- **기록.** 새 `admin_action` 값을 두지 않는다. 전환의 정지 쓰기는 `SERVICE_PAUSE`(값이 바뀔 때만), `request_id`는 요청 키, `payload.via = "mode_switch"`. 취소는 브리지 로그에만.
- **화면 문구.** 내부 이름(fleet · central · bridge · DB 등)과 전문 용어를 화면에 쓰지 않는다. 설계안이 정한 문구는 그대로: 확인 창 셋(3-4), 띠 "시험 모드", 빠진 쪽 셋(3-3 (라) · 3-3 (라) ④ 실패), [중단] 확인(3-3 (마)).
- **커밋.** 한국어, 기존 꼴(`feat(bridge): …`, `feat(central): …`, `feat(admin): …`, `docs(명세): …`), 끝 줄 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. `docs/설계/*` · `interfaces/*` · `docs/superpowers/*` · `design/*.drawio|*.dbml|README.md`가 든 커밋은 검토 표시 전까지 훅이 막는다(Files에 "(검토 훅 대상)").

## Review Focus

1. **전환 경계에 걸친 요청 하나:** 바꾸기 전에 시작한 주문 POST가 모드 확인 · 계정 확인 · 기록을 모두 출발 DB에서 하고 도착 DB에는 아무것도 쓰지 않아야 한다 → Task 4 `test_request_pinned_across_swap`.
2. **④ 중간 실패:** 도착 DB에 정지를 쓴 뒤 새 리스너가 실패해도 `SWITCHING`에 머물고 `missing == ["bridge"]`, `/system/mode`는 나가지 않고 [작업 시작]은 409여야 한다 → Task 6 `test_switch_failure_stays_and_marks_bridge`.
3. **늦은 신호:** T 앞의 SYNCING, 앞 전환의 `MODE_SWITCHED`(epoch ≤ E), 다른 모드의 `MODE_SWITCHED`는 완료로 세지 않는다 → Task 6 `test_completion_ignores_old_signals`, Task 6 `test_central_watch.py::test_resynced_needs_syncing_after_arm`.
4. **켜지는 중인 central:** 브리지 목록 서비스를 아직 못 찾아 CONNECTING인 central에 모드가 바뀌어 와도 SYNCING으로 건너뛰지 않는다 → Task 2 `test_mode_change_while_connecting_does_not_resync`.
5. **같은 DB를 다른 글자로:** `host=localhost`와 `host=127.0.0.1`처럼 글자가 달라도 같은 DB면 켤 때 · ④ 모두 거절한다 → Task 3 `test_same_database_through_different_dsn_strings`.

---

## 파일 구조

| 파일 | 할 일 |
|---|---|
| `docs/설계/인터페이스_명세.md`, `docs/설계/통신_규칙.md` | 명세 v0.23 · IR-73 v1.16 (Task 1) |
| `pc/central/central/{lifecycle,board,central_node}.py` | 모드 바뀜 → SYNCING 재진입, 목록 1.5초 미룸 (Task 2) |
| `pc/service_bridge/service_bridge/core/db.py` | `DbBundle` · `DbSnap` · `DbHolder` · 같은 DB 검사 (Task 3) |
| `.../main.py`, `.../ros/{bridge_node,dispatcher,command_sender,run_mode_sender}.py` | 풀 대신 쥐개, `publish_mode`, 절차 타이머 (Task 3 · 6) |
| `.../web/{app,listener}.py` | 모드 함수, 요청 묶음 고정, 리스너 슬롯, 전환 API · `work_state.switch` · 역할 · 시험 API (Task 4 · 7 · 8 · 12) |
| `.../core/mode_switch.py` | 뼈대를 `ModeSwitcher`로 (Task 5 · 6) |
| `.../core/{run_mode,close,central_watch,fleet_events,snapshot,intake,admin_commands}.py`, `.../ros/convert.py` | 잠금 뒤 읽기, 409, 완료 신호, `T` 접두, 시험 명령 |
| `.../tools/{clone_test_db,prepare_test_orders}.py` (새) | 복제 · 정리 · 시험 주문 (Task 11) |
| `.../web/static/admin/*`, `static/common/{live,demo,words}.js`, `static/test/*` | 전환 · 시험 화면 (Task 8 ~ 10 · 13) |
| `docs/시험_모드_실행_안내.md` (새), `pc/service_bridge/README.md` 등 | 실행 안내 (Task 11) |

---

### Task 1: 명세 · 통신 규칙을 먼저 적는다 (IR-91)

**Files:** (검토 훅 대상)
- Modify: `docs/설계/인터페이스_명세.md` 머리(`:1` 판, 수정일), 1.2 번호 줄(`:51`), 3.1 표(`:101-150`, `work_state` `:142`의 "시험 진입 중 · 복구 중 칸은 미정"), 3.2(`:151-171`), 4.1 `SystemMode` 주석(`:272`), 4.4 끝(강제 입력 키 표), 5장 운영 모드 줄(`:666`), 8장 이력
- Modify: `docs/설계/통신_규칙.md` IR-73(`:126`), 머리 판 v1.16, 이력
- Add: `docs/superpowers/specs/2026-12-16-sprint7-test-mode-design.md`(지금 미추적), 이 계획 파일

**Interfaces:**
- Produces (문서, Task 2 · 4 ~ 13이 따름):
  - `POST /api/admin/system_mode` — 머리 `Idempotency-Key`(UUID 필수), 본문 `{account_id, mode}`(`NORMAL` · `TEST`, 모르는 칸 거절), 202 `{system_mode, switching, changed}`, 오류는 Global Constraints 전환 줄. [시험 모드로]는 DEV만(403 `NOT_DEV`, 실수 방지이며 신원 확인 아님). 같은 키: 브리지가 켜져 있고 그 전환이 진행 중이면 처음 답, 끝난 뒤 · 재시작 뒤에는 `changed:false`(IR-50과 다른 점을 적음).
  - `POST /api/admin/system_mode/cancel` — 키, 본문 `{account_id}`, 202 `{system_mode, switching: null, canceled: true}`(출발 모드 그대로, 작업 모드 정지), 오류는 Global Constraints 취소 줄. ② 동안만.
  - `GET /api/snapshot?view=admin&account_id=` — 답에 `role`(`ADMIN` · `DEV`), 모르는 번호 404 `UNKNOWN_ACCOUNT`. `account_id`가 없으면 `role: null`(지금 호출 그대로).
  - `work_state.switch` — 없으면 `null`, 있으면 `{phase, from, to, blocking:[{trip_id, status, reason}], paused_applied, cancellable, missing}`. `phase`는 `PAUSING` · `WAITING` · `SWITCHING` · `CONFIRMING`(`ENTRY_CLOSE` · `EXIT_CLOSE`는 C-13b 전에는 나오지 않음). `missing`: `[]` · `["central"]` · `["fleet"]` · 둘 · `["bridge"]`.
  - `POST /api/admin/run_mode` 오류에 409 `MODE_SWITCHING`(`RUN`만).
  - `POST /api/admin/test/force` 본문 `{account_id, robot_id, kind: CONDITION|STATE|CLEAR, key, value}`, `POST /api/admin/test/charge_end` 본문 `{account_id, robot_id}` — 키 필수, 202는 관리 명령과 같은 모양, 결과는 `GET /api/admin/commands/{request_id}`와 WS. 정상 모드 404(코드는 "결정 기록" 1, 기본 `UNKNOWN_COMMAND`), 403 `NOT_DEV`, 409 `MODE_SWITCHING`, 표 밖 값 400 `BAD_REQUEST`. `POST /api/admin/commands/{command}`는 시험 명령 이름을 받지 않음(404 `UNKNOWN_COMMAND`).
  - WS `robots` 항목에 `mode` · `forced` 칸.
  - 1.2 번호 줄: 시험 주문 준비 도구가 새로 만드는 주문만 접두 `T`(`T-20261218-0001`, 운반 건 `T-20261218-0001-1`).
  - 3.2: central은 `/system/mode` 값이 바뀌면(처음 값 아님, CONNECTING 아님) SYNCING으로 다시 들어가 주문판을 비우고 목록을 1.5초 뒤 부른다. 작업 모드 · `boot_id`는 유지.
  - 4.4 끝 강제 입력 키 표: 설계 3-6 표 그대로(Pode `nav_fail`(CONDITION, 1 이상 정수) · `ERROR`(STATE, 아무 글), 양팔 `ERROR` · `PAUSED`(STATE) · `hide_kind`(CONDITION, `choco_bar` · `mentos` · `mnms`), 출고 팔 `swap_fail`(CONDITION, 값은 Phony 요청 문서 표 — "설계안과 다른 사실" 4), 모두 `CLEAR`(키를 비우면 전부)).
  - 4.1 `SystemMode` 주석 · 5장 운영 모드 줄: "켤 때 정한 모드" → "브리지가 켤 때 정하고, 웹 전환 때 다시 냄(재시작 없음)".
  - IR-73: central 재진입(1.5초 미룸), 브리지가 전환 때 `/system/mode`를 다시 냄(같은 값 다시 내기는 무시됨).

- [ ] **Step 1: 명세를 고친다.** 머리 판은 v0.23(PR #73이 v0.22). 병합 순서가 바뀌면 병합 때 다시 매긴다(설계 4장). 이력 줄 하나.
- [ ] **Step 2: 통신 규칙 IR-73을 고친다.** 판 v1.16, 이력 줄.
- [ ] **Step 3: contract 검사** — Run: `python tools/ci/check_contract.py --base origin/dev` → `심각 0`(contract 파일 변경 없음)
- [ ] **Step 4: Commit**

```bash
git add docs/설계/인터페이스_명세.md docs/설계/통신_규칙.md docs/superpowers/specs/2026-12-16-sprint7-test-mode-design.md docs/superpowers/plans/2026-12-16-sprint7-test-mode.md
git commit -m "docs(명세): 시험 모드 전환 API · work_state.switch · 역할 읽기 · 강제 입력 키 표, IR-73 central 재진입 (IR-91)"
```

---

### Task 2: TM-02 central — 모드가 바뀌면 SYNCING으로 다시 들어감

**Files:**
- Modify: `pc/central/central/board.py`(새 `clear`), `pc/central/central/lifecycle.py`(새 `resync`), `pc/central/central/central_node.py:138-143`(`_on_system_mode`)
- Test: `pc/central/test/test_lifecycle.py`, `pc/central/test/test_central_node.py`

**Interfaces:**
- Produces:
  - `Board.clear() -> None` — `_entries` · `_answers` · `_finished` · `_held`를 모두 비운다(비우지 않으면 `load`가 아는 번호를 건너뜀).
  - `Lifecycle.resync() -> bool` — `state`가 `SYNCING` · `RUNNING`일 때만: `state = SYNCING`, `_list_loaded = False`, `_failures = 0`, 주문판 `clear()`, True. `CONNECTING`이면 아무것도 안 하고 False. `_mode_received`는 그대로.
  - `RESYNC_LIST_DELAY_SEC = 1.5` (`central_node.py`).
  - `CentralNode._on_system_mode`: 값이 바뀌었고 `_mode_seen`이 이미 참이면 `self._life.resync()`. True면 걸린 목록 요청을 버리고(`remove_pending_request` + `_comm.dropped(…, "RESYNC")`, `_pending = None`), `_next_call_at = monotonic() + RESYNC_LIST_DELAY_SEC`, `_publish_state()` 바로 한 번, INFO 로그 `system mode {old} → {new}: SYNCING 다시 들어감`. `boot_id`는 바꾸지 않는다.

- [ ] **Step 1: 실패하는 시험**

```python
# test_lifecycle.py
def test_resync_clears_board_and_runs_on_list_without_mode_wait():  # RUNNING → resync() True, SYNCING, entries == [], knows("A") False; on_list(...) → RUNNING (작업 모드 다시 안 받음)
def test_resync_ignored_while_connecting():                          # CONNECTING → resync() False, state 그대로
# test_central_node.py
def test_mode_change_resyncs_with_delayed_list():   # start_running → list_calls 기록 → stub이 NORMAL 발행 → 1.4초 안 list_calls 그대로, /central/state에 SYNCING이 2번 이상(바로 1 + 1초 주기 1) 뒤 RUNNING, boot_id 같음, 주문판 run_mode 그대로
def test_same_or_first_mode_does_nothing():         # 같은 TEST 다시 → state RUNNING 그대로, list_calls 그대로
def test_late_list_answer_after_resync_is_dropped(): # 답을 늦추는 stub(never_answers 꼴)으로 목록을 건 채 모드 바꿈 → 그 future의 답은 on_list에 닿지 않음, 새 요청이 1.5초 뒤 나감
def test_mode_change_while_connecting_does_not_resync():  # (Review Focus 4) 목록 서비스 없는 stub으로 /system/mode를 TEST → NORMAL → state CONNECTING 그대로
```

- [ ] **Step 2: 실패 확인** — Run: `$CENTRAL_TEST` → 새 시험 FAIL(`resync` · `clear` 없음)
- [ ] **Step 3: 구현** (위 Interfaces 그대로)
- [ ] **Step 4: 통과 확인** — Run: `$CENTRAL_TEST` → 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(central): 운영 모드가 바뀌면 SYNCING으로 다시 들어가 목록을 1.5초 뒤 부름 (TM-02)"`

---

### Task 3: TM-04 브리지 쥐개 — 두 묶음 · 같은 DB 거절 · ROS 쪽 다섯 곳

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/db.py`, `.../main.py:24-54` · `:97-136`, `.../ros/bridge_node.py`(생성자 · `mode` · 서버 콜백 · `_central_restarted` · `_probe_db` · 새 `publish_mode`), `.../ros/dispatcher.py`(`_pool` → 쥐개, 보낸 묶음 기억), `.../ros/command_sender.py`(줄마다 묶음), `.../ros/run_mode_sender.py`(틱마다 한 번 읽음, 새 `is_applied`)
- Test: `pc/service_bridge/test/conftest.py`(둘째 DB 틀 `test_db2` · `pool2`), `test_db_holder.py`(새), `test_dispatcher_node.py`, `test_command_sender.py`, `test_bridge_node.py`, `test_web_loop.py`(`build` 새 서명)

**Interfaces:**
- Produces (`core/db.py`, ROS 없음):

```python
DB_IDENTITY_SQL = "SELECT host(inet_server_addr()), inet_server_port(), current_database()"

@dataclass(frozen=True)
class DbBundle:
    dsn: str                      # LISTEN · 같은 DB 검사용
    bridge_pool: ConnectionPool   # C-14 뒤에는 묶음 안 풀 수 · 계정만 바뀜
    web_pool: ConnectionPool
    def close(self, timeout: float = 5.0) -> None

@dataclass(frozen=True)
class DbSnap:
    gen: int
    mode: str
    bundle: DbBundle

def open_bundle(dsn: str) -> DbBundle            # make_pool 둘, open(wait=False) (main.py:103-107과 같음)
def db_identity(dsn: str, timeout: float = 3.0) -> tuple[str | None, int | None, str]
def same_database(a_dsn: str, b_dsn: str, timeout: float = 3.0) -> bool
def dsns_from_env() -> dict[str, str]            # {"NORMAL": IPONIC_DB_DSN} + IPONIC_DB_DSN_TEST가 있으면 "TEST"

class DbHolder:
    def __init__(self, dsns: dict[str, str], opener: Callable[[str], DbBundle] = open_bundle)
    @classmethod
    def fixed(cls, bridge_pool, web_pool, dsn: str, mode: str | None = None) -> "DbHolder"
        # 묶음 하나(시험 · 옛 호출). mode가 있으면 그 모드로 시작된 상태(gen 1), None이면 start(mode)가 모드만 정함
    def start(self, mode: str) -> DbSnap        # 켤 때 한 번. 그 모드 묶음을 열고 gen = 1
    def current(self) -> DbSnap                 # 잠금 안에서 읽는 바꿀 수 없는 값
    def has(self, mode: str) -> bool
    def open_for(self, mode: str) -> DbBundle   # ④ 도착 묶음 열기
    def swap(self, mode: str, bundle: DbBundle) -> DbSnap   # gen + 1, 옛 DbSnap을 돌려줌(닫기는 부른 쪽)
```

- `main.build(db: DbHolder, **node_kwargs) -> tuple[BridgeNode, FastAPI]`. `main()`: `dsns = dsns_from_env()`; `"TEST"`가 있으면 `same_database(dsns["NORMAL"], dsns["TEST"])`가 참이면 `SystemExit("두 DB 연결이 같은 DB를 가리켜 켜지 않음 …")`. 시험 DB에 붙지 못해 예외가 나면 켜기를 멈추지 않고 WARN "시험 DB에 붙지 못함 — 전환을 시작할 때 다시 확인"만 남긴다(사용자 결정 12-16, "결정 기록" 2). 시험: `test_main_starts_when_test_db_unreachable`(붙지 못하는 DSN → `SystemExit` 없음). 끌 때 `db.current().bundle.close()`.
- `BridgeNode.__init__(self, db: DbHolder | ConnectionPool, …)` — 풀이면 `DbHolder.fixed(pool, pool, pool.conninfo)`로 감싼다(옛 시험 그대로). 매개변수 `mode`를 읽어 `db.start(mode)`. `mode` 속성 · `CommLog(mode=…)`는 `self._db.current().mode`. 서버 콜백 · `_central_restarted` · `_probe_db`는 시작할 때 `self._db.current().bundle.bridge_pool`을 한 번 읽는다(P7).
- `BridgeNode.publish_mode() -> None` — 지금 모드로 `/system/mode` 한 번(같은 값이어도 냄, P3). 켤 때 발행도 이 함수.
- `Dispatcher(node, db: DbHolder, contract, can_dispatch, *, comm)` — `_send_head`에서 읽은 `DbSnap`을 `self._sent_db`에 두고 `_handle_reply` · `_abandon` · `_fail`은 그 풀을 쓴다. 닫힌 풀이면 경고 로그만.
- `CommandSender(node, db: DbHolder, …)` — `_Row`에 `db: DbSnap`(읽은 때의 값), `_record_resp` · `_finish_rows`는 줄의 풀을 쓴다. `_read`는 `current()`.
- `RunModeSender(node, db: DbHolder, …)` — `_tick`이 `current()`를 한 번 읽는다. 새 `is_applied(want: str) -> bool` = `self._sync.is_applied(self._watch.current_boot_id(), want)`.

- [ ] **Step 1: 실패하는 시험**

```python
# test_db_holder.py (DB)
def test_start_then_swap_bumps_gen_and_returns_old(test_db, test_db2)   # gen 1 → 2, 옛 DbSnap.mode NORMAL, current().mode TEST
def test_has_test_only_with_test_dsn(monkeypatch)                       # IPONIC_DB_DSN_TEST 없음 → has("TEST") False
def test_same_database_through_different_dsn_strings(test_db)           # (Review Focus 5) host=127.0.0.1 · host=localhost 같은 dbname → True
def test_two_test_dbs_are_not_same(test_db, test_db2)                   # False
def test_main_refuses_same_db(monkeypatch, test_db)                     # 두 변수에 같은 DB → main()이 SystemExit, 노드를 만들지 않음
# test_dispatcher_node.py
def test_reply_after_swap_records_to_send_db(...)   # 보낸 뒤 swap → 답의 record_ack가 첫 DB에만, 둘째 DB trip_dispatch 그대로
# test_command_sender.py
def test_row_records_reply_in_db_it_was_read_from(...)
# test_bridge_node.py
def test_publish_mode_sends_current_mode(spin, pool, pool2)  # swap(TEST) 뒤 publish_mode → /system/mode 구독자가 TEST를 받음
```

- [ ] **Step 2: 실패 확인** — Run: `$BRIDGE_TEST pc/service_bridge/test/test_db_holder.py pc/service_bridge/test/test_dispatcher_node.py pc/service_bridge/test/test_command_sender.py pc/service_bridge/test/test_bridge_node.py` → 새 시험 FAIL
- [ ] **Step 3: 구현.** `test_web_loop.py`의 `Loop`는 `build(DbHolder.fixed(pool, web_pool, pool.conninfo), parameter_overrides=…)`로 고친다.
- [ ] **Step 4: 통과 확인** — Run: `$BRIDGE_TEST` → 모두 PASS(옛 시험 포함)
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): DB 쥐개로 모드별 묶음 · 같은 DB 거절 · 보낸 묶음에 답 쓰기, /system/mode 다시 내기 (TM-04)"`

---

### Task 4: TM-04 웹 — 모드 함수, 요청 묶음 고정, 리스너 슬롯 · 화면 끊기

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/app.py`(`create_app` 서명, `:236` · `:242` · `:379` · `:406` · `:472` · `:603`의 `mode`, 모든 `pool.connection()` 자리), `.../web/listener.py`(새 `ListenerSlot`)
- Test: `pc/service_bridge/test/test_web.py`(`_make_client`를 `DbHolder.fixed`로)

**Interfaces:**
- Consumes: `DbHolder` · `DbSnap`(Task 3)
- Produces:
  - `create_app(db: DbHolder, wake_dispatch, wake_commands=…, wake_run_mode=…) -> FastAPI`(Task 7에서 `switcher` 인자를 더함). 웹 안 `mode` 문자열은 `def _mode() -> str: return db.current().mode`로 바꾼다.
  - 요청 하나는 처음에 `snap = db.current()`를 한 번 읽고 그 안의 `snap.mode` · `snap.bundle.web_pool`만 쓴다(주문 POST의 모드 확인 · 계정 확인 · 기록 셋 모두, `web/app.py:472-501`). 스냅샷 · ticker · 일꾼은 부를 때마다 읽는다.
  - `class ListenerSlot` (`web/listener.py`): `__init__(on_seq, on_reconnect, on_connect=None, on_status=None)`, `start(dsn: str) -> None`(새 `stop` 이벤트와 `run_listener` 작업), `async stop(timeout: float = 2.0) -> None`(작업이 끝날 때까지). lifespan은 이 슬롯을 쓴다.
  - `app.state.web_switch: WebSwitchPort` — 다른 스레드에서 부르는 동기 함수 셋, 안에서 `asyncio.run_coroutine_threadsafe(…, loop).result(timeout=5.0)`:
    - `stop_listener() -> None`, `start_listener(dsn: str) -> None`
    - `reset_screens() -> None`: `close_push["sent"]`를 모름으로 되돌리고 `request_close()` · `request_stock()`, 그다음 `hub.close_all()`(`web/hub.py:134-136`).

- [ ] **Step 1: 실패하는 시험** (`test_web.py`)

```python
def test_mode_follows_holder(client2)               # holder.swap("TEST", bundle2) 뒤 POST /api/orders → 503 MAINTENANCE, 관리자 work_state.system_mode TEST, 고객 customer_notice MAINTENANCE
def test_request_pinned_across_swap(client2, monkeypatch)  # (Review Focus 1) account_exists 안에서 swap → 202, 주문 줄은 첫 DB에만, 둘째 DB orders 0
def test_listener_moves_and_screens_reconnect(client2)     # stop_listener → swap → start_listener(dsn2): listener_pid 바뀜, 열린 관리자 WS가 닫히고 다시 붙은 첫 스냅샷이 둘째 DB 것
def test_customer_unknown_in_new_db_gets_4404(client2)    # 둘째 DB에 없는 고객 번호로 다시 붙음 → close 4404
```

(`client2`: 첫 DB `pool`, 둘째 DB `pool2`로 만든 `DbHolder`를 쥔 클라이언트 틀. `c.holder`로 바꿈)

- [ ] **Step 2: 실패 확인** — Run: `$BRIDGE_TEST pc/service_bridge/test/test_web.py` → 새 시험 FAIL
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — Run: `$BRIDGE_TEST` → 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(web): 웹이 DB 쥐개를 읽음 — 요청마다 묶음 고정, 리스너 슬롯, 전환 때 화면 다시 연결 (TM-04)"`

---

### Task 5: TM-03 ① · ② — 전환 시작 · 기다림 · 전환 잠금 · 취소, 잠금 뒤 읽기

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/mode_switch.py`(뼈대를 구현으로, 머리 주석의 "U-05 열림" · "관리 명령 권장안" · 5 · 6단계 순서 · `PAUSING` 주석 · `started_at` 설명을 설계 7장대로), `.../core/run_mode.py`(`write_run_mode`, `set_run_mode`), `.../core/close.py:73-116`(`switching`)
- Delete: `pc/service_bridge/test/test_mode_switch_skeleton.py` (설계 5장 "뒤집음")
- Test: `pc/service_bridge/test/test_mode_switch.py`(새), `test_run_mode.py`, `test_close.py`

**Interfaces:**
- Consumes: `DbHolder`(Task 3), `blocking_trips` · `hard_blocking`(`core/blocking.py`)
- Produces (`core/mode_switch.py`, ROS 없음):

```python
MODES = ("NORMAL", "TEST")
# PAUSING · WAITING · ENTRY_CLOSE · SWITCHING · EXIT_CLOSE · CONFIRMING 값은 뼈대 그대로
CONFIRM_MISSING_SEC = 60.0
OLD_BUNDLE_DRAIN_SEC = 5.0

@dataclass(frozen=True)
class SwitchState:
    phase: str
    from_mode: str
    to_mode: str
    run_mode_before: str
    account_id: int
    started_at: float                    # 요청 받은 때(기록용). 60초는 confirm_started_at부터
    request_id: str
    epoch_floor: int | None = None       # ④에서 올린 E
    confirm_started_at: float | None = None   # T
    blocking: tuple[BlockingTrip, ...] = ()
    paused_applied: bool = False
    fleet_done: bool = False
    missing: tuple[str, ...] = ()
    def view(self) -> dict               # work_state.switch 모양, cancellable = phase == WAITING

@dataclass(frozen=True)
class SwitchReply:
    system_mode: str
    switching: dict | None
    changed: bool = False
    canceled: bool = False
    replayed: bool = False
    def body(self) -> dict               # 전환: {system_mode, switching, changed} · 취소: {system_mode, switching, canceled}

@dataclass
class SwitchPorts:                       # 기본값은 아무것도 안 함(core 시험용). main.build가 채움(Task 6)
    pause_applied: Callable[[], bool]
    wake_run_mode: Callable[[], None]
    stop_listener: Callable[[], None]
    start_listener: Callable[[str], None]
    reset_screens: Callable[[], None]
    publish_mode: Callable[[], None]
    arm_central: Callable[[float], None]
    central_resynced: Callable[[], bool]

class ModeSwitcher:
    def __init__(self, db: DbHolder, ports: SwitchPorts, *, clock: Callable[[], float] = time.monotonic)
    version: int                                     # 상태가 바뀔 때마다 + 1 (웹 ticker 비교)
    def current(self) -> SwitchState | None
    def is_switching(self) -> bool
    def view(self) -> dict | None
    def begin(self, conn, from_mode: str, to_mode: str, account_id: int, key: str) -> SwitchReply | PlaceError
    def cancel(self, account_id: int, key: str) -> SwitchReply | PlaceError
    def step(self) -> None                           # 1초 타이머. 이 Task는 ②와 SWITCHING 진입까지, ④ ⑥은 Task 6
    def on_mode_switched(self, mode: str, epoch: int) -> None   # Task 6
    last_check_hook: Callable[[], None]              # 시험용: ② 마지막 검사 뒤, 전환 잠금 안
```

- `begin` 순서(`conn`은 웹 요청이 읽은 묶음의 연결): 같은 키가 진행 중 전환의 `request_id`면 같은 `to_mode` · 계정일 때 `replayed=True` 처음 답, 아니면 409 `IDEMPOTENCY_CONFLICT` → 전환 중이면 409 `MODE_SWITCHING` → `to_mode == from_mode`면 `changed=False`(아무것도 안 씀) → `not db.has(to_mode)`면 409 `SWITCH_UNAVAILABLE{reason: NO_TEST_DB}` → (잠금 밖에서, 3초 제한) `same_database(지금 묶음 dsn, 도착 dsn)`: 붙지 못하면 409 `SWITCH_UNAVAILABLE{reason: TEST_DB_UNREACHABLE}`, 같으면 409 `SWITCH_UNAVAILABLE{reason: SAME_DB}`(사용자 결정 12-16) → 트랜잭션: `pg_advisory_xact_lock(7001)` → `stock_close IN_PROGRESS`면 409 `CLOSING` → `run_state FOR UPDATE`로 `before` → 전환 잠금 안에서 다시 "전환 중?" 확인 후 `write_run_mode(conn, "PAUSE", account_id, "mode_switch", request_id=key, extra={"switch": {"from": from_mode, "to": to_mode}})` → 상태 `PAUSING` 세움(커밋 직전). 커밋 예외면 잠금 안에서 그 키의 상태를 지우고 다시 올림. 커밋 뒤 `WAITING`, `ports.wake_run_mode()`, INFO 로그.
- `step`의 ②: `current().bundle.bridge_pool`로 `hard_blocking(blocking_trips(conn))`와 `ports.pause_applied()`를 읽어 상태에 둔다(바뀌면 `version` + 1). 막는 건 0이고 반영됐으면 전환 잠금 안에서 다시 읽어 확인 → `last_check_hook()` → `SWITCHING` → 잠금 밖에서 `self._do_switch()`(Task 6). 다시 읽었을 때 상태가 없거나 다른 키면 멈춘다.
- `cancel`: 같은 키면 처음 답 → 잠금 안에서 상태 없음 409 `NOT_SWITCHING`, `WAITING`이 아니면 409 `NOT_CANCELLABLE` → 상태 비움 · `version` + 1 · INFO 로그 `전환 취소 {from}→{to} account={id}`. DB에 쓰지 않는다.
- `run_mode.write_run_mode(conn, mode, account_id, via, close_id=None, *, request_id: str | None = None, extra: dict | None = None) -> str` — `request_id`를 `admin_action.request_id`에, `extra`를 payload에 합친다. 옛 호출은 그대로.
- `run_mode.set_run_mode(conn, mode, account_id, key, *, switching: Callable[[], bool] = lambda: False)` — `_set`에서 마감 검사 뒤 `mode == "RUN" and switching()`이면 `PlaceError(409, "MODE_SWITCHING", "모드 전환 중에는 작업을 시작할 수 없음")`.
- `close.start_close(conn, account_id, key, *, switching: bool | Callable[[], bool])` — `_start`가 7001을 쥔 뒤 `switching()`을 부른다(값이면 그대로).

- [ ] **Step 1: 실패하는 시험** (`test_mode_switch.py`, 두 DB 틀 + 가짜 `SwitchPorts`)

```python
def test_begin_pauses_from_db_and_waits(...)        # RUN에서 begin TEST → changed True, 첫 DB run_state PAUSE, SERVICE_PAUSE 한 줄(request_id=key, payload via=mode_switch, switch={from:NORMAL,to:TEST}), phase WAITING, wake_run_mode 1번
def test_begin_same_mode_is_unchanged(...)          # changed False, admin_action 0줄, current() None
def test_begin_replay_and_conflicts(...)            # 같은 키 → replayed True 같은 switching; 다른 키 → 409 MODE_SWITCHING; 같은 키 다른 to → 409 IDEMPOTENCY_CONFLICT
def test_begin_without_test_db_409(...)             # detail == {"reason": "NO_TEST_DB"}
def test_begin_while_closing_409(...)
def test_begin_commit_failure_reverts_state(...)    # 커밋 직전 예외 주입 → current() None, run_state 그대로
def test_close_and_switch_never_both_start(conn_factory, ...)  # 두 순서: 한 연결이 7001을 쥔 채 대기 → 상대가 마감이면 409 CLOSING, 전환이면 CLOSE_BLOCKED MODE_SWITCHING
def test_waiting_shows_blocking_and_needs_pause_applied(...)   # ASSIGNED 하나 → blocking에 보이고 머묾; 0건이어도 pause_applied False면 머묾; 재배정 대기(로봇 없음 · 담은 수 0)는 막지 않음
def test_cancel_in_waiting_both_directions(...)     # NORMAL→TEST · TEST→NORMAL: 상태 없음, 출발 DB PAUSE 그대로, holder gen · mode 그대로, publish_mode 0번
def test_cancel_outside_waiting(...)                # 없음 → 409 NOT_SWITCHING, SWITCHING · CONFIRMING → 409 NOT_CANCELLABLE
def test_cancel_race_with_last_check(...)           # 훅 안에서 다른 스레드가 cancel → 409 NOT_CANCELLABLE, _do_switch 1번; 훅 전 cancel → 202, _do_switch 0번
# test_run_mode.py
def test_run_rejected_while_switching(conn, admin)  # switching=lambda: True: RUN → 409 MODE_SWITCHING, PAUSE → 받음(새 키면 기록 한 줄, 값 그대로); 같은 키 다시 보냄은 처음 답
# test_close.py
def test_start_close_reads_switching_after_lock(conn, admin)  # switching 함수가 7001을 쥔 뒤 불림(부른 때 pg_locks에 7001 있음)
```

- [ ] **Step 2: 실패 확인** — Run: `$BRIDGE_TEST pc/service_bridge/test/test_mode_switch.py pc/service_bridge/test/test_run_mode.py pc/service_bridge/test/test_close.py`
- [ ] **Step 3: 구현** (`_do_switch`는 이 Task에서 `NotImplementedError`, 시험은 가짜로 바꿔 끼움)
- [ ] **Step 4: 통과 확인** — Run: `$BRIDGE_TEST` → 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): 모드 전환 시작 · 기다림 · 취소와 마감 · 작업 시작의 잠금 뒤 전환 확인 (TM-03)"`

---

### Task 6: TM-03 ④ · ⑥ — 바꾸기 · 세대 올림 · 완료 판정 · ④ 실패, 노드 연결

**Files:**
- Modify: `.../core/mode_switch.py`(`_do_switch`, ⑥ 판정, `on_mode_switched`), `.../core/central_watch.py`(`arm` · `resynced`), `.../core/fleet_events.py`(새 `mode_switched_of`), `.../ros/bridge_node.py`(절차 타이머, `_on_event`, `pause_applied`), `.../main.py`(`build`가 `ModeSwitcher` · `SwitchPorts`를 엮음)
- Test: `test_mode_switch.py`, `test_central_watch.py`, `test_fleet_events.py`, `test_bridge_node.py`

**Interfaces:**
- Consumes: Task 3 · 4 · 5의 이름
- Produces:
  - `_do_switch()` 순서(③ · ⑤ 자리는 건너뜀): `bundle = db.open_for(to)` → `same_database(옛 dsn, bundle.dsn)`면 실패 → 출발 DB `SELECT epoch FROM bridge_session WHERE node = 'fleet'`(없으면 0) → 도착 DB 한 트랜잭션: `run_state FOR UPDATE` → `write_run_mode(…, "PAUSE", account_id, "mode_switch", request_id=key, extra=…)` → E = max(두 값) + 1, `INSERT INTO bridge_session (node, epoch, boot_id) VALUES ('fleet', E, '') ON CONFLICT (node) DO UPDATE SET epoch = EXCLUDED.epoch, boot_id = '', hello_at = now()` → `ports.stop_listener()` → `old = db.swap(to, bundle)` → `ports.start_listener(bundle.dsn)` → `ports.reset_screens()` → 상태 `epoch_floor = E` → T = `clock()`, `ports.arm_central(T)`, 상태 `CONFIRMING` · `confirm_started_at = T` → `ports.publish_mode()` → 데몬 스레드에서 `old.bundle.close(OLD_BUNDLE_DRAIN_SEC)`.
  - 실패(어느 자리든 예외): 상태 `SWITCHING`에 두고 `missing = ("bridge",)`, `version` + 1, ERROR 로그. 아직 바꾸지 않았으면 새 묶음을 닫는다. `/system/mode`는 내지 않는다.
  - ⑥ (`step`): `ports.central_resynced()`와 `fleet_done`이 모두 참이면 상태 비움 · INFO `전환 끝 {from}→{to} E={E}`. 아니면 `clock() - T >= CONFIRM_MISSING_SEC`일 때 `missing`을 빠진 쪽(`"central"`, `"fleet"` 순)으로, 바뀔 때만 `version` + 1.
  - `on_mode_switched(mode, epoch)`: 잠금 안에서 `CONFIRMING`이고 `clock() >= T`, `mode == to_mode`, `epoch > epoch_floor`일 때만 `fleet_done = True`.
  - `CentralWatch.arm(t: float) -> None`, `CentralWatch.resynced(now: float) -> bool` — `on_state`가 `arm` 뒤(`now >= t`)에 SYNCING을 받으면 그 `boot_id`를 기억, `resynced`는 그 뒤 같은 `boot_id`의 신선한 RUNNING일 때 참.
  - `fleet_events.mode_switched_of(ev: FleetEventIn) -> tuple[str, int] | None` — `code == "MODE_SWITCHED"`의 detail `mode=TEST epoch=5 open_trips=3 offline=pode2`(`fleet_manager/mode_switch.py:156-157`)을 `key=value`로 읽음. 꼴이 틀리면 None.
  - `BridgeNode`: `attach_switcher(sw: ModeSwitcher) -> None`(1초 타이머 `SWITCH_TICK_SEC`, 자기 MutuallyExclusive 그룹), `_on_event`는 `mode_switched_of`가 값을 내면 `apply_event` **전에** `sw.on_mode_switched(…)`. `pause_applied() -> bool` = central `view == "RUNNING"` and `run_mode_sender.is_applied("PAUSE")`. `arm_central(t: float) -> None` = `self._central.arm(t)`, `central_resynced() -> bool` = `self._central.resynced(time.monotonic())`.
  - `main.build`: `SwitchPorts(pause_applied=node.pause_applied, wake_run_mode=node.wake_run_mode, stop_listener/start_listener/reset_screens=app.state.web_switch의 함수, publish_mode=node.publish_mode, arm_central=node.arm_central, central_resynced=node.central_resynced)`, `app.state.switcher = sw`.

- [ ] **Step 1: 실패하는 시험**

```python
# test_mode_switch.py
def test_round_trip_normal_test_normal(...)          # 가짜 ports(pause_applied True, central_resynced는 arm 뒤 True): TEST로 → on_mode_switched("TEST", E+1) → 끝 → NORMAL로 → 끝. 두 도착 DB run_state PAUSE, holder.mode, ports 호출 순서 [stop_listener, start_listener, reset_screens, arm_central, publish_mode]
def test_epoch_bumped_to_max_plus_one(...)           # 출발 7 · 도착 3 → 도착 fleet 줄 epoch 8, boot_id ''; 도착에 줄이 없으면 넣음
def test_stale_report_after_swap_is_late(...)        # (A2 앞부분) 두 DB 모두 epoch 5 · 같은 trip 번호로 시작 → 전환 → apply_report(새 풀, epoch 5) → LATE_REPORT STALE_EPOCH, trip 그대로
def test_completion_ignores_old_signals(...)         # (Review Focus 3) epoch ≤ E · 다른 모드 · T 전 → fleet_done False
def test_missing_after_60s(...)                      # clock T+59 → missing (); T+60 → ("central", "fleet"); central만 오면 ("fleet",); version 오름
def test_switch_failure_stays_and_marks_bridge(...)  # (Review Focus 2) opener 예외 · 같은 DSN · 도착 run_state 줄 지움 · start_listener 예외 각각 → SWITCHING, missing ("bridge",), publish_mode 0번, is_switching True, cancel 409 NOT_CANCELLABLE
def test_old_bundle_closed_after_drain(...)          # 옛 묶음 close(5.0)가 불림
# test_central_watch.py
def test_resynced_needs_syncing_after_arm()          # arm 전 SYNCING → RUNNING: False; arm 뒤 SYNCING → RUNNING 같은 boot_id: True; 다른 boot_id RUNNING: False
# test_fleet_events.py
def test_mode_switched_detail_parsed()               # ("TEST", 5); 빈 offline 허용; 꼴 틀림 · 다른 code → None
# test_bridge_node.py
def test_report_event_mode_switched_reaches_switcher(spin, pool, ...)  # ReportEvent MODE_SWITCHED → accepted True, 가짜 switcher.on_mode_switched("TEST", 5)
```

- [ ] **Step 2: 실패 확인** — Run: `$BRIDGE_TEST pc/service_bridge/test/test_mode_switch.py pc/service_bridge/test/test_central_watch.py pc/service_bridge/test/test_fleet_events.py pc/service_bridge/test/test_bridge_node.py`
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — Run: `$BRIDGE_TEST` → 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): 모드 전환 바꾸기 · 세대 올림 · central · fleet 완료 판정 · 중간 실패 표시 (TM-03)"`

---

### Task 7: 전환 · 취소 API와 `work_state.switch` (9장 4번 "취소 API", 판단 A의 curl용)

**Files:**
- Modify: `.../web/app.py`(새 본문 둘 · 경로 둘, `post_run_mode` · `post_close`에 함수 넘기기, ticker 비교), `.../core/snapshot.py:95-123`(`switch` 칸)
- Test: `test_web.py`

**Interfaces:**
- Consumes: `ModeSwitcher`(Task 5 · 6), `account_role`(`core/intake.py:56`)
- Produces:
  - `create_app(db, wake_dispatch, …, switcher: ModeSwitcher | None = None)` — None이면 `ModeSwitcher(db, SwitchPorts())`(웹 시험용, 전환 API는 ②에서 멈춤).
  - `POST /api/admin/system_mode`: 키 400 → `mode` ∈ `NORMAL` · `TEST` 아니면 400 → `current_account(…, ADMIN_ROLES)` 404 · 403 `NOT_ADMIN` → `mode == "TEST"`이고 역할이 `DEV`가 아니면 403 `NOT_DEV` → `switcher.begin(conn, snap.mode, …)` → `BUSY_ERRORS`는 503 `BUSY` + `Retry-After: 1` → 202 `reply.body()`.
  - `POST /api/admin/system_mode/cancel`: 키 → 계정(ADMIN · DEV) → `switcher.cancel` → 202.
  - `post_run_mode`는 `set_run_mode(…, switching=switcher.is_switching)`, `post_close`는 `start_close(…, switching=switcher.is_switching)`(`web/app.py:636`의 값 계산을 없앰).
  - `snapshot.work_state(mode, central, run_mode, close=None, switch=None) -> dict`(`"switch"` 칸), `admin_snapshot(…, switch=None)`. 관리자 첫 스냅샷 · ticker 모두 `switcher.view()`를 싣는다. ticker는 `switcher.version`이 바뀌어도 `work_state`를 다시 보낸다(`web/app.py:376-378` 비교에 더함).

- [ ] **Step 1: 실패하는 시험** (`test_web.py`, 설계 5장 HTTP 응답 표)

```python
def test_system_mode_responses(client2, ...)    # 202 changed True · 같은 모드 changed False, 400(모드 · 키), 403 NOT_ADMIN(USER) · NOT_DEV(ADMIN이 TEST), 404, 409 MODE_SWITCHING · IDEMPOTENCY_CONFLICT · CLOSING, 409 SWITCH_UNAVAILABLE{NO_TEST_DB} · {TEST_DB_UNREACHABLE}(붙지 못하는 시험 DSN) · {SAME_DB}(client, 한 묶음)
def test_system_mode_busy_503(client2, conn_factory)   # 다른 연결이 7001을 쥠 → 503 BUSY, Retry-After 1
def test_cancel_responses(client2, ...)         # 202 {canceled: True, switching: None}, 403, 404, 409 NOT_SWITCHING · NOT_CANCELLABLE · IDEMPOTENCY_CONFLICT
def test_run_mode_during_switch(client2, ...)   # RUN 409 MODE_SWITCHING, PAUSE 202; 취소 뒤 RUN 202
def test_close_during_switch_and_in_test_mode(client2, client_test_mode)  # CLOSE_BLOCKED{MODE_SWITCHING} · TEST_MODE
def test_work_state_switch_in_snapshot_and_ticker(client2, ...)  # 첫 스냅샷 work_state.switch phase WAITING · cancellable True; 상태가 바뀌면 WS work_state가 다시 옴; 취소 뒤 switch null
```

- [ ] **Step 2: 실패 확인** — Run: `$BRIDGE_TEST pc/service_bridge/test/test_web.py`
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — Run: `$BRIDGE_TEST` → 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(web): 모드 전환 · 전환 취소 API와 work_state.switch (TM-01 · TM-05)"`

---

### 판단 A 확인 (12-16 21:00) — 실제 브리지 · central · fleet(가짜 Pode) 왕복

Task 1 ~ 7이 끝난 뒤 한 번 한다. 커밋 없음.

- [ ] **준비(터미널마다).** Global Constraints 첫 줄 뒤 `export PYTHONPATH=$PWD/pc/central:$PWD/pc/service_bridge:$PWD/pc/fleet_core:$PYTHONPATH`, `FLEET_DOMAIN_ID=79 FLEET_LOCAL=1 source tools/net/net_ds.sh && export IPONIC_DB_DSN="service=ifp_test dbname=ifp_tma_test" IPONIC_DB_DSN_TEST="service=ifp_test dbname=ifp_tmb_test" IPONIC_WEB_PORT=8097`
- [ ] **DB 둘.** `python -m service_bridge.tools.setup_db`를 두 DSN으로 한 번씩(`IPONIC_DB_DSN="$IPONIC_DB_DSN_TEST" python -m …`로 둘째). 두 DB에 같은 번호의 DEV 한 줄과 시험 DB 정지를 `python -c`(psycopg)로: `INSERT INTO account (account_id, login_id, password_hash, role, name) VALUES (900, 'dev', 'x', 'DEV', 'dev')`, 둘째 DB에 `UPDATE run_state SET run_mode = 'PAUSE'`.
- [ ] **띄우기.** A: `python -m service_bridge.main --ros-args -p mode:=NORMAL`(PID를 적어 둠). B: `python -m central.central_node`(이 작업 트리 central, `boot_id`를 적어 둠). C: `pc/service_bridge/README.md` "끝까지 확인" 4번의 `ros2 launch iponic_bringup pc.launch.py use_fake:=true … fake_central:=false monitor:=false`.
- [ ] **정상 → 시험.** `curl -s -X POST localhost:8097/api/admin/system_mode -H 'Content-Type: application/json' -H "Idempotency-Key: $(python -c 'import uuid;print(uuid.uuid4())')" -d '{"account_id":900,"mode":"TEST"}'` → 202. `timeout 120 bash -c 'until curl -s "localhost:8097/api/snapshot?view=admin" | python -c "import json,sys; w=json.load(sys.stdin)[\"work_state\"]; sys.exit(0 if w[\"switch\"] is None and w[\"system_mode\"]==\"TEST\" else 1)"; do sleep 2; done'` → 0.
- [ ] **시험 → 정상.** 같은 꼴로 `"mode":"NORMAL"`(계정 900) → 같은 대기로 `NORMAL` 확인.
- [ ] **통과 기준.** 두 방향 모두 `switch`가 null로 끝남, 브리지 로그 `전환 끝` 두 줄, central 로그 SYNCING 재진입 두 번 · `boot_id` 그대로, 브리지 PID 그대로, 두 DB `run_state` PAUSE, fleet 로그 `MODE_SWITCHED` 두 번.
- [ ] **안 되면(설계 9장).** 12-18 시험 1 · 3은 6회차 방식(브리지 다시 켬)으로 하고 "재시작 없이"는 미검증으로 적는다. 남은 시간은 ES · C-13에 쓰고 범위를 늘리지 않는다. 아래 Task는 사용자와 다시 정한다.
- [ ] **끝.** 띄운 셋을 Ctrl+C로 끄고 `kill -0 <PID>`로 남은 것이 없는지 본다.

---

## ──── 판단 A 뒤 (12-17 오전, 9장 5 ~ 7) ────

### Task 8: 역할 읽기와 관리자 화면 — 전환 버튼 · 확인 창 · 띠 · 전환 중 칸 · 60초 · [작업 시작] 끄기 · 역할별 숨김

**Files:**
- Modify: `.../web/app.py:730-739`(`get_snapshot`), `.../web/static/common/live.js`(`snapshotPath`가 관리자에도 `account_id`, 새 `postSystemMode` · `cancelSystemMode`), `static/common/demo.js`(같은 함수 흉내), `static/common/words.js`, `static/admin/{state.js,app.js,index.html,style.css}`
- Test: `test_web.py`, `static/test/admin.test.js`

**Interfaces:**
- Consumes: Task 1 API · WS 모양
- Produces:
  - `get_snapshot(view, account_id=None)`: `view == "admin"`이고 `account_id`가 있으면 `current_account`(404)와 `role = account_role(…)`을 답에 더한다. 없으면 `role: None`.
  - `words.js`: `SWITCH_CONFIRM_TEXT = {TEST: "새 주문 접수와 새 배정을 멈춥니다. 진행 중인 작업이 끝나면 시험용 기록으로 바꿉니다.", NORMAL: "시험 작업이 모두 끝나야 바뀝니다. 바뀐 뒤에도 멈춤 상태이니 확인 목록을 본 뒤 [작업 시작]을 누르세요."}`, `SWITCH_CANCEL_CONFIRM_TEXT = "전환을 그만둡니다. 지금 모드 그대로 멈춤 상태로 남습니다. 확인한 뒤 [작업 시작]을 누르세요."`, `TEST_BANNER_TEXT = "시험 모드"`, `SWITCH_MISSING_TEXT = {central: "주문 처리 프로그램을 다시 켜세요", fleet: "로봇 모드 전환이 끝났는지 확인하지 못했습니다. 알림 목록을 확인하세요", bridge: "모드 전환이 중간에 멈췄습니다. 실행 안내의 '다시 켜기'대로 서버를 다시 켜세요"}`, `SWITCH_PHASE_TEXT = {PAUSING: "멈추는 중", WAITING: "진행 중인 작업이 끝나기를 기다리는 중", SWITCHING: "기록을 바꾸는 중", CONFIRMING: "주문 처리와 로봇이 따라오는지 확인하는 중"}`(설계에 문구 없음, 다듬기는 빼는 순서 2번), `SWITCHING_TEXT = "운영 모드를 바꾸는 중이라 할 수 없습니다."`.
  - `state.js` 순수 함수:

```js
export function applyRole(s, role)              // s.role = "ADMIN" | "DEV" | null
export function modeButtons(s)                  // [{to: "TEST"|"NORMAL", label: "시험 모드로"|"정상 운영으로", confirmText}] — 전환 · 마감 중이면 []; TEST는 role DEV, NORMAL은 ADMIN · DEV (역할을 모르면 둘 다 숨김)
export function systemModeRequest(s, to, confirmFn)   // 확인 창 취소면 null, 아니면 {mode: to}
export function applySystemModeReply(s, status, body) // 202면 s.switch = body.switching; 오류는 사람 말(403 NOT_DEV "개발자 계정만 할 수 있습니다." 등, 409 CLOSING · MODE_SWITCHING, 503)
export function switchView(s)                   // null 또는 {phaseText, fromTo, rows:[{tripId, statusText, reasonText}], canCancel, missingTexts:[string], stuck: bool}
export function testBanner(s)                   // s.mode === "TEST"면 {text: TEST_BANNER_TEXT}
```

  - `applyMessage`: 스냅샷 · `work_state`의 `switch`를 `s.switch`에. `runModeButton(s)`: `s.switch`가 있으면 `{…, disabled: true, note: SWITCHING_TEXT}`. `applyRunModeReply`: 409 `MODE_SWITCHING`이면 `SWITCHING_TEXT`.
  - `app.js`: 열 때와 WS 상태가 `open`이 될 때마다 `source.reloadSnapshot()` 대신 관리자 역할 읽기 한 번(`/api/snapshot?view=admin&account_id=`)으로 `applyRole`. 위쪽 작업 모드 칸 옆에 전환 버튼, 주황 띠, 전환 중 칸(마감 칸과 같은 모양: 단계 글 · 막는 운반 건 줄 · 빠진 것과 할 일).

- [ ] **Step 1: 실패하는 시험**

```python
# test_web.py
def test_admin_snapshot_role(client, seeded)    # ADMIN → role "ADMIN", DEV → "DEV", 모르는 번호 404 UNKNOWN_ACCOUNT, account_id 없음 → role None
```

`admin.test.js`: `modeButtons` 역할 · 모드 · 전환 중 · 마감 중 조합(DEV+NORMAL → [시험 모드로], ADMIN+NORMAL → [], ADMIN+TEST → [정상 운영으로], 전환 중 → []), `systemModeRequest` 확인 창 글이 `SWITCH_CONFIRM_TEXT[to]`와 같음, `applySystemModeReply` 403 `NOT_DEV` · 409 `MODE_SWITCHING` 문구, `switchView` 단계 글 · `missing` 셋의 문구 · `["bridge"]`면 `stuck`, `runModeButton` 전환 중 꺼짐, `testBanner` TEST만, `applyMessage`가 `switch`를 담음, 화면 글에 "fleet" · "central" · "bridge" · "DB"가 없음(`words.js` 새 상수 전부 검사).

- [ ] **Step 2: 실패 확인** — Run: `$BRIDGE_TEST pc/service_bridge/test/test_web.py -k role`; `$JS_TEST` → 실패 수 > 0
- [ ] **Step 3: 구현** (`state.js` · `words.js` 먼저, 그다음 `live.js` · `demo.js` · `index.html` · `app.js` · `style.css`)
- [ ] **Step 4: 통과 확인** — 같은 두 명령 → PASS, `결과: 통과 N · 실패 0`
- [ ] **Step 5: 역할별 숨김 확인** (일정이 넘치면 마지막에 뺌: 빼면 버튼은 모두에게 보이고 서버가 403) — 손으로 `?account=<ADMIN>`과 `?account=900`을 열어 버튼이 표대로 보이고 숨는지 본다.
- [ ] **Step 6: Commit** — `git commit -m "feat(admin): 역할 읽기와 운영 모드 전환 버튼 · 확인 창 · 시험 모드 띠 · 전환 중 칸, 전환 중 작업 시작 끄기 (TM-01 · TM-05 · TM-06)"`

---

### Task 9: [전환 취소] 버튼 (빼는 순서 5번, 빼면 curl)

**Files:**
- Modify: `static/admin/{state.js,app.js}`
- Test: `static/test/admin.test.js`

**Interfaces:**
- Consumes: `switchView(s).canCancel`(Task 8), `cancelSystemMode`(Task 8 `live.js`)
- Produces: `cancelRequest(s, confirmFn)`(확인 글 `SWITCH_CANCEL_CONFIRM_TEXT`, ADMIN · DEV이고 `canCancel`일 때만 `{}`), `applyCancelReply(s, status, body)`(202면 `s.switch = null`, 409 `NOT_CANCELLABLE` → "이미 기록을 바꾸기 시작해 그만둘 수 없습니다.", `NOT_SWITCHING` → "그만둘 전환이 없습니다.").

- [ ] **Step 1: 실패하는 시험** — `cancelRequest` ② 밖 · 역할 없음이면 null, `applyCancelReply` 셋.
- [ ] **Step 2: 실패 확인** — `$JS_TEST`
- [ ] **Step 3: 구현** — 전환 중 칸에 버튼, 키는 누를 때마다 새로.
- [ ] **Step 4: 통과 확인** — `$JS_TEST`
- [ ] **Step 5: Commit** — `git commit -m "feat(admin): 전환 취소 버튼 (TM-03 취소)"`

---

### Task 10: 시험 → 정상 ②의 시험 건 [중단] 버튼 (빼는 순서 4번, 빼면 `tools/abort_trip.py`)

**Files:**
- Create: `pc/service_bridge/service_bridge/web/static/test/abort_confirm_cases.json`(`{"statement": …, "stages": [[값, 글], …]}`)
- Modify: `static/common/words.js`, `static/admin/{state.js,app.js}`
- Test: `static/test/admin.test.js`, `pc/service_bridge/test/test_abort_trip.py`(사례 파일과 `tools/abort_trip.py`의 `STATEMENT` · `STAGES`가 같음)

**Interfaces:**
- Consumes: `POST /api/admin/commands/abort_trip`(있음), `switchView(s).rows`
- Produces:
  - `words.js`: `ABORT_STATEMENT = "팔 멈춤 · 작업 구역 빔 확인"`, `ABORT_STAGES`(`abort_trip.py:24-33`와 같은 여덟 줄), 확인 문장 "팔이 멈추고 작업 구역이 빈 것을 눈으로 확인함", 앞 안내 "담은 것 n개는 출고, 0개면 취소", 거절 문구 `FORCE_NOT_HELD` · `FORCE_UNKNOWN_ORDER` → "지금은 중단할 수 없는 상태입니다. 실행 안내의 손 정리를 따르세요".
  - `state.js`: `abortRowsVisible(s)`(DEV이고 `switch.from === "TEST"` · `phase === "WAITING"`일 때만), `abortPayload(form, s)` → `{account_id, trip_id, via: "button", confirm: {method: "button", stage, note, arm, statement: ABORT_STATEMENT}}` 또는 `{error}`(확인 안 함 · 단계 없음 · 사유 5글자 미만). `arm`은 그 운반 건과 이어진 팔 이름을 쉼표로(`robots`의 `trip_id`로 찾음, `abort_trip.py:99-101`과 같음).

- [ ] **Step 1: 실패하는 시험** — `abortRowsVisible` 방향 · 단계 · 역할, `abortPayload` 칸 이름이 `abort_trip.py` confirm과 같은 다섯(`method` · `stage` · `note` · `arm` · `statement`), 4글자 사유 오류, 사례 파일과 `ABORT_STAGES` 같음; Python 쪽 `test_abort_confirm_cases_match_tool`.
- [ ] **Step 2: 실패 확인** — `$JS_TEST`; `$BRIDGE_TEST pc/service_bridge/test/test_abort_trip.py`
- [ ] **Step 3: 구현** — 막는 건 줄마다 [중단], 확인 창, 결과는 기존 관리 명령 결과 표시를 씀.
- [ ] **Step 4: 통과 확인** — 같은 두 명령
- [ ] **Step 5: Commit** — `git commit -m "feat(admin): 시험에서 돌아올 때 남은 시험 건 중단 버튼 (TM-03 중단)"`

---

### Task 11: TM-07 시험 DB 준비 — 복제 도구 · `T` 접두 시험 주문 · 실행 안내

**Files:**
- Create: `pc/service_bridge/service_bridge/tools/clone_test_db.py`, `.../tools/prepare_test_orders.py`, `docs/시험_모드_실행_안내.md`
- Modify: `.../core/intake.py:73` · `:188-205`(접두 인자), `pc/service_bridge/README.md:25-37`, `docs/개발_규칙.md:143-145`, `design/db/DB_접속_안내.md`, `design/db/README.md`(검토 훅 대상), `tools/db/setup_db_secrets.sh:75-83`(`[ifp_mode_test]` 서비스 줄), `tools/run/tmuxp_1cha_*.yaml`(머리 주석), `CLAUDE.md` · `AGENTS.md`(안내 표 한 줄, 두 파일 같이)
- Test: `pc/service_bridge/test/test_clone_test_db.py`(새), `test_intake.py`

**Interfaces:**
- Produces:
  - `place_order(conn, req, idem_key, *, prefix: str = "O") -> PlaceOk | PlaceError`, `_insert_order(conn, req, idem_key, prefix)` — 번호 꼴 `{prefix}-YYYYMMDD-NNNN`, 번호 세기도 접두별.
  - `clone_test_db.py` (`python -m service_bridge.tools.clone_test_db`, 원본 `IPONIC_DB_DSN`, 대상 `IPONIC_DB_DSN_TEST`):

```python
PG_EXEC_ENV = "IPONIC_PG_EXEC"            # 기본 "docker exec -i db-pg-1" ("결정 기록" 3)
def refuse_same_db(src_dsn: str, dst_dsn: str) -> None      # same_database면 SystemExit
def refuse_open_close(src_dsn: str) -> None                 # stock_close IN_PROGRESS면 SystemExit
def dump_restore(src_dsn: str, dst_dsn: str, pg_exec: list[str]) -> None
    # 관리 DB(postgres)로 DROP DATABASE "<대상>" WITH (FORCE) → CREATE DATABASE "<대상>" TEMPLATE template0
    # → pg_exec + [pg_dump, -U, postgres, -Fc, <원본>] | pg_exec + [pg_restore, -U, postgres, -d, <대상>, --exit-on-error, --single-transaction]
def cleanup(conn) -> dict                 # 한 트랜잭션: {"trips", "orders", "dispatch", "alerts"} 건수
def main(args=None) -> int                # 출력: 복제 시각, 정리 건수, DEV 계정 수(0이면 경고 줄). 실패는 0이 아닌 종료 코드
```

  - `cleanup`: 끝 상태가 아닌 운반 건을 `CANCELLED`로 + 건마다 `status_history`(`OPERATOR_ABORT`, actor `SYSTEM`), 주문은 `order_sync.recompute_order_summary`로 다시 셈, `DELETE FROM trip_dispatch`, `alert` `OPEN` → `RESOLVED` · `resolved_at = now()`, `run_state FOR UPDATE` 뒤 `write_run_mode(conn, "PAUSE", None, "clone_test_db")`. 재고 · 원장은 건드리지 않는다. 대상 이름은 `setup_db.require_test_db`로 다시 확인한다(지우는 명령).
  - C-14 권한: 이 브랜치에 C-14가 없으므로 이번에는 하지 않고, 머리 주석에 "C-14 뒤 시험 서비스 계정 GRANT를 대상 DB에 다시 적용"을 적는다.
  - `prepare_test_orders.py` (`python -m service_bridge.tools.prepare_test_orders --account N --items 3:2,5:1 [--count K]`, DSN `IPONIC_DB_DSN_TEST`): `place_order(…, prefix="T")`를 K번, 주문 · 운반 건 번호 출력, 끝에 `write_run_mode(…, "PAUSE", …, "prepare_test_orders")`.
  - `docs/시험_모드_실행_안내.md`(한 문서, 설계 3-5 "실행 안내" 여덟 줄 그대로): 운영 DB에 DEV 한 줄(처음 한 번, `python -c` SQL), 시험 전마다 복제 → 시험 주문 → 정지 확인, 브리지를 두 묶음으로 켜기, Q-29 `LATE_REPORT` · `HELD(ESTOP)` · 되살린 보류 손 정리 SQL, 다시 켜기와 `missing=` 값별 할 일 표(central · 목록 · 로봇 이름 · 배정 문), 다시 켠 뒤 · 취소 뒤 [작업 시작] 전 확인 목록, 정상 복귀 확인 목록(C-13b 없으면 실사 한 번), 비상 메모(`ros2 service call /fleet/force_input`), 대안(예행만 `setup_db` + 같은 계정 SQL).

- [ ] **Step 1: 실패하는 시험**

```python
# test_intake.py
def test_test_orders_use_t_prefix_and_never_collide(conn, seeded)  # (A2 뒷부분) O-오늘-0001이 있는 DB에 prefix="T" → T-오늘-0001, 운반 건 T-오늘-0001-1; 다음 O 주문은 O-오늘-0002
# test_clone_test_db.py (시험 틀 t_ DB만, 운영 이름 쓰지 않음)
def test_refuse_same_db(test_db)                    # 같은 DB → SystemExit, 아무것도 지우지 않음
def test_refuse_open_close(test_db, test_db2)       # 원본에 IN_PROGRESS 마감 → SystemExit
def test_cleanup_result(conn, seeded)               # RECEIVED · ASSIGNED · HELD · TRANSPORTING 건, trip_dispatch, OPEN 알림, run_state RUN을 만든 뒤 → 끝 상태 아닌 운반 건 0, 넘기기 대기 0, 열린 알림 0, run_state PAUSE, 재고 그대로, 이력 사유 OPERATOR_ABORT
@pytest.mark.skipif(shutil.which("docker") is None, reason="docker 없음")
def test_dump_restore_copies_accounts_and_stock(test_db, test_db2)  # 원본 DEV 한 줄 · 재고 → 대상에 같음
```

- [ ] **Step 2: 실패 확인** — Run: `$BRIDGE_TEST pc/service_bridge/test/test_clone_test_db.py pc/service_bridge/test/test_intake.py`
- [ ] **Step 3: 구현** (도구 둘, 접두 인자)
- [ ] **Step 4: 통과 확인** — `$BRIDGE_TEST` → 모두 PASS
- [ ] **Step 5: 손 확인.** 판단 A의 `ifp_tma_test`를 원본, `ifp_tmb_test`를 대상으로 `IPONIC_DB_DSN=… IPONIC_DB_DSN_TEST=… timeout 120 python -m service_bridge.tools.clone_test_db` → 0, 출력 건수. 그다음 `prepare_test_orders` → `T-` 번호 출력.
- [ ] **Step 6: 실행 안내 · 접속 문서를 쓴다.** README 표에 두 도구 줄과 `IPONIC_DB_DSN_TEST`, 개발 규칙 `:143-145`, DB 접속 안내에 `ifp_mode_test`, `setup_db_secrets.sh`에 `add_section ifp_mode_test ifp_mode_test`, tmuxp 주석, `CLAUDE.md` · `AGENTS.md`에 "시험 모드 실행 · 시험 DB 준비 → `docs/시험_모드_실행_안내.md`".
- [ ] **Step 7: Commit**

```bash
git add pc/service_bridge docs/시험_모드_실행_안내.md docs/개발_규칙.md design/db/DB_접속_안내.md design/db/README.md tools/db/setup_db_secrets.sh tools/run CLAUDE.md AGENTS.md
git commit -m "feat(bridge): 시험 DB 복제 · 정리 도구와 T 접두 시험 주문 준비, 시험 모드 실행 안내 (TM-07)"
```

---

### Task 12: TM-13 서버 — `TEST_COMMANDS` · 보내기 · `robots` 칸

**Files:**
- Create: `pc/service_bridge/service_bridge/web/static/test/force_keys_cases.json`(명세 4장 키 표)
- Modify: `.../core/admin_commands.py`, `.../ros/convert.py:101-111` · `:128-134`, `.../ros/command_sender.py:74-76` · `:221-223`, `.../web/app.py`(시험 경로 둘)
- Test: `test_admin_commands.py`, `test_convert.py`, `test_command_sender.py`, `test_web.py`

**Interfaces:**
- Produces (`core/admin_commands.py`):

```python
ALL_ROBOTS = PODES | ARMS
FORCE_ACTIONS = {"CONDITION": "FORCE_CONDITION", "STATE": "FORCE_STATE", "CLEAR": "FORCE_CLEAR"}
FORCE_KEYS: dict[str, dict[tuple[str, str], str]]   # 로봇 이름 → {(kind, key): 값 규칙 "int>=1" | "any" | "one_of:a,b,c"}, 사례 파일과 같음
TEST_COMMANDS: dict[str, CommandSpec] = {
    "force_input": CommandSpec("ForceInput", "robot_id", ("FORCE_CONDITION", "FORCE_STATE", "FORCE_CLEAR"), targets=ALL_ROBOTS),
    "charge_end": CommandSpec("RobotCommand", "robot_id", ("CHARGE_END",), targets=PODES),
}
ALL_COMMANDS = {**COMMANDS, **TEST_COMMANDS}
def check_force(robot_id: str, kind: str, key: str, value: str) -> PlaceError | None   # 표 밖 → 400 BAD_REQUEST {robot_id, kind, key}; CLEAR는 key "" 또는 표의 키
```

  - `AdminCommandIn`에 `force: dict | None = None`(`{kind, key, value}`, `payload["force"]`에 저장), `SendItem`에 `force: dict`(payload에서 다시 읽음), `action_of(command, mark_missing, force=None)`은 `force_input`이면 `FORCE_ACTIONS[force["kind"]]`. `_replay_or_conflict`는 `force`도 비교. `_COMMAND_OF_ACTION` · `_view_of` · `read_command` · `pending_sends`는 `ALL_COMMANDS`를 읽는다. `post_admin_command`(`web/app.py`)는 지금처럼 `COMMANDS`만.
  - `convert.command_request(srv, request_id, target, mark_missing=None, basket="", force=None)` — `"ForceInput"`이면 `ForceInput.Request(request_id, robot_id=target, kind, key, value)`. `convert.robots`에 `"mode": r.mode, "forced": list(r.forced)`.
  - `CommandSender.start`는 `ALL_COMMANDS`로 클라이언트를 만든다(contract 키 `force_input` · `charge_end`, `contract.yaml:140` · `:142`). 보낼 때 `item.force`를 넘긴다.
  - `POST /api/admin/test/force` (`_ForceBody{account_id, robot_id, kind, key: str = "", value: str = ""}`, 엄격 · 모르는 칸 거절), `POST /api/admin/test/charge_end` (`_RobotBody{account_id, robot_id}`): 정상 모드 404 → 키 400 → 계정 404 · 403 `NOT_ADMIN` → DEV 아님 403 `NOT_DEV` → 전환 중 409 `MODE_SWITCHING` → `check_force` → `place_command` → 새 줄이면 `wake_commands()` → 202 `res.body()`.

- [ ] **Step 1: 실패하는 시험**

```python
# test_admin_commands.py
def test_force_keys_match_cases_file()               # FORCE_KEYS == force_keys_cases.json
def test_check_force_rejects_outside_table()         # nav_fail 0 · "x", hide_kind "cola", arm_ship ERROR, pode1 PAUSED → 400; CLEAR "" 받음
def test_force_command_round_trip(conn, seeded)      # 종류마다: place_command → admin_action FORCE_* payload.force → pending_sends의 SendItem.force 같은 값 → read_command(request_id) 같은 대상
def test_force_replay_compares_force(conn, seeded)   # 같은 키 다른 value → 409 IDEMPOTENCY_CONFLICT
# test_convert.py
def test_force_input_request_and_robot_mode_forced()
# test_command_sender.py
def test_force_input_sent_with_same_values(...)      # 가짜 /fleet/force_input 서버가 받은 kind · key · value == 접수 값, ReportCommand 뒤 GET 결과
# test_web.py
def test_test_api_gates(client, client_test_mode, client2, ...)  # NORMAL 404, ADMIN 403 NOT_DEV, 전환 중 409 MODE_SWITCHING, 표 밖 400, 202 모양
def test_general_command_path_refuses_test_names(client_test_mode, ...)  # POST /api/admin/commands/force_input · charge_end → 404 UNKNOWN_COMMAND
```

- [ ] **Step 2: 실패 확인** — `$BRIDGE_TEST pc/service_bridge/test/test_admin_commands.py pc/service_bridge/test/test_convert.py pc/service_bridge/test/test_command_sender.py pc/service_bridge/test/test_web.py`
- [ ] **Step 3: 구현.** `nav_fail` 줄은 사례 파일 · 표에서 따로 한 줄로 둔다(일정이 넘치면 가장 먼저 뺌).
- [ ] **Step 4: 통과 확인** — `$BRIDGE_TEST` → 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): 시험 명령 표(강제 입력 · 충전 끝내기)와 시험 API, 로봇 줄 mode · forced (TM-13)"`

---

### Task 13: TM-13 시험 화면 (줄이지 않음)

**Files:**
- Modify: `static/common/{live.js,demo.js,words.js}`(새 `postTest(path, body, key)`), `static/admin/{state.js,app.js,index.html,style.css}`
- Test: `static/test/admin.test.js`

**Interfaces:**
- Consumes: Task 12 API, `force_keys_cases.json`, `s.role`(Task 8)
- Produces:
  - `words.js`: `FORCE_KEYS`(사례 파일과 같은 표), 키 화면 말 `FORCE_KEY_TEXT = {nav_fail: "이동 실패 {n}회", ERROR: "고장", PAUSED: "일시 정지", hide_kind: "상품 숨기기", swap_fail: "교환 실패"}`, 버튼 네 개 `["조건 넣기", "상태 넣기", "강제 해제", "충전 끝내기"]`, 거절 말 `NOT_TEST_MODE` "로봇이 아직 시험 모드로 바뀌지 않았습니다", `ROBOT_REJECTED` "로봇이 거절했습니다: {사유}".
  - `state.js`: `testMenuVisible(s)`(`s.mode === "TEST"` · `s.role === "DEV"` · 전환 없음), `testRows(s)` → 로봇 여섯 줄 `[{robotId, modeText, stateText, forcedTexts, choices:[{kind, key, rule}]}]`(`pode1` ~ `pode3`, `arm_left`, `arm_right`, `arm_ship`), `forceConfirm(row, kind, key, value)` → `{target, nowText, nextText}` 또는 `{error}`(규칙 밖), `forcePayload(…)`, `chargeEndPayload(…)`.
  - 화면: "시험" 메뉴(조건 맞을 때만), 로봇 줄 표, 버튼 네 개, 확인 창(대상 · 지금 값 → 바꿀 값), 결과는 기존 관리 명령 결과 표시(`commandView`).

- [ ] **Step 1: 실패하는 시험** — `testMenuVisible` 조합, `testRows` 여섯 줄 · `forced` 글, 사례 파일과 `FORCE_KEYS` 같음, `forceConfirm` 규칙 밖 오류(`nav_fail` 0), `forcePayload` 칸, 거절 말 둘, 화면 글에 내부 이름 없음.
- [ ] **Step 2: 실패 확인** — `$JS_TEST`
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — `$JS_TEST`
- [ ] **Step 5: 손 확인** — 판단 A 구성으로 TEST에 들어간 뒤 `?account=900`에서 Pode `ERROR` → 로봇 줄 `forced`에 보임 → [강제 해제] → 빔.
- [ ] **Step 6: Commit** — `git commit -m "feat(admin): 시험 화면 — 로봇 여섯 줄, 강제 입력 · 해제 · 충전 끝내기 (TM-13)"`

---

### Task 14: 낡은 문장 고치기와 마무리 확인

**Files:** (검토 훅 대상)
- Modify: `docs/설계/주문_흐름_1차_인터페이스.md` F-15, `docs/superpowers/specs/2026-11-18-order-db-design.md` 5절(`:592` · `:601` 근처), `docs/superpowers/specs/2026-12-15-sprint7-closing-design.md` 3장 끝 · 7장 한계 6, `docs/superpowers/specs/2026-12-15-sprint7-estop-design.md` 8-2 · ES-09 줄(이 작업 트리에 있으면, 없으면 사용자에게 알림), `docs/주행_관제_재시작_복구_안내.md` 9장 · `docs/주행_관제_재시작_복구_AI_작업기록.md` 짝, 설계안 판 기록(구현 반영 한 줄)

- [ ] **Step 1: 설계 7장 표의 문서별 고칠 곳을 고친다.** 문장만 바꾸고 새 결정을 넣지 않는다.
- [ ] **Step 2: 전체 시험** — `$CENTRAL_TEST`; `$BRIDGE_TEST`; `$JS_TEST`; contract 검사; `timeout 3000 bash tools/ci/run_ros_local.sh central service_bridge`(통과 줄). ruff가 가상환경에 있으면 `ruff check pc/central pc/service_bridge`.
- [ ] **Step 3: 설계 5장 시험 목록과 대조한다.** central 다섯(Task 2), 단계 · 같은 키(Task 5 · 7), 상호 배타(Task 5), 완료 판정 · 60초(Task 6), ④ 실패(Task 6), 취소 · 경합(Task 5), A2(Task 6 · 11), 같은 DB(Task 3 · 11), 복제 정리(Task 11), 묶음 고정 · WS 끊기(Task 4), TM-13(Task 12 · 13), [중단](Task 10). S7(central 20번 왕복)은 판단 B 스크립트, S8은 여유 있을 때 — 못 했으면 "미검증"으로 적는다.
- [ ] **Step 4: Commit** — `git commit -m "docs: 시험 모드 전환 구현에 맞춰 낡은 문장 고침 (C-15)"`
- [ ] **Step 5: 이 계획 밖으로 남기는 것을 사용자에게 알린다.** 로드맵 1-1 · 1-4 · 2장 끝 · 4-1 · 4-3, 시험 모드 남은 항목 문서, 담당자 요청 문서 3판(F-50 · F-51 · H-16 · S-7), 관리자 스토리보드 8번 탭(마감 v1.6과 같은 판), 기능 목록 COM-06(Google 시트).

---

## 일정과 판단 (설계 9장)

| 때 | Task |
|---|---|
| 12-16 오후 | 1 · 2 · 3 · 4 · 5 · 6 · 7 |
| **판단 A 12-16 21:00** | 위 "판단 A 확인" |
| 12-17 오전 | 8 · 9 · 10(9장 5), 11(9장 6, 늦으면 예행만 `setup_db` + 계정 SQL, 복제 도구는 12-18 전까지), 12 · 13(9장 7) |
| **판단 B 12-17 13:00** | S7 + 웹 왕복 + TM-13 화면. 늦으면 아래 빼는 순서 |
| 12-17 오후 | 예행(4-3 1 → 2 → 3 → 4, 비상정지 5 · 6은 뒤), Task 14 |
| 판단 C · 12-18 | C-13b 여부, 결함 수정만 |

**일정이 넘치면 먼저 빼는 순서(9장):** ① `nav_fail` 키(Task 12 · 13의 한 줄) → ② 확인 창 문구 다듬기(Task 8의 단계 글) → ③ 막는 건 사유 문구(Task 8 `switchView`의 `reasonText`, 코드 그대로 보임) → ④ 시험 건 [중단] 버튼(Task 10, `tools/abort_trip.py`로 대신) → ⑤ [전환 취소] 버튼(Task 9, curl로 대신) → ⑥ 역할별 숨김(Task 8 Step 5, 버튼은 보이고 서버가 403).
**마지막까지 남기는 것:** 웹 전환 버튼, 시험 모드 띠, 60초 빠진 쪽 표시, 전환 중 [작업 시작] 거절, TM-13 화면(Task 7 · 8 · 13).

---

## 설계안과 다른 사실 (코드 확인 12-16, 계획은 코드 사실을 따름)

1. **도구 자리.** 설계의 `tools/clone_test_db.py` · `tools/prepare_test_orders.py` · `tools/seed.py` · `tools/abort_trip.py`는 저장소 뿌리 `tools/`가 아니라 `pc/service_bridge/service_bridge/tools/`이다(`python -m service_bridge.tools.…`).
2. **이 PC에 `pg_dump` · `psql`이 없다.** DB는 컨테이너 `db-pg-1`(postgres:16)이고 백업 안내도 `docker exec db-pg-1 pg_dump`를 쓴다(`design/db/README.md:74-83`, `tools/logdb/migrate.sh:4`). 복제 도구는 덤프를 컨테이너 안에서 돌린다("결정 기록" 3).
3. **`write_run_mode`는 지금 `request_id`를 NULL로, payload를 `{from, to, via}`(작업 모드 값)로 쓴다**(`core/run_mode.py:42-61`). 설계 3-3 (바)의 "요청 키 · `payload {via, from, to}`"를 넣으려면 인자를 더해야 하고, `from` · `to` 이름은 이미 작업 모드 값이라 운영 모드는 `switch: {from, to}`로 따로 싣는다("결정 기록" 4).
4. **설계가 가리키는 문서 몇이 이 브랜치에 없다.** 담당자 요청 문서(Phony `swap_fail` 단계 표 등, `reports/스프린트_7회차/개발요청_*_7회차_2026-12-15_*.md`)와 비상정지 설계(`docs/superpowers/specs/2026-12-15-sprint7-estop-design.md`)는 본 checkout의 미추적 파일이다. Task 1 키 표의 `swap_fail` 값은 그 문서에서 옮겨 와야 하고, Task 14의 비상정지 설계 고침은 그 파일이 들어오는 브랜치에서 한다.
5. **`bridge_session`은 `node`마다 한 줄이고 Hello는 `node = 'fleet'`만 받는다**(`core/hello.py:16`, `order_db.sql:192-197`). "두 DB 값 가운데 큰 값 + 1"은 `fleet` 줄에 적용한다.
6. **`~/iponic_ws/src`는 본 checkout을 가리킨다.** `colcon build`로는 이 작업 트리 코드가 설치되지 않으므로, 판단 A · 예행 전 확인은 central · 브리지를 `PYTHONPATH`로 띄운다(`ros2 run central central`은 옛 central).
7. **`ModeSwitcher`가 넘기는 것은 BridgeNode 다섯 곳 밖에도 있다.** BridgeNode 서버 콜백 여섯 · `_central_restarted` · `_probe_db`도 `self._pool`을 쓴다(`bridge_node.py:111` · `211` · `258-319`). 모두 쥐개를 한 번 읽게 한다(Task 3).
8. **psycopg_pool은 닫은 풀을 다시 열 수 없다.** 그래서 ④는 매번 도착 묶음을 새로 열고(설계 그대로) 옛 묶음은 닫는다. 같은 방향을 두 번째로 갈 때도 새 묶음이다.

## 결정 기록 (12-16 사용자 결정. 1 · 3 · 4는 기본값 그대로, 2는 바뀜)

1. **정상 모드에서 시험 API의 404 코드 이름.** 설계는 "404"만 정함. → **사용자 결정: `UNKNOWN_COMMAND`**(없는 관리 명령과 같음). Task 1 · 12.
2. **시험 DSN이 있는데 켤 때 DB에 붙지 못하면.** → **사용자 결정(12-16): 켜고 전환 때 검사.** 정상 운영은 시험 DB와 상관없이 켜짐(WARN만). 전환 시작(①, 잠금 밖) 때 붙어서 같은 DB 검사: 못 붙으면 409 `SWITCH_UNAVAILABLE{TEST_DB_UNREACHABLE}`, 같으면 `{SAME_DB}`. 켤 때 붙었고 같은 DB면 켜지 않음(8장 9)은 그대로. ④의 같은 DB 검사도 그대로. Task 1(명세 reason 값) · 3 · 5 · 7.
3. **복제 도구의 덤프 실행 길.** → **사용자 결정: 컨테이너 안에서.** `IPONIC_PG_EXEC`(기본 `docker exec -i db-pg-1`) 뒤에 `pg_dump` · `pg_restore`. 다른 PC의 컨테이너 이름이 다르면 이 변수로 바꾼다. 다른 안: PC마다 postgresql-client-16 설치. Task 11.
4. **전환 기록 payload 모양.** → **사용자 결정: `switch` 칸 따로.** `{from: <작업 모드 전>, to: "PAUSE", via: "mode_switch", switch: {from: <운영 모드>, to: <운영 모드>}}`. Task 5 · 6.
