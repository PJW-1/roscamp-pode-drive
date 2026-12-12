# 스프린트 6 C-04 (H-6 재배정 대기 · HELD 사유 검사 · U-02 전환) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 관리자 버튼 0개는 재배정 대기로, 개발자 강제 종료(`abort_trip`)만 취소로 끝내고, 브리지가 HELD에서 나가는 보고를 사유 · 로봇 조건으로 검사하게 한다.

**Architecture:** 브리지 `transitions.py`에 판정 함수 `rejection` 하나를 두고 `reports.py`와 대역이 함께 부른다. 주문 코어(`orchestrator.py`)는 재배정 대기 목록을 새로 두고, 그 목록을 배정 후보에서 뺀다. `abort_trip` 명령은 브리지 `COMMANDS` · DB CHECK · 개발자 스크립트를 거쳐 fleet의 이미 열린 `/fleet/abort_trip` 서비스로 간다.

**Tech Stack:** Python 3.12, pytest, PostgreSQL 16(psycopg 3), ROS 2 Jazzy(rclpy), 브라우저 JS 시험(headless chromium)

**Spec:** `docs/superpowers/specs/2026-12-08-sprint6-c04-held-reassign-design.md` (승인 2026-12-08, 커밋 `ac9787c`). 계획과 설계가 다르면 설계가 맞습니다.

## Global Constraints

- 문서 · 주석 · 시험 이름 설명은 한국어. 기존 문체(짧은 문장)를 따른다.
- `.srv` · `.msg` · `contract.yaml`은 바꾸지 않는다(contract 1.7 그대로).
- 재배정 대기 = 운반 건 `FILLING_PAUSE` + `robot_id` 빈 값. 새 사유 코드를 만들지 않는다. 관리자 0개의 재배정 대기 보고 사유는 `ARM_FAULT`.
- 재배정 대기 보고의 `placed`는 담은 수 그대로(0), `missing`은 빈 dict(`qty_missing`은 [보충 불가] 때만, U-13).
- `abort_trip` 끝 보고 사유는 담은 수와 상관없이 `OPERATOR_ABORT`(0개 CANCELED, 1개 이상 PARTIAL).
- `force_partial` 1개 이상은 지금처럼 `FORCED_PARTIAL`.
- `/fleet/force_ship`의 담는 중 0개는 거절 `FORCE_NOT_HELD`(값 `"ORDER_STATE"`), 보류 · 로봇 연결은 그대로.
- 브리지 판정: `rejection(prev: str, new: str, reason: str, robot_id: str) -> str`, 허용 `""`, 거절 `"NOT_ALLOWED"`. 거절은 지금처럼 `ReportOut(True, "LATE_REPORT", "NOT_ALLOWED")` + `LATE_REPORT` 알림(IR-24 그대로).
- 커밋 순서(로드맵 2-2 U-02 전환 순서): 브리지 · DB · 스크립트(Task 1 · 2)가 주문 코어(Task 3)보다 먼저. 한 PR.
- 배포 순서: DB → 브리지(스크립트 포함) → fleet.
- 커밋은 컨트롤러가 한다. 커밋 전 훅(`.claude/hooks/precommit-review.sh`)이 decision-scout(설계 문서 · fleet 코드) · spec-reviewer(인터페이스 문서)를 요구하면 돌리고 `--mark` 뒤 커밋한다. 구현자는 고침 · 시험까지만 한다.
- 박정욱 님 파일(`pc/fleet_manager/**`)은 시험 기대값 한 곳만 고칠 수 있고, 고치면 리뷰 요청 목록에 올린다.
- DB 비밀번호 파일(`~/.pgpass`, `design/db/secrets/`)은 열지 않는다. 브리지 DB 시험은 `IFP_PG_DSN`이 있을 때만 돈다. 없으면 돌리지 않았다고 보고한다.
- ROS 시험: `ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. 빌드 작업 공간 `/tmp/claude-1000/s/559069494768/scratchpad/p0_ws`(`src/repo` → 이 worktree). `python3`를 쓴다.

## Review Focus

1. 재배정 대기 주문이 central 주문판에 남은 채 다음 `on_order_board` · `step`이 와도 어느 Pode에도 묶이지 않아야 한다(R-2). → Task 3 `test_parked_order_is_not_bound_again_while_still_on_the_board`.
2. central이 주문판에서 그 주문을 뺀 뒤(다른 경로로 끝남) 재배정 대기 목록에 유령으로 남지 않아야 한다. → Task 3 `test_parked_order_is_dropped_when_it_leaves_the_board`.
3. `abort_trip`을 같은 건에 두 번 보내면 두 번째는 거절되고 출력이 없어야 한다(끝 보고 두 번 금지). → Task 3 `test_second_abort_trip_on_a_parked_order_is_refused`.
4. 브리지는 정상 보고를 거절하면 안 된다: 앱 `OPERATOR_ABORT` 취소(FILLING → CANCELLED), 결품 0개(`NOTHING_TO_FILL`, FILLING → CANCELLED), 재시작 보류 뒤 이어서 진행(HELD → ASSIGNED · FILLING · TRANSPORTING). → Task 1 `test_rejection_keeps_normal_reports`.
5. `abort_trip.py`가 fleet 받음 뒤 DB가 끝으로 바뀌지 않으면 성공(0)으로 끝내면 안 된다. → Task 2 `test_accepted_without_db_end_is_unknown`.

---

### Task 1: 브리지 판정 함수 · 보고 반영 · 대역

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/transitions.py` (전이 표 `HELD`, 주석 33행, 새 함수)
- Modify: `pc/service_bridge/service_bridge/core/reports.py` (5단계 75행, 같은 상태 갈래 ~93행)
- Modify: `pc/service_bridge/service_bridge/tools/board_trips_stub.py` (`rejection_note` 65행, `_on_report_trip` 159행)
- Test: `pc/service_bridge/test/test_transitions.py`, `pc/service_bridge/test/test_reports.py`, `pc/service_bridge/test/test_board_trips_stub.py`

**Interfaces:**
- Produces: `rejection(prev: str, new: str, reason: str, robot_id: str) -> str` in `service_bridge.core.transitions`. `rejection_note(prev: str, new: str, reason: str, robot_id: str, trip_id: str) -> str` in `board_trips_stub`.

- [ ] **Step 1: 판정 시험을 쓴다** (`test_transitions.py`)
  - `ALLOWED["HELD"]`에 `"FILLING_PAUSE"`를 더한다(`test_transition_table`이 새 표를 지킴).
  - 새 시험:

```python
from service_bridge.core.transitions import rejection

@pytest.mark.parametrize("reason, ok", [("OPERATOR_ABORT", True), ("", False), ("NOTHING_TO_FILL", False)])
def test_rejection_held_to_cancelled_needs_operator_abort(reason, ok):
    assert rejection("HELD", "CANCELLED", reason, "") == ("" if ok else "NOT_ALLOWED")

@pytest.mark.parametrize("robot, ok", [("", True), ("pode1", False)])
def test_rejection_held_to_filling_pause_needs_no_robot(robot, ok):
    assert rejection("HELD", "FILLING_PAUSE", "ARM_FAULT", robot) == ("" if ok else "NOT_ALLOWED")

@pytest.mark.parametrize("prev, new, reason, robot", [
    ("FILLING", "CANCELLED", "OPERATOR_ABORT", "pode1"),
    ("FILLING", "CANCELLED", "NOTHING_TO_FILL", "pode1"),
    ("FILLING", "FILLING_PAUSE", "ARM_FAULT", ""),
    ("FILLING_PAUSE", "FILLING_PAUSE", "RECOGNITION_ERROR", ""),
    ("HELD", "ASSIGNED", "", "pode1"), ("HELD", "FILLING", "", "pode1"),
    ("HELD", "TRANSPORTING", "", "pode1"), ("HELD", "PARTIAL", "OPERATOR_ABORT", "pode1"),
])
def test_rejection_keeps_normal_reports(prev, new, reason, robot):
    assert rejection(prev, new, reason, robot) == ""

def test_rejection_follows_the_table_first():
    assert rejection("SHIPPED", "FILLING", "", "pode1") == "NOT_ALLOWED"
```

- [ ] **Step 2: 돌려 실패를 본다**
  Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_transitions.py -q`
  Expected: FAIL (`ImportError: cannot import name 'rejection'`)

- [ ] **Step 3: `transitions.py`를 고친다**
  - `HELD` 표에 `"FILLING_PAUSE"`. 33행 주석을 "HELD → CANCELLED는 개발자 강제 종료(`OPERATOR_ABORT`)만, HELD → FILLING_PAUSE는 로봇을 비운 재배정 대기만(U-02 · U-03, 2026-12-08). 조건은 `rejection`"으로.
  - `rejection`: 규칙 순서는 설계 4-2(표 → HELD→CANCELLED 사유 → HELD→FILLING_PAUSE 로봇).

- [ ] **Step 4: 통과를 본다** — 같은 명령, Expected: PASS

- [ ] **Step 5: 보고 반영 시험을 쓴다** (`test_reports.py`, DB 필요)

```python
def test_held_to_filling_pause_without_robot_clears_the_robot(pool, conn, seeded):
    t = trip_of(seeded, conn, {"mentos": 1}); rep = rep_for(t)
    apply_report(pool, rep(1, "FILLING"), D()); apply_report(pool, rep(2, "HELD", reason="ARM_FAULT"), D())
    assert apply_report(pool, rep(3, "FILLING_PAUSE", reason="ARM_FAULT", robot_id=""), D()) == ReportOut(True, "APPLIED")
    assert conn.execute("select status, robot_id from trip where trip_id=%s", (t,)).fetchone() == ("FILLING_PAUSE", None)

def test_held_to_filling_pause_with_a_robot_is_late_report(pool, conn, seeded):
    # 같은 준비 뒤 rep(3, "FILLING_PAUSE", robot_id="pode1") == ReportOut(True, "LATE_REPORT", "NOT_ALLOWED"), 상태 HELD 그대로

def test_held_to_cancelled_without_operator_abort_is_late_report_with_alert(pool, conn, seeded):
    # HELD 뒤 rep(3, "CANCELLED", reason="NOTHING_TO_FILL") == ReportOut(True, "LATE_REPORT", "NOT_ALLOWED")
    # 상태 HELD 그대로, alert code 'LATE_REPORT' 1건 (설계 9장 P1-1 알아내는 장치)

def test_filling_to_filling_pause_without_robot_clears_the_robot(pool, conn, seeded):
    # 팔 상태 모름 길: FILLING 뒤 rep(2, "FILLING_PAUSE", reason="ARM_FAULT", robot_id="") → APPLIED, robot_id None

def test_same_filling_pause_without_robot_clears_the_robot_without_history(pool, conn, seeded):
    # FILLING 뒤 rep(2, "FILLING_PAUSE", reason="RECOGNITION_ERROR") (robot pode1) → rep(3, 같은 상태, robot_id="")
    # → APPLIED, robot_id None, status_history 수는 rep(3) 전과 같음

def test_same_status_other_than_filling_pause_keeps_the_robot(pool, conn, seeded):
    # FILLING 뒤 rep(2, "FILLING", robot_id="") → robot_id 'pode1' 그대로

def test_fleet_restart_hold_then_operator_abort_cancel_is_applied(pool, conn, seeded):
    # HELD(FLEET_RESTART) 뒤 CANCELLED(OPERATOR_ABORT) → APPLIED
```
  기존 `test_held_trip_cancelled_by_operator_abort_is_applied`의 docstring을 "개발자 강제 종료(`abort_trip`)의 보류 · 0개 → 취소(U-02)"로 고친다.

- [ ] **Step 6: 돌려 실패를 본다**
  Run: `IFP_PG_DSN=... ~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_reports.py -q` (`IFP_PG_DSN`이 없으면 이 단계와 Step 8은 "돌리지 않음"으로 보고)
  Expected: 새 시험 FAIL

- [ ] **Step 7: `reports.py`를 고친다**
  - 5단계: `if (why := rejection(cur, rep.status, rep.reason, rep.robot_id)): return _late(conn, rep, order_id, why)`.
  - 같은 상태 갈래: `rep.status == cur == "FILLING_PAUSE"`이고 `rep.robot_id == ""`이면 같은 UPDATE에 `robot_id = NULL`을 더한다. 이력은 쓰지 않는다. 그 밖의 같은 상태는 지금 그대로.
  - import에서 쓰지 않게 된 `is_allowed`를 뺀다.

- [ ] **Step 8: 통과를 본다** — Step 6 명령, Expected: PASS (파일 전체)

- [ ] **Step 9: 대역 시험과 고침** (`test_board_trips_stub.py`)
  - 기존 `rejection_note` 시험의 호출을 새 서명 `(prev, new, reason, robot_id, trip_id)`로 바꾼다.
  - 새 시험: `rejection_note("HELD", "CANCELLED", "", "", "T-1")`이 `"진짜 브리지는 거절"`을 담고 사유를 보여 줌(`"사유=''"` 같은 꼴, 문구는 구현자 몫), `rejection_note("HELD", "CANCELLED", "OPERATOR_ABORT", "", "T-1") == ""`, `rejection_note("HELD", "FILLING_PAUSE", "ARM_FAULT", "pode1", "T-1") != ""`.
  - `rejection_note`는 `_KNOWN` 검사 뒤 `rejection`을 부른다. `_on_report_trip`이 `request.reason` · `request.robot_id`를 넘긴다.
  Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_board_trips_stub.py pc/service_bridge/test/test_transitions.py -q` → PASS

- [ ] **Step 10: 커밋 (컨트롤러)** — `feat(bridge): HELD 사유 · 로봇 조건 판정(rejection) · 같은 상태 재배정 대기 로봇 해제 (C-04, U-03)`

### Task 2: `abort_trip` 관리 명령 · DB CHECK · 개발자 스크립트

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/admin_commands.py:21-24` (`COMMANDS`)
- Modify: `design/db/order_db_extra.sql:50-60` (`ck_admin_action_action` 주문 조치)
- Create: `design/db/migrate/2026-12-08-admin-action-abort-trip.sql` (이미 있는 DB에 CHECK만 바꿈)
- Modify: `pc/service_bridge/service_bridge/tools/abort_trip.py` (`candidates` 76행, `send` 168행, `wait_result` 179행, 설명 문구)
- Test: `pc/service_bridge/test/test_admin_commands.py`, `pc/service_bridge/test/test_abort_trip.py`, `design/db/tests/test_constraints.py`

**Interfaces:**
- Produces: 관리 명령 `abort_trip` → `CommandSpec("TripCommand", "trip_id", "ABORT_TRIP")`. `POST /api/admin/commands/abort_trip`이 열림(웹 경로는 `COMMANDS`에서 저절로).

- [ ] **Step 1: 시험을 쓴다**
  - `test_admin_commands.py`: 기존 `test_commands_and_arms_match_contract`가 `abort_trip` 키를 contract와 대조하게 된다(고칠 것 없으면 그대로). 새 시험 `test_abort_trip_is_recorded_as_abort_trip_once`(DB 필요): 같은 `Idempotency-Key`로 두 번 보내면 `admin_action` 한 줄, `action == 'ABORT_TRIP'`. 기존 `force_partial` 같은 키 시험의 준비 함수를 그대로 쓴다.
  - `design/db/tests/test_constraints.py`: `test_migration_adds_abort_trip_and_keeps_rows` — 옛 CHECK(목록에서 `ABORT_TRIP`을 뺀 것)로 바꾼 DB에 `FORCE_PARTIAL` 줄 하나를 넣고 → 마이그레이션 파일을 실행 → 그 줄이 남고 `ABORT_TRIP` 줄을 넣을 수 있음. 마이그레이션 없이 `ABORT_TRIP`을 넣으면 `CheckViolation`.
  - `test_abort_trip.py`:
    - `send` 경로 기대값(162행 근처) `"/api/admin/commands/abort_trip"`.
    - 가짜 웹 POST 기본 답의 `"command"`를 `"abort_trip"`으로.
    - `test_candidates_include_parked_trips`: 스냅샷에 `{"trip_id": "T-3", "status": "FILLING_PAUSE", "robot_id": ""}`를 더하면 후보에 들고 목록 줄에 `재배정 대기`가 보임. 로봇이 있는 `FILLING_PAUSE`는 팔이 이어지지 않았으면 후보가 아님.
    - `test_accepted_without_db_end_is_unknown`: `final_result=ACCEPTED`이고 `trip_status`가 `HELD`에 머물면(`--wait 3`) 종료 코드 3, 출력에 `DB에 반영되지 않음`과 `LATE_REPORT`.
    - `test_accepted_then_db_end_is_ok`: `ACCEPTED` + `trip_status` `HELD` 한 번 뒤 `CANCELLED` → 종료 코드 0. 기존 `test_wait_stops_on_final_result`(trip_status `PARTIAL`)도 그대로 통과.

- [ ] **Step 2: 돌려 실패를 본다**
  Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_abort_trip.py pc/service_bridge/test/test_admin_commands.py -q` (DB 시험은 `IFP_PG_DSN` 있을 때)
  Expected: 새 시험 FAIL

- [ ] **Step 3: 고친다**
  - `COMMANDS`에 `"abort_trip"`.
  - `order_db_extra.sql` 주문 조치 줄에 `'ABORT_TRIP'`(`'FORCE_PARTIAL'` 뒤).
  - 마이그레이션 파일: 한 트랜잭션에서 `ALTER TABLE admin_action DROP CONSTRAINT ck_admin_action_action, ADD CONSTRAINT ck_admin_action_action CHECK (action IN (...))`. 목록은 `order_db_extra.sql`과 글자 그대로 같게. 머리 주석에 "배포 순서 DB → 브리지 → fleet(C-04 설계 4-5), 데이터 보존".
  - `abort_trip.py`:
    - `send`는 `/api/admin/commands/abort_trip`.
    - `candidates`: `status == "FILLING_PAUSE" and not t.get("robot_id")`도 후보. `Candidate`에 표시용 칸을 더하거나 목록 줄에서 `재배정 대기`로 보여 준다(구현자 몫).
    - `wait_result`: `final == "ACCEPTED"`이면 `trip_status`가 `CANCELLED` · `PARTIAL` · `SHIPPED`일 때만 0. 아니면 한도 안에서 계속 읽고, 한도를 넘기면 3과 `"fleet은 받았으나 DB에 반영되지 않음. 알림(LATE_REPORT)을 확인하세요"` + `_hint`.
    - `argparse` 설명을 "개발자 강제 종료: 담는 중 · 보류 · 재배정 대기 운반 건을 끝냄(0개 취소, 1개 이상 일부 출고, 사유 OPERATOR_ABORT)"로.

- [ ] **Step 4: 통과를 본다**
  Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q` (DB 없으면 DB 시험 skip 수를 보고)
  Run: `python3 -m pytest design/db/tests/test_constraints.py -q` (DB 접속 방법은 `design/db/README.md` · `DB_접속_안내.md`, 비밀번호 파일은 열지 않음. 접속이 없으면 돌리지 않음으로 보고)
  Expected: PASS

- [ ] **Step 5: 커밋 (컨트롤러)** — `feat(bridge): abort_trip 관리 명령 · admin_action ABORT_TRIP · 스크립트 전환과 DB 반영 확인 (C-04, U-02)`

### Task 3: 주문 코어 재배정 대기 · `abort_trip` · `force_ship` 0개 거절

**Files:**
- Modify: `pc/fleet_core/fleet_core/orders/orchestrator.py` (`__init__` 152행 근처, `on_order_board` 183행, `on_force_ship` 417-449행, `on_trip_command` 451-503행, `_waiting_orders` 751행, 새 내부 처리)
- Test: `pc/fleet_core/test/test_orders_force_partial.py`, `pc/fleet_core/test/test_orders_force_ship_removed.py`, 새 `pc/fleet_core/test/test_orders_abort_trip.py`
- Modify (기대값만, 박정욱 님 리뷰): `pc/fleet_manager/test/test_node_admin.py:339-343`

**Interfaces:**
- Consumes: 없음(Task 1 · 2와 코드로 이어지지 않음. 순서만 먼저).
- Produces (C-03이 씀):
  - `self._parked: dict[str, _Bound]` — 재배정 대기 주문 id → 떼어 낸 주문 기록(`items` · `placed` 그대로).
  - `parked_orders(self) -> list[str]` — 재배정 대기 주문 id(넣은 순서).
  - `take_parked(self, order_id: str) -> _Bound | None` — 목록에서 꺼내 돌려줌. 없으면 None.
  - `_park(self, robot) -> None` — 재배정 대기로 보내기(내부).

- [ ] **Step 1: 관리자 0개 시험을 고친다/쓴다**
  - `test_orders_force_partial.py`:
    - `test_force_partial_on_a_hold_with_nothing_placed_cancels` → `..._parks_the_order`로 바꾸고 기대 출력:

```python
assert o.take_output() == [
    ArmResetCmd("r1"),
    ReportTripCmd("T-1", "", "FILLING_PAUSE", {}, {}, "ARM_FAULT"),
    ReleaseCmd("r1")]
assert o.order_of("r1") == "" and "T-1" not in o._holds and "T-1" not in o._final
assert o.parked_orders() == ["T-1"] and o._robots["r1"].held == "" and o._robots["r1"].stage == ""
```
    - `test_a_hold_cancelled_by_force_partial_is_not_dispatched_again` → `test_parked_order_is_not_bound_again_while_still_on_the_board`: 재배정 대기 뒤 `on_order_board("RUN", [OrderRecord("T-1", {"A": 1})])`와 `step("r1")` · `on_dispatch_result(...)` 어느 것에도 `DispatchCmd` · `ReportTripCmd(...ASSIGNED...)` · `EventOut(ORDER_BOUND)`이 없음, `o.order_of("r1") == ""`.
    - `test_force_partial_while_filling_with_the_arm_unknown_and_nothing_placed_cancels` → `..._parks_the_order`: `out == [ArmDropCmd(...), ArmResetCmd("r1"), ReportTripCmd("T-1", "", "FILLING_PAUSE", {}, {}, "ARM_FAULT"), ReleaseCmd("r1")]`.
    - `test_force_partial_on_a_parked_order_is_refused`: 재배정 대기 건에 `force_partial` → `(False, "ORDER_STATE", ...)`, 출력 없음.
    - `test_other_trip_commands_are_not_implemented`은 그대로(`resume_fill`).
    - `test_parked_order_is_dropped_when_it_leaves_the_board`: 재배정 대기 뒤 `on_order_board("RUN", [])` → `parked_orders() == []`.
  - `test_orders_force_ship_removed.py`:
    - `test_force_ship_with_nothing_placed_cancels` → `test_force_ship_with_nothing_placed_is_refused`: `o.on_force_ship("T-1") == (False, "ORDER_STATE")`, `o.take_output() == []`, `"T-1" in o._holds`, `o._robots["r1"].held == "ARM_FAULT"`(보류 그대로), `o.order_of("r1") == "T-1"`.
    - 담은 것이 있는 강제 출고 시험은 그대로 통과.

- [ ] **Step 2: `abort_trip` 시험을 쓴다** (새 `test_orders_abort_trip.py`, 도움 함수는 `test_orders_fill_ship`의 `filling` · `at_outbound` · `make`)
  - 먼저 확인: 로봇 칸이 빈 끝 보고(`ReportOrderCmd(..., robot="", CANCELED, end_reason=OPERATOR_ABORT)`)를 `pc/fleet_manager/fleet_manager/report_queue.py`(ReportTrip으로 바꿔 브리지에 보낸 뒤 central에 ReportOrder)와 central `pc/central/central/board.py` · ReportOrder 처리가 거절하지 않는지 코드로 확인합니다. 거절하면 구현하지 말고 BLOCKED로 보고합니다.

```python
def test_abort_trip_on_an_arm_fault_hold_with_nothing_placed_cancels():
    # ArmFault 뒤 on_trip_command("abort_trip", "T-1", {}) == (True, "", "")
    # 출력 == [ArmResetCmd("r1"), ReportOrderCmd("T-1", "r1", "CANCELED", {}, {"A": 1},
    #          "nothing could be placed, missing {'A': 1}", end_reason="OPERATOR_ABORT"), ReleaseCmd("r1")]
    # "T-1" in o._final, parked_orders() == []

def test_abort_trip_with_something_placed_ends_partial_operator_abort():
    # {"A": 2}, 진행 1, ArmFault → abort_trip → 출고 → 교환 끝에
    # ReportOrderCmd("T-1", "r1", "PARTIAL", {"A": 1}, {"A": 1}, "", end_reason="OPERATOR_ABORT")

def test_abort_trip_while_filling_with_the_arm_unknown_cancels_when_nothing_placed():
    # ArmStationBlocked("WORK", "arm_left state unknown") 뒤 abort_trip → ArmDropCmd, ArmResetCmd, CANCELED(OPERATOR_ABORT), ReleaseCmd

def test_abort_trip_on_a_swap_hold_ends_partial_operator_abort():
    # at_outbound → step → ArmFault("r1", "swap", ...) → abort_trip → [ArmResetCmd("r1")] → step → 교환 → PARTIAL end_reason="OPERATOR_ABORT"

def test_abort_trip_on_a_parked_order_cancels_without_robot_commands():
    # force_partial 0개로 재배정 대기 → take_output → abort_trip == (True, "", "")
    # 출력 == [ReportOrderCmd("T-1", "", "CANCELED", {}, {"A": 1}, <detail>, end_reason="OPERATOR_ABORT")]
    #   (missing은 items - placed. detail 문구는 _finish_fill과 같은 꼴)
    # ArmResetCmd · ReleaseCmd 없음, parked_orders() == [], "T-1" in o._final

def test_second_abort_trip_on_a_parked_order_is_refused():
    # 주문판에 그 주문이 남은 채 다시 abort_trip → (False, "ORDER_STATE", ...), 출력 없음

@pytest.mark.parametrize("setup", ["unknown", "waiting", "transporting"])
def test_abort_trip_refuses_like_force_partial(setup):
    # force_partial의 같은 경우 시험(test_force_partial_on_unknown_or_waiting_orders ·
    # test_force_partial_on_a_transporting_order_is_refused)과 같은 (ok, code)

def test_app_operator_abort_result_still_cancels():
    # 앱 결과 ArmFillResult(..., success=False, reason="OPERATOR_ABORT", placed 0) 경로가 지금처럼 CANCELED(OPERATOR_ABORT)
    # (기존 시험이 있으면 그것을 가리키고 새로 쓰지 않음)
```

- [ ] **Step 3: 돌려 실패를 본다**
  Run: `python3 -m pytest pc/fleet_core/test/test_orders_force_partial.py pc/fleet_core/test/test_orders_force_ship_removed.py pc/fleet_core/test/test_orders_abort_trip.py -q`
  Expected: 고친 · 새 시험 FAIL

- [ ] **Step 4: `orchestrator.py`를 고친다**
  - `__init__`: `self._parked = {}`.
  - `_park(robot)`: 설계 4-1 순서. `ArmResetCmd(robot)` → `ReportTripCmd(order_id, "", TRIP_FILLING_PAUSE, dict(b.placed), {}, HOLD_ARM_FAULT)` → `self._parked[order_id] = b`, `self._holds.pop(order_id, None)` → `rec.order = None`, `rec.held = ""`, `rec.stage = ""` → `ReleaseCmd(robot)`. 팔 상태 모름 길은 그 전에 내던 `ArmDropCmd`를 그대로 먼저 낸다.
  - `on_trip_command(command, ...)`: `command not in ("force_partial", "abort_trip")`이면 지금처럼 `FORCE_NOT_IMPLEMENTED`. `abort_trip`이고 `trip_id in self._parked`이면 꺼내서 `ReportOrderCmd(..., robot="", CANCELED, ..., end_reason=OPERATOR_ABORT)`를 내고 `_final`에 넣음(`_report_final`이 로봇 기록을 요구하므로 로봇 없는 끝 보고 갈래를 따로 두거나 `_report_final`을 나눔 — 구현자 몫, 출력은 Step 2 시험대로). 세 상태 갈래에서 0개면 `force_partial`은 `_park`, `abort_trip`은 `b.aborted = True; _finish_fill`. 1개 이상이면 `force_partial`은 `b.forced = True`, `abort_trip`은 `b.aborted = True`. 교환 중 갈래도 같은 규칙(`abort_trip`이면 `aborted`).
  - `on_force_ship`: `rec.stage == FILLING`이고 담은 합계 0이면 `return False, FORCE_NOT_HELD`(보류 · 로봇 그대로, 출력 없음). `del self._holds[...]`보다 먼저 검사.
  - `_waiting_orders`: `o.order_id not in self._parked` 조건을 더함.
  - `on_order_board`(183행): `_holds`처럼 `_parked`도 주문판에 없는 id를 뺌.
  - `parked_orders` · `take_parked` 공개 함수.
  - docstring · 주석의 "Q-27, 2026-12-05 취소" 설명을 U-02 기준으로 고침(`on_force_ship` 443행, `on_trip_command` 489행 근처, `_report_received` 506행).

- [ ] **Step 5: 통과를 본다**
  Run: `python3 -m pytest pc/fleet_core/test -q`
  Expected: 전부 PASS (직전 기준 1993 passed / 7 xfailed에서 고친 · 새 시험만큼 바뀜)

- [ ] **Step 6: fleet 노드 시험 기대값**
  - `pc/fleet_manager/test/test_node_admin.py:328-343`: 지금은 `abort_trip`이 `return_to_shelf` · `resume_held` · `requeue_trip`과 한 반복문에서 `NOT_IMPLEMENTED`를 기대합니다. `abort_trip`을 그 반복문에서 빼고, `force_partial`처럼 따로 `NOT_FOUND`(모르는 건)를 단정합니다. `results(graph, "T-abort_trip") == ["REJECTED"]`는 그대로.
  Run (scratch 작업 공간을 빌드한 뒤): `cd /tmp/claude-1000/s/559069494768/scratchpad/p0_ws && colcon build --symlink-install --packages-up-to fleet_manager && source install/setup.bash && cd - && ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 -m pytest pc/fleet_manager/test/test_node_admin.py pc/fleet_manager/test/test_node_inbox.py -q`
  Expected: PASS

- [ ] **Step 7: 커밋 (컨트롤러, decision-scout 뒤)** — `feat(fleet_core): 관리자 0개는 재배정 대기, abort_trip 처리, force_ship 0개 거절 (C-04, H-6 · U-02)`

### Task 4: 웹 확인 창 문구

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/static/common/words.js:156-162` (`CONFIRM_TEXT.force_partial`)
- Test: `pc/service_bridge/service_bridge/web/static/test/words.test.js`

- [ ] **Step 1: 시험을 쓴다** (`words.test.js`)

```js
test("words: 일부 출고 강제 처리 확인 창은 0개를 재배정 대기로 알림", () => {
  const t = CONFIRM_TEXT.force_partial;
  ok(t.lines[0].includes("재배정 대기") && !t.lines[0].includes("취소"));
  ok(t.check.includes("바구니") && t.check.includes("쥔 상품"));
});
```
  (`ok` · `eq`는 `harness.js`의 것. 없으면 같은 파일의 기존 단정 함수를 씀. `CONFIRM_TEXT`를 import 목록에 더함.)

- [ ] **Step 2: 돌려 실패를 본다** — Run: `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` → 실패 1 이상

- [ ] **Step 3: 문구를 고친다** (사용자가 PR 전에 확인)
  - `lines[0]`: `"담은 것만 실은 채 출고합니다. 담은 것이 없으면 주문은 재배정 대기로 남고 Pode는 풀립니다(교환 중이던 건은 개수와 상관없이 일부 출고)."`
  - `check`: `"팔이 멈췄고 작업 구역이 비었으며, 바구니가 비었고 팔이 쥔 상품이 없음을 확인했습니다"`
  - 나머지 줄(되돌릴 수 없음, L-01 안내)은 그대로. 확인 상자를 체크해야 보낼 수 있는 장치는 이미 있음(`admin/app.js:79`, `:92`) — 고치지 않음.

- [ ] **Step 4: 통과를 본다** — 같은 명령, Expected: `결과: 통과 N · 실패 0`

- [ ] **Step 5: 커밋 (컨트롤러)** — `feat(web): 일부 출고 강제 처리 확인 창을 재배정 대기 · 바구니 확인으로 (C-04, H-6)`

### Task 5: 원본 문서

**Files:**
- Modify: `docs/설계/서비스_브리지_기술_조사.md` (7장 SB-03 줄 445행, 머리 판 · 상태, 변경 이력)
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md` (`trip.reason` 250행, HELD 설명 259행, 5절 표 512행, 4.9 관리 조치 목록)
- Modify: `pc/fleet_core/fleet_core/orders/pseudocode.md` (관리자 0개 · `abort_trip` · `force_ship` 0개)
- Modify: `docs/설계/인터페이스_명세.md` (3.1 104행 "지금 받는 명령", 3.3 193행 `abort_trip` 줄, 4.4 433행 주석, 머리 판 · 변경 이력)
- Modify: `docs/설계/설계_검토_사항.md` (Q-27 "다시 고칠 곳" → "고친 곳", 새 Q-28, 판 · 변경 이력)
- Modify: `design/db/README.md` (마이그레이션 폴더 한 줄)

- [ ] **Step 1: 고친다**
  - SB-03 줄: "2026-12-08 확정 항목 변경(사용자, U-03): HELD → FILLING_PAUSE는 로봇 빈 값만(재배정 대기), HELD → CANCELLED는 `OPERATOR_ABORT`만. 판정은 `transitions.rejection`(브리지 `reports.py` · 대역 공유)". 판 v0.9, 변경 이력 줄.
  - DB 설계: HELD 설명에 "관리자 0개는 재배정 대기(`FILLING_PAUSE`, 로봇 비움, H-6 · U-02), 개발자 강제 종료 0개만 취소". 5절 HELD 줄 `FILLING_PAUSE(로봇 빈 값, 재배정 대기)` · `CANCELLED(OPERATOR_ABORT만)`. 4.9에 `ABORT_TRIP`. 판 · 변경 이력은 그 문서 규칙대로.
  - 명세: 3.1 "지금 `force_partial` · `fault_resolved` · `abort_trip`". 3.3 `abort_trip` 줄 꼬리 "(지금 fleet은 `NOT_IMPLEMENTED`…)"를 지우고 "1개 이상이면 일부 출고(`OPERATOR_ABORT`), 재배정 대기 건도 받아 취소"로. 4.4 주석 433행 같은 뜻. 판 v0.12, 변경 이력.
  - 설계 검토 사항: Q-27 "다시 고칠 곳 (U-02, C-04에서)"를 "고친 곳 (U-02, C-04 2026-12-xx)"로 바꾸고 기능 목록 시트만 "사용자 요청"으로 남김. 새 **Q-28 (열림)**: "브리지가 끝 보고를 `LATE_REPORT`로 거절해도 fleet은 central에 끝을 알려 DB 운반 건이 HELD로 남는다. 주문 코어는 그 주문을 끝난 것으로 보아 `abort_trip`으로도 끝낼 수 없다. 정리 방법(DB 손 정리 절차 또는 브리지 복구 명령)을 정해야 함. 근거: C-04 설계 9장 P1-1, IR-24". 판 v1.14, 변경 이력.
  - pseudocode: 관리자 0개 → 재배정 대기(`_park`), `abort_trip`, `force_ship` 0개 거절.
  - `design/db/README.md` 파일 표에 `migrate/`: "이미 있는 DB에 적용하는 변경 SQL(날짜 순). 새로 만드는 DB는 필요 없음".

- [ ] **Step 2: 확인** — `python3 scripts/check_interfaces.py --help` 수준이 아니라, 명세 · contract 대조는 커밋 훅의 spec-reviewer가 함. 문서 안 링크 경로가 실제 파일인지 `ls`로 확인.

- [ ] **Step 3: 커밋 (컨트롤러, decision-scout + spec-reviewer 뒤)** — `docs: C-04 반영 — SB-03 변경(U-03), DB 설계 · 명세 · pseudocode, Q-27 고친 곳, Q-28 열림`

### Task 6: 전체 시험 · 알림 글 (컨트롤러)

- [ ] **Step 1: 시험**
  - `python3 -m pytest pc/fleet_core/test -q`
  - fleet_manager: 파일 목록으로(디렉터리 실행은 central import 때문에 "1 skipped"로 끝남). `test_report_not_ready_connected.py`는 `PYTHONPATH=pc/central`로 따로.
  - `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q` (`IFP_PG_DSN` 있으면)
  - `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh`
  Expected: 모두 통과. 돌리지 못한 것은 까닭과 함께 보고.
- [ ] **Step 2: PR 설명 한 줄** — RQ-F1 전 재시작 절차(재배정 대기 건을 `abort_trip`으로 정리)를 C-20 확인 목록 · 운영 안내에 넣는 일은 이 PR 밖(C-20)이라고 적음.
- [ ] **Step 3: 알림 글 초안** (최종 보고에): 배포 순서 DB → 브리지 → fleet과 마이그레이션 파일, 신초희 님(팔 명령 같음, 주문은 재배정 대기로 남음), 박정욱 님(`test_node_admin.py` 기대값 리뷰, 빈 바구니 Pode가 `ReleaseCmd` 뒤 보통 흐름으로 가는지 가짜 fleet으로 확인 부탁), RQ-F1 전 재시작 절차(재배정 대기 건 `abort_trip`으로 정리 → C-20).
