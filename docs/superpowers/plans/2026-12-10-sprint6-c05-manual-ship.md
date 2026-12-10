# C-05 [수동 출고 완료] 주문·운영 관제 몫 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 출고 쪽에 붙잡힌 Pode를 관리자 화면 [수동 출고 완료] 하나로 풀고, 그 Pode가 실은 건을 출고(`SHIPPED` · `PARTIAL`)로 끝낸다.

**Architecture:** fleet #44가 받은 `/fleet/manual_ship`을 주문 코어 `on_manual_ship`이 처리해 끝 보고를 내고, `report_queue`가 그 끝 보고의 브리지 답을 `on_report_applied`로 올려 주문 코어가 `ManualShipReleaseCmd`를 낸다. 승인 전까지 교통 층이 Pode를 제자리에 붙잡고(`manual_hold`), 풀 때 출고 호출을 거두고 대기 자리로 보낸다. 브리지 · 웹은 관리 명령 `manual_ship`(대상 Pode)과 출고 팔 카드 버튼 · 확인 창을 더한다.

**Tech Stack:** Python 3.12(fleet_core · fleet_manager · service_bridge, pytest), ROS 2(rclpy 노드 시험), PostgreSQL(CHECK · 마이그레이션), 바닐라 JS ES 모듈(관리자 화면, headless 시험).

**Spec:** `docs/superpowers/specs/2026-12-09-sprint6-c05-manual-ship-design.md` (2판, 2026-12-10). 근거 문서: fleet 개발 요청 14판 RQ-F8 "C-05에서 바뀌는 것".

## Global Constraints

- 기준: 브랜치 `feat/sprint6-order-manage`(팀 `dev` `e175296` 합침). push · PR은 사용자가 말할 때만.
- **contract · 메시지 형 변경 없음.** `/fleet/manual_ship`(`RobotCommand`), `MANUAL_SHIP_DONE`, `ManualShipReleaseCmd(robot, order_id="", result="")`는 이미 있음. 새 사건 코드를 만들지 않음.
- 브리지 답마다 할 일(설계 4-1 표): `APPLIED` · `DUPLICATE` · `LATE_REPORT`(모두 `accepted=true`) → Pode 풂. `LATE_REPORT`면 central에 끝 보고를 보내지 않고 fleet 로그 WARN 한 줄. `accepted=false`(`DB_ERROR`) → 대기열이 다시 보내고 Pode는 기다림.
- 주문 코어는 승인 때 `outbound_goal`만 비운다. 출고 호출 거두기 · 대기 자리 보내기는 fleet `_release_manual_ready`(교통 층 `end_manual_hold`).
- 박정욱 님 PR 리뷰 파일: `adapters.py` · `fleet_manager_node.py` · `manager.py` · `manager_route.py` · 교통 층(`traffic/api.py` · `traffic/zone/*.py`). 그 밖은 사용자 파일.
- 문서 · 주석 · 커밋 메시지는 한국어. 커밋은 경로를 하나씩 `git add`. 다른 세션 파일(`docs/superpowers/plans/2026-12-0[489]-*.md` 중 이 계획이 아닌 것, `reports/로그_수집_서버/`, `reports/스프린트_6회차/주문-운영-로드맵.md` · `통신-로그-기록-설계안.md`)은 올리지 않음.
- 커밋 메시지 끝 줄: `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. 커밋 훅이 `docs/설계/*` · `docs/superpowers/*` · fleet 파일을 보면 decision-scout(명세 · DB 원본이면 spec-reviewer도)를 돌리고 `bash .claude/hooks/precommit-review.sh --mark`를 **따로 한 명령으로** 실행한 뒤 커밋.
- 시험 명령(저장소 뿌리에서):
  - fleet_core: `cd pc/fleet_core && python3 -m pytest -q <파일>`
  - fleet_manager: `source /opt/ros/*/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && cd pc/fleet_manager && PYTHONPATH=$PWD/../fleet_core:$PWD:$PYTHONPATH python3 -m pytest -q <파일>`
  - 브리지: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q`
  - 화면: `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh`
- DB 비밀번호 파일(`~/.pgpass`, `design/db/secrets/`)은 열지 않음.

## Review Focus

1. **출고 대기 자리에서 이미 도크로 가는 goal이 나간 뒤 접수**: `manual_hold`는 새 goal · order 늘리기만 막으므로 이미 받은 조각은 끝까지 간다. 도크에 닿으면 그 자리에서 기다리고(교환은 fleet arm이 멈춤), 승인 뒤 대기 자리로 가야 한다 → Task 5 시험 `test_a_pode_already_heading_to_the_dock_stops_there_and_leaves_after_approval`.
2. **승인 대기 Pode에 `ArmFault` · `ArmDeclined` 같은 늦은 팔 보고**: `held`를 다시 세우거나 `asked`를 바꾸면 승인 뒤에도 Pode가 멈춘다 → Task 3 시험 `test_late_arm_reports_for_a_pending_pode_change_nothing`.
3. **승인 대기 중 교통 층이 출고 호출을 실패로 돌려줌(시간 초과 등)**: 주문 코어가 실패를 세고 승인 뒤 `DISPATCH_RETRY` · `RobotFaultCmd`를 내면 안 된다 → Task 3 시험 `test_approval_clears_outbound_call_and_retry_records`.
4. **승인 입력이 같은 건으로 두 번(같은 끝 보고 답 유실 뒤 `DUPLICATE`)**: Pode 풀기 · `MANUAL_SHIP_DONE`이 한 번만 → Task 3 시험 `test_a_second_approval_for_the_same_order_does_nothing`, Task 5 시험 `test_a_duplicate_after_a_lost_answer_frees_once`.
5. **다른 Pode의 끝 보고 승인**: 승인 대기 중인 Pode가 아닌 건의 승인은 아무 Pode도 풀지 않는다 → Task 3 시험 `test_approval_of_another_order_frees_nothing`.

---

## 파일 구조

| 파일 | 할 일 | 담당 |
|---|---|---|
| `pc/fleet_core/fleet_core/traffic/zone/robots.py` | 로봇 칸 `manual_hold` | 박정욱 님 리뷰 |
| `pc/fleet_core/fleet_core/traffic/zone/calls.py` | `set_manual_hold` · `end_manual_hold`, 고르기 · 떠나기 제외 | 박정욱 님 리뷰 |
| `pc/fleet_core/fleet_core/traffic/zone/drive.py` · `move_orders.py` · `watch.py` | `mode_wait`와 같은 자리에서 `manual_hold`도 멈춤 | 박정욱 님 리뷰 |
| `pc/fleet_core/fleet_core/traffic/api.py` | 프로토콜에 두 메서드 | 박정욱 님 리뷰 |
| `pc/fleet_core/fleet_core/orders/orchestrator.py` | `on_manual_ship` · `on_report_applied` · 마지막 끝 보고 · 승인 대기 | 사용자 |
| `pc/fleet_core/fleet_core/manager.py` · `manager_route.py` | 접수 때 붙잡기, 풀 때 `end_manual_hold`, `on_report_applied` 입력 · 기록 | 박정욱 님 리뷰 |
| `pc/fleet_manager/fleet_manager/report_queue.py` | `take_applied`, `LATE_REPORT`면 central 안 보냄 | 사용자 |
| `pc/fleet_manager/fleet_manager/adapters.py` · `fleet_manager_node.py` | `result` 올림, 승인 입력 부르기, WARN | 박정욱 님 리뷰 |
| `pc/service_bridge/service_bridge/core/admin_commands.py` | `manual_ship` 명령, Pode 대상 확인 | 사용자 |
| `design/db/order_db_extra.sql`, `design/db/migrate/2026-12-10-admin-action-manual-ship.sql` | CHECK에 `MANUAL_SHIP` | 공동(PR 설명에 적음) |
| `pc/service_bridge/service_bridge/ros/convert.py`, `web/static/admin/{state.js,app.js,index.html}`, `common/words.js` | 로봇 줄 `kind`, 버튼 · 확인 창 · 진행 줄 | 사용자 |
| 문서: 인터페이스 명세 3.3, 주문 DB 설계, 설계 검토 사항 Q-29, 브리지 README | 7장 | 사용자 |

---

### Task 1: 교통 층 Pode 붙잡기 (`manual_hold`)

**Files:**
- Modify: `pc/fleet_core/fleet_core/traffic/zone/robots.py:180-182` (칸 하나)
- Modify: `pc/fleet_core/fleet_core/traffic/zone/calls.py` (`set_manual_hold` · `end_manual_hold`, `_robot_info` 자격, `_leave_station`)
- Modify: `pc/fleet_core/fleet_core/traffic/zone/drive.py:29,96`, `move_orders.py:114`, `watch.py:148` (`m.mode_wait` 검사 자리에 `or m.manual_hold`)
- Modify: `pc/fleet_core/fleet_core/traffic/api.py` (프로토콜)
- Test: `pc/fleet_core/test/test_zone_manual_hold.py` (새 파일)

**Interfaces:**
- Produces:
  - `Robot.manual_hold: bool = False` — 수동 출고 승인 대기(C-05). 새 goal을 내지 않고 order를 늘리지 않으며 새 호출 · 비키기에서 뺀다. 하던 goal은 그대로.
  - `TrafficApi.set_manual_hold(robot, held: bool) -> bool` — 바뀌었으면 True. 모르는 로봇은 False.
  - `TrafficApi.end_manual_hold(robot) -> None` — `manual_hold`를 끄고, 배차(`m.dispatch`)가 있으면 `on_dispatch_cancel(그 goal_id)`와 같게 거두고(`DispatchResult(goal, False, robot, "CANCELED")`), 스테이션 붙잡기(`m.hold`)를 끈다. 그 뒤 보통 흐름이 대기 자리로 보낸다.

- [ ] **Step 1: 실패하는 시험 쓰기** — `test_zone_manual_hold.py`. 코어는 `test_manager`의 `make` · `report` · `drive`(같은 폴더, `test_manual_ship.py`가 쓰는 것)로 만들고 `core.traffic`을 직접 부른다.

```python
def test_set_manual_hold_says_whether_it_changed():
    core, _ = make({"r1": "P-1"})
    assert core.traffic.set_manual_hold("r1", True) is True
    assert core.traffic.set_manual_hold("r1", True) is False
    assert core.traffic.set_manual_hold("r9", True) is False

def test_a_held_pode_on_the_queue_spot_does_not_go_to_the_freed_dock():
    # r2가 출고 도크(SITE.stations["OUTBOUND"].dock)에, r1이 O_Q에 있고 r1에 OUTBOUND 배차(goal 900)
    # r1을 붙잡은 뒤 r2를 놓아(on_release) 도크를 비우고 여러 tick(로봇 보고 포함)
    # 기대: r1 노드는 O_Q 그대로, r1에 나간 이동 goal 없음, DispatchResult(900, True, ...) 없음
    ...

def test_end_manual_hold_cancels_the_call_and_sends_the_pode_to_a_wait_spot():
    # 위와 같은 r1에 end_manual_hold("r1")
    # 기대: 출력에 DispatchResult(900, False, "r1", "CANCELED") 하나, 그 뒤 tick에서 r1 phase가 TO_PARK이고
    #       r1이 도크 노드에 닿지 않음
    ...

def test_a_held_pode_is_not_picked_for_an_open_call():
    # 열린 WORK 호출 하나, 쉬는 r1만 있음. r1 붙잡음 → tick_pick 뒤 r1.called False
    ...

def test_end_manual_hold_on_a_docked_pode_releases_it():
    # r1이 출고 도크에 AT_STATION(hold True, dispatch 없음) → end_manual_hold → 다음 tick에 떠남(TO_PARK)
    ...
```

- [ ] **Step 2: 시험이 실패하는지 확인** — Run: fleet_core 명령으로 `test/test_zone_manual_hold.py`. Expected: `AttributeError: ... set_manual_hold`.

- [ ] **Step 3: 구현** — `robots.py`에 칸. `calls.py`에 두 메서드(`set_mode_wait` 옆, 같은 꼴). `_robot_info`의 `eligible`에 `and not m.manual_hold`. `_leave_station` 첫 줄 `if m.hold or m.manual_hold: return`. `drive.py:29` · `drive.py:96` · `move_orders.py:114` · `watch.py:148`의 `m.mode_wait`를 `(m.mode_wait or m.manual_hold)`로. `api.py` 프로토콜에 두 메서드와 한 줄 설명.

- [ ] **Step 4: 시험 통과 확인** — 같은 명령. Expected: PASS. 이어서 `python3 -m pytest -q`(fleet_core 전부) PASS.

- [ ] **Step 5: 커밋**

```bash
git add pc/fleet_core/fleet_core/traffic/zone/robots.py pc/fleet_core/fleet_core/traffic/zone/calls.py \
  pc/fleet_core/fleet_core/traffic/zone/drive.py pc/fleet_core/fleet_core/traffic/zone/move_orders.py \
  pc/fleet_core/fleet_core/traffic/zone/watch.py pc/fleet_core/fleet_core/traffic/api.py \
  pc/fleet_core/test/test_zone_manual_hold.py
git commit -m "feat(traffic): 수동 출고 승인 대기 Pode 붙잡기 manual_hold (C-05)"
```

---

### Task 2: 보고 대기열 — 끝 보고 승인 꺼내기, `LATE_REPORT`면 central 안 보냄

**Files:**
- Modify: `pc/fleet_manager/fleet_manager/report_queue.py` (`answer`, 새 `take_applied`, 값 상수)
- Test: `pc/fleet_manager/test/test_report_queue.py`

**Interfaces:**
- Produces:
  - 상수 `APPLIED = "APPLIED"`, `DUPLICATE = "DUPLICATE"`, `LATE_REPORT = "LATE_REPORT"` (ROS 없이 값만, `NOT_READY` 옆).
  - `ReportQueue.answer(key, now, accepted, epoch=0, reason="")` 그대로. TRIP 답에서는 `reason`에 브리지 `result`를 넣는다(Task 4).
  - `ReportQueue.take_applied() -> list[tuple[str, str]]` — 쌓인 `(order_id, result)`를 받은 순서로 돌려주고 비운다. 넣는 조건: `kind == TRIP`, 원본이 `ReportOrderCmd`이고 `status in (SHIPPED, PARTIAL, CANCELED)`, `accepted is True`. `result`는 받은 `reason` 그대로(빈 값 포함).
  - `LATE_REPORT`면 ORDER(central)에 넣지 않는다. `HELD`는 지금대로.

- [ ] **Step 1: 실패하는 시험 쓰기**

```python
def _final_answered(q, result, status=SHIPPED):
    q.add(ReportOrderCmd("T-1", "pode1", status, {"A": 1}, {}, ""))
    [t] = q.due(1.0, READY)
    q.answer(t.key, 1.0, True, reason=result)

@pytest.mark.parametrize("result", ["APPLIED", "DUPLICATE", "LATE_REPORT", ""])
def test_an_accepted_final_report_is_handed_out_once(result):
    q = ready_queue()
    _final_answered(q, result)
    assert q.take_applied() == [("T-1", result)]
    assert q.take_applied() == []

def test_a_late_report_is_not_sent_to_central():
    q = ready_queue()
    _final_answered(q, "LATE_REPORT")
    assert q.due(1.1, READY) == []

def test_a_duplicate_final_still_goes_to_central():
    q = ready_queue()
    _final_answered(q, "DUPLICATE")
    [o] = q.due(1.1, READY)
    assert o.kind == ORDER

def test_a_failed_final_is_not_handed_out_and_is_sent_again():
    q = ready_queue()
    q.add(ReportOrderCmd("T-1", "pode1", SHIPPED, {"A": 1}, {}, ""))
    [t] = q.due(1.0, READY)
    q.answer(t.key, 1.0, False, reason="")
    assert q.take_applied() == []
    assert [s.kind for s in q.due(3.0, READY)] == [TRIP]

def test_held_and_progress_reports_are_not_handed_out():
    q = ready_queue()
    q.add(ReportOrderCmd("T-1", "pode1", HELD, {}, {"A": 1}, "", HOLD_ROBOT_FAULT))
    q.add(trip("T-2"))
    for s in q.due(1.0, READY):
        q.answer(s.key, 1.0, True, reason="APPLIED")
    assert q.take_applied() == []
```

- [ ] **Step 2: 실패 확인** — fleet_manager 명령으로 `test/test_report_queue.py`. Expected: `AttributeError: 'ReportQueue' object has no attribute 'take_applied'`.

- [ ] **Step 3: 구현** — `answer`의 `kind == TRIP and isinstance(origin, ReportOrderCmd)` 갈래에서 끝 상태면 `self._applied.append((origin.order_id, reason))`, `reason != LATE_REPORT`일 때만 `self._put(ORDER, ...)`. 끝 상태는 `fleet_core.common.commands`의 `SHIPPED` · `PARTIAL` · `CANCELED`. docstring에 `reason`의 TRIP 뜻(브리지 `result`)을 한 줄.

- [ ] **Step 4: 통과 확인** — 같은 명령 PASS.

- [ ] **Step 5: 커밋** (`report_queue.py`, 시험 파일) — `feat(report_queue): 끝 보고 승인 꺼내기 take_applied, LATE_REPORT면 central에 보내지 않음 (C-05)`

---

### Task 3: 주문 코어 — `on_manual_ship` · `on_report_applied`

**Files:**
- Modify: `pc/fleet_core/fleet_core/orders/orchestrator.py`
- Modify: `pc/fleet_core/fleet_core/orders/pseudocode.md` (새 입력 두 줄)
- Test: `pc/fleet_core/test/test_orders_manual_ship.py` (새 파일)

**Interfaces:**
- Consumes: `ManualShipReleaseCmd(robot, order_id="", result="")`, `REJECT_NOT_READY`, `REJECT_ORDER_STATE` (`fleet_core.common.commands`).
- Produces:
  - `OrderOrchestrator.on_manual_ship(robot) -> tuple[bool, str, str]` — 설계 3-1 표.
  - `OrderOrchestrator.on_report_applied(order_id: str, result: str) -> None` — 설계 3-2.
  - 내부: `self._manual: dict[str, tuple[str, str]]`(로봇 → (건, `SHIPPED`/`PARTIAL`)), `self._last_final: dict[str, _LastFinal]`, `@dataclass _LastFinal(order_id: str, status: str, acked: bool = False)`.

판단 규칙(설계 3-1 표를 코드 조건으로):

| 조건(위에서부터) | 처리 | 답 |
|---|---|---|
| 모르는 로봇 | 없음 | `(False, REJECT_ORDER_STATE, f"{robot} is not a transport robot")` |
| `robot in _manual` | 없음 | `(False, REJECT_NOT_READY, "manual ship pending")` |
| 건 있음, `basket == FULL and stage in ("", SWAPPING)` | 결과 = `PARTIAL if b.missing or b.aborted or b.forced else SHIPPED`, `asked = ""`, `_report_final(robot, 결과, "manual_ship")`, `_manual[robot] = (건, 결과)` | `(True, "", f"{건} {결과}")` |
| 건 있음, 그 밖 | 없음 | `(False, REJECT_ORDER_STATE, f"{건} is not on the outbound side (stage {stage or 'idle'}, basket {basket})")` |
| 건 없음, `_last_final[robot]`이 있고 `acked` False이고 상태가 `SHIPPED`/`PARTIAL` | `basket = EMPTY`, `stage = asked = held = ""`, `_manual[robot] = (그 건, 그 상태)` | `(True, "", f"{건} {상태} pending")` |
| 건 없음, 그 밖 | `basket = EMPTY`, `stage = asked = held = ""`, `ManualShipReleaseCmd(robot, "", "")` | `(True, "", "no order")` |

`on_report_applied(order_id, result)`:
- `_last_final`에서 그 건이면 `acked = True`.
- `_manual`에서 그 건인 로봇이 있으면: `basket = EMPTY`, `stage = asked = held = ""`, `outbound_goal = None`, `dispatch_failures = 0`, `dispatch_retry_at = None`, `dispatch_reason = ""`, `_manual`에서 빼고 `ManualShipReleaseCmd(robot, order_id, 결과)` 한 번, 이어서 `self._match_calls()`.
- `result`는 여기서 판단에 쓰지 않는다(어느 값이든 승인, Global Constraints). WARN은 노드 몫(Task 4).

그 밖:
- `_report_final`이 `_last_final[robot] = _LastFinal(b.order_id, status)`를 적는다.
- `step(robot)`: 맨 앞에서 `robot in self._manual`이면 return.
- `on_arm_report`: 로봇이 `_manual`에 있으면 `ArmSwapResult` · `ArmFault` · `ArmDeclined` · `ArmLost`를 버린다(설계 3-3).
- `on_robot_removed` · `on_robot_reinstated` · `on_robot_isolated`: `self._manual.pop(robot, None)`.

- [ ] **Step 1: 실패하는 시험 쓰기** — `test_orders_fill_ship.py`의 `make`와 같은 꼴로 코어를 만들고, 상태는 `_robots[...]`에 직접 둔다.

```python
def at_outbound(o, robot="r1", stage=SWAPPING, held="", missing=None):
    """T-1을 묶고 다 담은 뒤 출고 쪽에 있는 로봇."""
    o.on_order_board("RUN", [T1]); o.take_output()
    o.on_dispatch_result(1, True, robot); o.take_output()
    rec = o._robots[robot]
    rec.order.placed = {"A": 1}; rec.order.missing = dict(missing or {})
    rec.basket, rec.stage, rec.held = FULL, stage, held
    return rec

def test_a_pode_at_the_swap_ships_and_waits_for_approval():
    o = make(); at_outbound(o)
    assert o.on_manual_ship("r1") == (True, "", "T-1 SHIPPED")
    out = o.take_output()
    [r] = [c for c in out if isinstance(c, ReportOrderCmd)]
    assert (r.order_id, r.status, r.detail) == ("T-1", SHIPPED, "manual_ship")
    assert not [c for c in out if isinstance(c, ManualShipReleaseCmd)]

def test_an_arm_fault_hold_is_shipped_and_its_hold_cleared():
    o = make(); at_outbound(o, held="ARM_FAULT")
    assert o.on_manual_ship("r1")[0]
    assert o._robots["r1"].held == "" and "T-1" not in o._holds

def test_a_short_order_ships_partial():
    o = make(); at_outbound(o, missing={"A": 1})
    assert o.on_manual_ship("r1") == (True, "", "T-1 PARTIAL")

def test_a_pode_waiting_for_the_outbound_call_is_taken():
    o = make(); rec = at_outbound(o, stage=""); rec.outbound_goal = 7
    assert o.on_manual_ship("r1")[0]

def test_a_filling_pode_is_order_state():
    o = make(); rec = at_outbound(o, stage=FILLING); rec.basket = EMPTY
    assert o.on_manual_ship("r1")[:2] == (False, "ORDER_STATE")
    assert o.take_output() == []

def test_a_second_manual_ship_while_pending_is_not_ready():
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    assert o.on_manual_ship("r1") == (False, "NOT_READY", "manual ship pending")

def test_no_swap_is_asked_while_pending():
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    for _ in range(3):
        o.step("r1")
    assert o.take_output() == []

def test_approval_frees_the_pode_once():
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    o.on_report_applied("T-1", "APPLIED")
    out = o.take_output()
    assert ManualShipReleaseCmd("r1", "T-1", SHIPPED) in out
    assert o.robot_view("r1")["basket"] == EMPTY and o.robot_view("r1")["stage"] == ""

@pytest.mark.parametrize("result", ["DUPLICATE", "LATE_REPORT", ""])
def test_any_accepted_answer_frees(result):
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    o.on_report_applied("T-1", result)
    assert ManualShipReleaseCmd("r1", "T-1", SHIPPED) in o.take_output()

def test_a_second_approval_for_the_same_order_does_nothing():
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    o.on_report_applied("T-1", "APPLIED"); o.take_output()
    o.on_report_applied("T-1", "DUPLICATE")
    assert not [c for c in o.take_output() if isinstance(c, ManualShipReleaseCmd)]

def test_approval_of_another_order_frees_nothing():
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    o.on_report_applied("T-9", "APPLIED")
    assert o.take_output() == [] and o.on_manual_ship("r1")[1] == "NOT_READY"

def test_approval_clears_outbound_call_and_retry_records():
    o = make(); rec = at_outbound(o, stage=""); rec.outbound_goal = 7
    o.on_manual_ship("r1"); o.take_output()
    o.on_dispatch_result(7, False, "r1", "TIMEOUT")      # 대기 중 호출 실패
    o.on_report_applied("T-1", "APPLIED"); o.take_output()
    assert (rec.outbound_goal, rec.dispatch_failures, rec.dispatch_retry_at) == (None, 0, None)
    o.step("r1")
    assert not [c for c in o.take_output() if isinstance(c, (DispatchCmd, RobotFaultCmd))]

def test_late_arm_reports_for_a_pending_pode_change_nothing():
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    o.on_arm_report(ArmFault("r1", SWAP, "arm_ship", "GRIP"))   # (robot, kind, server, reason)
    o.on_arm_report(ArmSwapResult("r1", True, True))            # (robot, took_full, put_empty_done)
    rec = o._robots["r1"]
    assert (rec.held, rec.asked) == ("", "") and o.take_output() == []

def test_put_empty_with_the_answer_pending_waits_for_that_answer():
    o = make(); rec = at_outbound(o)
    o.on_arm_report(ArmSwapResult("r1", True, False))   # 찬 바구니 뺌, 빈 바구니 못 놓음
    o.take_output()
    assert o.on_manual_ship("r1") == (True, "", "T-1 SHIPPED pending")
    assert not [c for c in o.take_output() if isinstance(c, (ReportOrderCmd, ManualShipReleaseCmd))]
    o.on_report_applied("T-1", "APPLIED")
    assert ManualShipReleaseCmd("r1", "T-1", SHIPPED) in o.take_output()

def test_put_empty_after_the_answer_frees_at_once():
    o = make(); at_outbound(o)
    o.on_arm_report(ArmSwapResult("r1", True, False)); o.take_output()
    o.on_report_applied("T-1", "APPLIED"); o.take_output()
    assert o.on_manual_ship("r1") == (True, "", "no order")
    assert ManualShipReleaseCmd("r1", "", "") in o.take_output()

def test_clearing_a_pending_pode_forgets_it():
    o = make(); at_outbound(o); o.on_manual_ship("r1"); o.take_output()
    o.on_robot_removed("r1"); o.take_output()
    o.on_report_applied("T-1", "APPLIED")
    assert not [c for c in o.take_output() if isinstance(c, ManualShipReleaseCmd)]
```

`put_empty` 시험은 `rec.asked`가 `ASK_SWAP`일 필요가 없다(`ArmSwapResult` 갈래는 asked를 보지 않음). `ArmSwapResult`는 `_report_final`로 끝 보고를 내고 `rec.order`를 비운다.

- [ ] **Step 2: 실패 확인** — fleet_core 명령으로 `test/test_orders_manual_ship.py`. Expected: `AttributeError: ... 'on_manual_ship'`.

- [ ] **Step 3: 구현** — 위 표와 규칙대로. `pseudocode.md` "내는 명령"에 `ManualShipReleaseCmd`, 입력 표에 `on_manual_ship` · `on_report_applied` 한 줄씩.

- [ ] **Step 4: 통과 확인** — 같은 파일 PASS, 이어서 fleet_core 전부. **`test_manual_ship.py::test_without_the_order_side_it_is_not_implemented_and_nothing_stops`는 이제 진짜 `on_manual_ship`이 있어 실패한다** — Task 5에서 고치므로 여기서는 그 한 건만 실패로 남는 것을 확인하고 넘어가거나, 이 Task에서 시험 첫 줄에 `core.orchestrator.on_manual_ship = None`을 넣어 고친다(권장: 여기서 고침).

- [ ] **Step 5: 커밋** (`orchestrator.py`, `pseudocode.md`, 새 시험, 고친 `test_manual_ship.py`) — `feat(orders): [수동 출고 완료] 주문 코어 on_manual_ship · 끝 보고 승인 on_report_applied (C-05)`

---

### Task 4: 승인 입력 길 — `adapters.py` · 노드 · `FleetManager.on_report_applied`

**Files:**
- Modify: `pc/fleet_manager/fleet_manager/adapters.py:399-400`
- Modify: `pc/fleet_manager/fleet_manager/fleet_manager_node.py` (`_report_answered`)
- Modify: `pc/fleet_core/fleet_core/manager.py` (`on_report_applied`)
- Test: `pc/fleet_manager/test/test_adapters.py`, `pc/fleet_manager/test/test_report_flush.py`, `pc/fleet_core/test/test_manual_ship.py`(기록 · 재생)

**Interfaces:**
- Consumes: Task 2 `take_applied()` · `LATE_REPORT`, Task 3 `orchestrator.on_report_applied`.
- Produces:
  - `adapters.report_trip_answer(response) -> tuple[bool, str]` = `(bool(response.accepted), str(response.result))`. `report_trip_accepted`는 지우고 부르는 곳을 바꾼다.
  - `FleetManager.on_report_applied(order_id, result) -> None`: `self._input("on_report_applied", order_id, result)`, 주문 쪽에 `on_report_applied`가 있으면 `text()`로 다듬어 부르고 `self._pump()`.
  - 노드 `_report_answered`: TRIP이면 `accepted, reason = adapters.report_trip_answer(response)`. `self._reports.answer(...)` 뒤에 `for order_id, result in self._reports.take_applied():` — `result == LATE_REPORT`면 `get_logger().warning(f"ReportTrip {order_id} answered LATE_REPORT: not applied in DB, not sent to central (Q-29)")`, 그리고 `self.core.on_report_applied(order_id, result)`.

- [ ] **Step 1: 실패하는 시험 쓰기**
  - `test_adapters.py`: `test_report_trip_answer_carries_the_result` — `ReportTrip.Response(accepted=True, result="DUPLICATE")` → `(True, "DUPLICATE")`, `accepted=False, result=""` → `(False, "")`.
  - `test_report_flush.py`: `report_node()`에 `core=SimpleNamespace(on_report_applied=lambda o, r: applied.append((o, r)))`와 `warnings` 목록(`logs.warning`이 넣음)을 더하고:
    - `test_a_final_answer_is_handed_to_the_core` — `_dispatch(shipped("O-001"))`, hello, flush, TRIP 답 `ReportTrip.Response(accepted=True, result="APPLIED")` → `applied == [("O-001", "APPLIED")]`, ORDER 요청 하나.
    - `test_a_late_report_is_warned_handed_over_and_not_sent_to_central` — 답 `result="LATE_REPORT"` → `applied == [("O-001", "LATE_REPORT")]`, `warnings` 한 줄(`"LATE_REPORT"` 포함), 다음 flush에 ORDER 요청 없음.
    - `test_a_false_final_answer_is_not_handed_over` — `accepted=False` → `applied == []`.
  - `test_manual_ship.py`: 기존 `test_the_new_input_is_recorded_and_plays_back_the_same`에 `core.on_report_applied("O-001", "APPLIED")`를 넣어 재생 결과가 같은지(같은 시험 꼴로).

- [ ] **Step 2: 실패 확인** — fleet_manager 명령으로 두 시험 파일, fleet_core 명령으로 `test/test_manual_ship.py`. Expected: `AttributeError: module 'fleet_manager.adapters' has no attribute 'report_trip_answer'` 등.

- [ ] **Step 3: 구현** — 위 Interfaces대로. `report_queue`의 `LATE_REPORT`를 노드에서 import.

- [ ] **Step 4: 통과 확인** — fleet_manager 전부, fleet_core `test_manual_ship.py` PASS.

- [ ] **Step 5: 커밋** (`adapters.py`, `fleet_manager_node.py`, `manager.py`, 시험 세 파일) — `feat(fleet): 끝 보고 브리지 답 result를 올려 주문 코어 승인 입력으로 (C-05)`

---

### Task 5: fleet 연결 — 접수 때 붙잡기, 풀 때 거두고 보내기, 세 경우 통합 시험

**Files:**
- Modify: `pc/fleet_core/fleet_core/manager.py` (`on_manual_ship` 받은 뒤 `self.traffic.set_manual_hold(name, True)`, `confirm_clear` 성공 · `reinstate`에서 `self.traffic.set_manual_hold(name, False)`)
- Modify: `pc/fleet_core/fleet_core/manager_route.py:88-105` (`_release_manual_ready`의 `self.traffic.on_release(robot)` → `self.traffic.end_manual_hold(robot)`, 잊은 로봇 갈래에도 `set_manual_hold(robot, False)`)
- Test: `pc/fleet_core/test/test_manual_ship.py`

**Interfaces:**
- Consumes: Task 1 `set_manual_hold` · `end_manual_hold`, Task 3 주문 코어, Task 4 `FleetManager.on_report_applied`.
- Produces: 없음(연결만).

- [ ] **Step 1: 실패하는 시험 쓰기** — 기존 `_at_outbound` · `_swap_failed` · `report` · `drive`를 쓰고, **`_handler`(가짜 주문 쪽) 없이** 진짜 주문 코어로.

```python
def test_case1_take_full_failure_ships_after_approval_and_frees_once():
    core, now, goal = _at_outbound()
    _swap_failed(core, now, goal)                       # TAKE_FULL 실패 → ArmFault 보류
    assert core.on_manual_ship("r1") == (True, "", "O-001 SHIPPED")
    out = core.tick()
    assert [c.status for c in cmds(out, "ReportOrderCmd")] == ["SHIPPED"]   # cmds의 이름 규칙을 따름
    assert MANUAL_SHIP_DONE not in codes(out)
    core.on_report_applied("O-001", "APPLIED")
    out = core.tick()
    assert codes(out).count(MANUAL_SHIP_DONE) == 1
    assert core.robot_view("r1")["basket"] == "EMPTY"
    for _ in range(3):
        now[0] += core.params.arm_retry_wait_s
        assert MANUAL_SHIP_DONE not in codes(core.tick())

def test_while_waiting_no_swap_and_no_second_report():
    # 접수 뒤 여러 tick: SwapCmd · ReportOrderCmd 없음, 노드 그대로
    ...

def test_a_db_error_keeps_the_pode_until_the_answer_then_frees_once():
    # 접수 뒤 on_report_applied를 부르지 않고 시간을 길게 넘김: MANUAL_SHIP_DONE 없음, 노드 그대로.
    # 그 뒤 on_report_applied("O-001", "APPLIED") → 한 번
    ...

def test_a_late_report_answer_also_frees():
    # on_report_applied("O-001", "LATE_REPORT") → MANUAL_SHIP_DONE 한 번
    ...

def test_a_duplicate_after_a_lost_answer_frees_once():
    # on_report_applied("O-001", "DUPLICATE")를 두 번 → MANUAL_SHIP_DONE 한 번
    ...

def test_a_pode_on_the_queue_stays_while_the_dock_frees_then_goes_to_park():
    # r2가 출고 도크에서 출고 팔 ERROR로 기다리고, r1은 찬 바구니로 O_Q에서 출고 호출을 기다림(case 2)
    # r1 수동 출고 접수 → r2를 치우거나(confirm_clear) 수동 출고로 풀어 도크를 비움
    # 여러 tick: r1 노드 O_Q 그대로, 도크로 가는 goal 없음
    # on_report_applied(r1의 건) → 다음 tick들: r1에 DispatchResult CANCELED, phase TO_PARK, 도크에 닿지 않음
    ...

def test_a_pode_already_heading_to_the_dock_stops_there_and_leaves_after_approval():
    # r1에 도크로 가는 이동 goal이 나간 직후 접수 → 도크 도착 후 거기서 기다림(교환 명령 없음)
    # 승인 → 대기 자리로
    ...

def test_put_empty_with_the_db_answer_pending_waits_for_it():
    # 교환이 took_full=True, put_empty_done=False로 한도 넘게 실패 → 끝 보고(SHIPPED)가 이미 나감
    # 접수 → (True, "", "O-001 SHIPPED pending"), 새 ReportOrderCmd 없음, DONE 없음
    # on_report_applied("O-001", "APPLIED") → DONE 한 번
    ...

def test_clearing_a_pending_pode_then_reinstating_leaves_no_hold():
    # 접수 뒤 confirm_clear → reinstate → traffic robot의 manual_hold False, 이후 승인 입력은 아무것도 풀지 않음
    ...
```

- [ ] **Step 2: 실패 확인** — fleet_core 명령으로 `test/test_manual_ship.py`. Expected: 큐 시험에서 r1이 도크로 감(붙잡기 없음), 풀기에서 `DispatchResult ... CANCELED` 없음.

- [ ] **Step 3: 구현** — 위 Files대로. `on_manual_ship`에서 `set_manual_hold`는 `self.arm.stop_swap(name)` 바로 뒤, `self._pump()` 앞(경우 3은 주문 코어가 바로 `ManualShipReleaseCmd`를 내므로 붙잡기가 먼저 서야 풀기가 짝이 맞음).

- [ ] **Step 4: 통과 확인** — fleet_core 전부, fleet_manager 전부(노드 시험 포함) PASS.

- [ ] **Step 5: 커밋** (`manager.py`, `manager_route.py`, 시험) — `feat(fleet): 수동 출고 접수 때 Pode 붙잡기, 승인 · 교환 끝 뒤 호출 거두고 대기 자리로 (C-05)`

---

### Task 6: 브리지 관리 명령 `manual_ship` · DB CHECK

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/admin_commands.py`
- Modify: `design/db/order_db_extra.sql:50-` (CHECK 목록의 로봇 조치에 `'MANUAL_SHIP'`)
- Create: `design/db/migrate/2026-12-10-admin-action-manual-ship.sql` (`2026-12-08-admin-action-abort-trip.sql`과 같은 꼴: `BEGIN; ALTER TABLE admin_action DROP CONSTRAINT ck_admin_action_action, ADD CONSTRAINT ... ; COMMIT;`, 목록은 지금 목록 + `'MANUAL_SHIP'`)
- Test: `pc/service_bridge/test/test_admin_commands.py`

**Interfaces:**
- Produces:
  - `CommandSpec`에 `targets: frozenset[str] = frozenset()`(빈 값이면 trip 명령). `fault_resolved`는 `targets=ARMS`, 새 `"manual_ship": CommandSpec("RobotCommand", "robot_id", ("MANUAL_SHIP",), targets=PODES)`.
  - `PODES = frozenset({"pode1", "pode2", "pode3"})` — `config/robots.yaml`의 `type: pode`. core는 설정을 읽지 않으므로 시험이 같음을 지킨다(`ARMS` 주석과 같은 방식).
  - `_place`의 로봇 갈래: `req.target not in spec.targets`면 `PlaceError(404, "UNKNOWN_ROBOT", "팔 이름이 아님" if spec.targets is ARMS else "Pode 이름이 아님")`.

- [ ] **Step 1: 실패하는 시험 쓰기** — `test_admin_commands.py`의 기존 `fault_resolved` 시험 꼴로:
  - `test_podes_match_the_robots_config` — `config/robots.yaml`을 읽어 `type == "pode"`인 이름 집합 == `PODES`.
  - `test_manual_ship_is_placed_for_a_pode` — `place_command(conn, AdminCommandIn(... command="manual_ship", target="pode2" ...))` → 결과 `SENT`, `admin_action` 줄 `action == "MANUAL_SHIP"`, `robot_id == "pode2"`, `trip_id IS NULL`.
  - `test_manual_ship_to_an_arm_is_unknown_robot` — 대상 `arm_ship` → 404 `UNKNOWN_ROBOT`.
  - `test_fault_resolved_to_a_pode_is_still_unknown_robot` — 대상 `pode1` → 404.
  - `test_the_same_request_id_replays_manual_ship` — 같은 `request_id` 두 번 → 두 번째는 처음 답(기존 replay 시험 꼴).
  - `pending_sends`가 `MANUAL_SHIP` 줄을 `manual_ship` · 대상 Pode로 돌려줌.

- [ ] **Step 2: 실패 확인** — 브리지 명령. Expected: `KeyError: 'manual_ship'` 또는 CHECK 위반(시험 DB에 새 CHECK가 아직 없으면 conftest가 `order_db_extra.sql`을 쓰는지 보고 맞춤).

- [ ] **Step 3: 구현** — 위대로. 시험 DB 만들기가 `order_db_extra.sql`을 쓰면 원본 고침으로 충분하다.

- [ ] **Step 4: 통과 확인** — 브리지 전부 PASS.

- [ ] **Step 5: 커밋** (`admin_commands.py`, `order_db_extra.sql`, 새 마이그레이션, 시험) — 훅이 DB 원본에 spec-reviewer를 요구하면 돌린다. `feat(bridge): 관리 명령 manual_ship(대상 Pode) · admin_action MANUAL_SHIP 마이그레이션 (C-05)`

---

### Task 7: 관리자 화면 — 출고 팔 카드 버튼 · 확인 창 · 진행 줄

**Files:**
- Modify: `pc/service_bridge/service_bridge/ros/convert.py:110-115` (`robots()` 줄에 `"kind": r.kind` — 지금은 빠져 있어 화면이 Pode를 가릴 수 없음. 설계 5장 "관리자 화면 자료에 Pode 이름 목록")
- Modify: `pc/service_bridge/service_bridge/web/static/common/words.js` (`COMMAND_LABEL.manual_ship`, `CONFIRM_TEXT.manual_ship`, 진행 글)
- Modify: `pc/service_bridge/service_bridge/web/static/admin/state.js` (`commandView`, `confirmOf`, `canSend`, `sendPayload`, 새 `manualShipForm`, `commandText`의 진행 줄)
- Modify: `pc/service_bridge/service_bridge/web/static/admin/app.js` (`openConfirm`에서 Pode 고르기 칸 그리기, `refreshDialog`)
- Modify: `pc/service_bridge/service_bridge/web/static/admin/index.html` (확인 창에 `<fieldset id="dlg-podes" hidden>`)
- Test: `pc/service_bridge/service_bridge/web/static/test/admin.test.js`, `words.test.js`, `pc/service_bridge/test/test_convert.py`

**Interfaces:**
- Produces (state.js):
  - `commandView(s, "arm_ship", "robot", status)` → 상태와 상관없이 버튼 `[{command: "manual_ship", label: "수동 출고 완료", kind: "manual_ship"}]`. 명령 칸 키는 `"arm_ship"`.
  - `manualShipForm(s, pode) -> {podes: string[], pode, tripId, lines: string[]}` — `podes` = `s.robots` 가운데 `kind === "POD"`인 `robot_id`(받은 순서). `pode`가 고른 값(없으면 null). `tripId` = `s.trips`에서 `robot_id === pode`이고 끝나지 않은(`SHIPPED` · `PARTIAL` · `CANCELLED`가 아닌) 건. `lines` = 건이 있으면 `` `실은 건: ${tripId} · ${상태 글} → ${expect}` ``(expect: 그 건의 `qty_missing` 합 > 0 또는 `qty_placed` < `qty_ordered`면 `"일부 출고(PARTIAL) 예정"`, 아니면 `"출고(SHIPPED) 예정"`), 없으면 `"실은 건 없음 — Pode만 풂"`.
  - `canSend(form)`: `kind === "manual_ship"`이면 Pode를 골랐을 때만.
  - `sendPayload`: `manual_ship`이면 `body.robot_id = form.pode`(카드 키 `arm_ship`이 아님), `variant = {pode, tripId}`를 `startCommand`에 넘김.
  - `commandText(c)`: `c.command === "manual_ship"`이고 받음이면 진행 줄 — 건의 상태가 `SHIPPED`/`PARTIAL`이면 `` `${pode} 출고 반영됨, Pode 풀림은 현장 확인` ``, 그 밖 `` `${pode} 수동 출고 처리 중${tripId ? ` (${tripId})` : ""}` ``. 진행 줄은 `s`가 필요하므로 `commandView`에서 `s`를 넘겨 만든다.
- 문구(words.js, 설계 6장 그대로):
  - `COMMAND_LABEL.manual_ship = "수동 출고 완료"`
  - `CONFIRM_TEXT.manual_ship = { lines: ["바구니를 만지기 전에 출고 팔을 [락 해제]하거나 비상정지로 멈추고, 팔과 Pode가 멈췄는지 확인하세요.", "찬 바구니를 출고대로 옮기고 빈 바구니를 올린 뒤 누르세요."], check: null }`
  - 받음 글: `"접수됨, 출고 반영 뒤 Pode가 풀립니다"`. 거절은 기존 표시(`NOT_READY` · `ORDER_STATE` · `NOT_IMPLEMENTED` 문구가 없으면 더함).

- [ ] **Step 1: 실패하는 시험 쓰기** (`admin.test.js`, 기존 `snap` · `trip` 도움 함수)
  - `admin: 출고 팔 카드는 늘 [수동 출고 완료]` — `robots: [{robot_id: "arm_ship", fsm_state: "IDLE", kind: "ARM"}]` → `commandView(s, "arm_ship", "robot", "IDLE").buttons[0].command === "manual_ship"`; `"ERROR"`도 같음; `arm_left`는 이 버튼 없음.
  - `admin: 수동 출고 창 — 고른 Pode의 건과 예정 결과` — Pode 셋, `trip("T-12", "O-1", "TRANSPORTING", "pode2")` → `manualShipForm(s, "pode2")` = `{podes: ["pode1","pode2","pode3"], pode: "pode2", tripId: "T-12", lines: ["실은 건: T-12 · <TRANSPORTING 상태 글> → 출고(SHIPPED) 예정"]}`; `"pode1"` → `tripId: null`, `lines: ["실은 건 없음 — Pode만 풂"]`.
  - `admin: Pode를 고르기 전에는 보낼 수 없음` — `canSend({confirm, kind: "manual_ship", pode: null, ...}) === false`, 고르면 true.
  - `admin: 보낼 본문의 대상은 고른 Pode` — `sendPayload(s, {kind: "manual_ship", target: "robot", key: "arm_ship"}, {pode: "pode2"}, 3).body.robot_id === "pode2"`.
  - `admin: 진행 줄` — 받음 뒤 `commandView(...).text === "pode2 수동 출고 처리 중 (T-12)"`; `trip_changed`로 T-12가 `SHIPPED`가 되면 `"pode2 출고 반영됨, Pode 풀림은 현장 확인"`; 건 없이 받음 → `"pode1 수동 출고 처리 중"`.
  - `words.test.js`: `CONFIRM_TEXT.manual_ship.lines[0]`에 `"[락 해제]"`와 `"비상정지"`가 들어 있음.
  - `test_convert.py`: `test_robots_carry_the_kind` — `RobotStatus(robot_id="pode1", kind="POD")`, `RobotStatus(robot_id="arm_ship", kind="ARM")` → `robots(msg)`의 `kind`가 `"POD"` · `"ARM"`.

- [ ] **Step 2: 실패 확인** — 화면 명령과 브리지 `test_convert.py`. Expected: 새 시험 실패.

- [ ] **Step 3: 구현** — 위 Interfaces대로. `app.js`: `openConfirm`이 `kind === "manual_ship"`이면 `dlg-podes`에 라디오(이름 `dlg-pode`)를 `form.podes`로 그리고, 바꿀 때 `dlg.pode`를 두고 `dlg-lines`를 `[...form.lines, ...confirm.lines]`로 다시 그림. 보낸 뒤(잠김) 라디오 끔. 그림 꼴은 설계 6장 스케치.

- [ ] **Step 4: 통과 확인** — 화면 명령 실패 0, 브리지 전부 PASS.

- [ ] **Step 5: 커밋** (`convert.py`, 화면 네 파일, 시험 셋) — `feat(web): 출고 팔 카드 [수동 출고 완료] · Pode 고르기 창 · 진행 줄 (C-05)`

---

### Task 8: 문서

**Files:**
- Modify: `docs/설계/인터페이스_명세.md` 3.3 `/fleet/manual_ship` 줄: "fleet이 아직 열지 않음"을 지우고 처리 요약(주문 코어 끝 보고 → 브리지 답 승인 → Pode 풀기, `LATE_REPORT`도 풂 · central 안 보냄), 거절 사유에 `NOT_IMPLEMENTED`(주문 코어 없을 때) 더함. 명세 판 · 이력. contract는 바꾸지 않음(사유 값이 contract에 있으면 그대로).
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md` `admin_action` 동작 값에 `MANUAL_SHIP`, 마이그레이션 파일과 배포 순서(마이그레이션 → 브리지).
- Modify: `docs/설계/설계_검토_사항.md` Q-29에 "C-05에서 `LATE_REPORT` 답이면 central에 보내지 않게 고침(`report_queue`), [수동 출고 완료] 승인 대기 Pode는 풂(가안, 2026-12-10). 그 건은 브리지 `LATE_REPORT` 알림으로 남음" 한 줄, 판 · 이력.
- Modify: `pc/service_bridge/README.md` 관리 명령 표에 `manual_ship`(대상 Pode, `RobotCommand`).

- [ ] **Step 1: 고치기** — 위 네 곳.
- [ ] **Step 2: 확인** — `git diff --stat`로 네 파일만. 명세 · DB 문서가 있으므로 spec-reviewer와 decision-scout를 한 메시지에서 함께 돌리고, [위반]은 고치고 나머지는 사용자에게 보인 뒤 `--mark`.
- [ ] **Step 3: 커밋** — `docs(c05): 명세 3.3 · DB 설계 · Q-29 · 브리지 README에 [수동 출고 완료] 반영`

---

## 끝난 뒤

- 전체 시험: fleet_core · fleet_manager · 브리지 · 화면 네 명령 모두 통과.
- 설계 8장 합격 기준 대조: 1 · 3 · 4 · 5 · 6(Task 3 · 5), 2(fleet `AdminCommands.local` · 브리지 replay, Task 6 시험), 7(재고 예외 알림은 새 코드 없음 — 기존 `test_stock.py`의 `NEGATIVE_STOCK` · `STOCK_SHIP_FAILED` 시험이 그 경로를 지킴을 확인하고 PR 설명에 적음), 8(Task 6 마이그레이션), 9(기존 `test_manual_ship.py` 거절 시험), 10(Task 7), 11(전체 시험).
- PR 설명(사용자가 PR을 말할 때): 박정욱 님 리뷰 파일 목록, `design/db/` 공동 변경 · 배포 순서, F-21 회신 대기, 붙잡기 방법을 `mode_wait`와 같은 자리에 둔 까닭(새 goal · order 늘리기만 막고 하던 goal은 그대로).
