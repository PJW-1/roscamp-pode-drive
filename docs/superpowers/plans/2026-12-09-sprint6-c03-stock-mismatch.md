# C-03 재고 불일치 처리 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 담기 일시 중지 건을 관리자가 [담기 재개] · [보충 불가]로 끝내고, 재배정 대기를 화면에 보이며, 접수 · 고객 화면 재고를 가용으로 맞추고(PR ①), [보충 불가] 뒤 재고 반출을 등록하게 한다(PR ②).

**Architecture:** 주문 코어(`orchestrator.py`)가 `resume_fill`을 받아 재배정 대기 · 작업대 대기 두 길을 처리하고, 뺀 수를 `_carry_missing`과 모든 운반 건 보고에 실어 다시 묶을 때 뺀다. 브리지는 명령을 받아(`admin_action.payload`) `TripCommand.mark_missing`으로 보내고, 합쳐진 보고 전이 · 같은 상태 사유 변경 · 가용 계산(상품별 자문 잠금)을 맡는다. 관리자 웹은 판단을 `state.js` 순수 함수로 두고 `app.js`가 창을 그린다.

**Tech Stack:** Python 3(fleet_core 순수 파이썬, 브리지 FastAPI + psycopg 3 + PostgreSQL), ROS 2(fleet_manager 시험만), 바닐라 JS(ES 모듈, 헤드리스 시험).

**Spec:** `docs/superpowers/specs/2026-12-09-sprint6-c03-stock-mismatch-design.md` (승인 2026-12-09, `ae73a57`). 과제마다 설계의 해당 절을 함께 읽는다.

## Global Constraints

- 문서 · 주석 · 커밋 메시지 · 화면 글은 한국어. 사람 이름을 문서에 새로 쓰지 않는다(이미 있는 담당자 표기는 그대로).
- **contract · 메시지 형을 바꾸지 않는다.** `/fleet/resume_fill`(`TripCommand`, `mark_missing: OrderItem[]`)은 contract 0.9부터 있다.
- 재배정 대기 = `FILLING_PAUSE` + `robot_id` 빈 값. 새 상태 · 새 사유 코드를 만들지 않는다.
- 거절 코드: 대상이 맞지 않음 `ORDER_STATE`, 모르는 주문 `NOT_FOUND`, 뺀 수가 잘못됨 `INVALID_REQUEST`(명세 2.2 공통 코드).
- 팔 재시작 대기(`ASK_RESUME`) 거절 까닭 글: `팔 재시작 뒤 [복구]를 먼저 누르세요`.
- 인식 부족 사건: `EventOut("WARN", "RECOGNITION_SHORT", detail, robot)`. 이번 촬영의 모자란 수는 `missing`(DB `qty_missing`)에 넣지 않는다(U-13).
- 가용 = `stock_qty − Σ(끝나지 않은 운반 건의 qty_ordered − qty_missing)`. "끝나지 않은" = `transitions.TERMINAL` 밖(재배정 대기 · 보류 포함).
- 잠금 순서(SB-05, 예외 없음): 7001 공유 → orders → trip → 원장 행. 상품 잠금은 원장 행 단계에서 `product_id` 순으로 잡는다. **자문 잠금 `pg_advisory_xact_lock(7003, product_id)`을 쓰고 상품 줄 `FOR UPDATE`는 쓰지 않는다**(사용자 결정 2026-12-09: Q25-4로 G2 뒤 `product` 수정 권한이 없고 모든 행 잠금 절이 그 권한을 요구함). 공용 도우미 `stock.lock_products(conn, product_ids)`.
- 반출 사유: `LOST`(분실) · `DAMAGED`(파손) · `EXPIRED`(유통기한) · `OTHER`(기타). `INPUT_ERROR`는 화면에 넣지 않는다.
- 관리 명령 `action`: `mark_missing`이 비면 `RESUME_FILL`, 있으면 `MARK_MISSING`(DB CHECK에 이미 있음).
- **커밋:** 과제마다 커밋 전 훅 절차를 따른다. 커밋할 파일을 경로로 하나씩 `git add`(`git add -A` · `.` 금지) → 훅이 요구하면 `decision-scout`(문서 · 계획 · 남의 fleet 코드) · `spec-reviewer`(명세 · DB `.dbml` · `design/README.md`)를 돌리고 [확인 필요] · [사용자 결정 필요] · [담당자 협의 필요]를 컨트롤러에게 알림 → `bash /home/ane/dev_ws/roscamp-repo-2/.claude/hooks/precommit-review.sh --mark` → `git commit`(다른 명령과 `&&`로 묶지 않음). 커밋 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- **스테이징 금지(다른 작업 파일):** `docs/superpowers/plans/2026-12-08-comm-log.md`, `docs/superpowers/plans/2026-12-04-fill-placed-kinds.md`, `reports/로그_수집_서버/`, `reports/스프린트_6회차/개발요청_검토반영_보완안_2026-12-08.md`.
- DB 비밀번호 파일(`~/.pgpass`, `design/db/secrets/`)을 열지 않는다. DB 시험은 `service=` 접속 이름만 쓴다.
- push · PR · Jira 변경은 하지 않는다.
- 브랜치: `feat/sprint6-order-manage`(본 저장소 `/home/ane/dev_ws/roscamp-repo-2`). PR ①은 Task 1 ~ 9, PR ②는 Task 10 ~ 12. PR을 어떻게 자를지는 PR을 만들 때 사용자와 정한다.

**시험 명령 (저장소 뿌리에서)**

| 묶음 | 명령 |
|---|---|
| fleet_core | `PYTHONPATH=pc/fleet_core python3 -m pytest pc/fleet_core/test -q` |
| 브리지 | `IPONIC_DB_DSN=service=ifp_test ~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q` (DSN이 없으면 DB 시험은 건너뜀. 건너뛴 수를 보고에 적음) |
| DB | `IFP_PG_DSN=service=ifp_test_admin uv run --with pytest --with 'psycopg[binary]' pytest design/db/tests -q` |
| 웹 | `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` |
| fleet_manager | `source /opt/ros/*/setup.bash && source /tmp/claude-1000/s/559069494768/scratchpad/p0_ws/install/local_setup.bash && ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONPATH=pc/fleet_manager:pc/fleet_core python3 -m pytest pc/fleet_manager/test/test_node_admin.py -q` (설치 폴더가 없으면 건너뛰고 보고에 적음) |

## Review Focus

1. 같은 재배정 대기 건에 [보충 불가]를 두 번(다른 요청 번호) → 두 번째는 줄어든 남은 수로 검사되어 넘치면 `INVALID_REQUEST`. → Task 1 `test_second_mark_missing_beyond_the_remaining_is_invalid`.
2. 다시 묶인 주문이 또 0개 `RECOGNITION_ERROR`로 재배정 대기 → 앞서 뺀 수가 지워지지 않고 보고에 남음. → Task 2 `test_repark_keeps_the_marked_missing`.
3. 주문판에서 빠진(끝난 · 취소된) 재배정 대기 주문에 [담기 재개] → `NOT_FOUND`, 재배정 대기 · `_carry_missing`에 찌꺼기 없음. → Task 1 `test_resume_after_the_order_left_the_board_is_not_found`.
4. 가용 0인 상품을 고객이 담으려 함 → 고객 화면에서 품절로 보이고 담기 버튼이 꺼짐. → Task 7 `customer: 가용 0이면 품절`.
5. 화면 [보충 불가] 확인 창에서 남은 수가 0인 상품(다 담았거나 이미 못 담음) → 입력 칸 없이 "남은 0"으로만 보이고 합계에 들지 않음. → Task 7 `admin: 남은 0인 상품은 입력 칸 없음`.

---

## 파일 지도

| 파일 | 맡는 일 | 과제 |
|---|---|---|
| `pc/fleet_core/fleet_core/orders/orchestrator.py` | `resume_fill`, `_carry_missing`, 보고의 뺀 수, 치움 길, 0개 인식 부족 재배정 대기, `RECOGNITION_SHORT` | 1 · 2 |
| `pc/fleet_core/fleet_core/common/commands.py` | 거절 상수 `REJECT_INVALID_REQUEST = "INVALID_REQUEST"` | 1 |
| `pc/fleet_core/test/test_orders_resume_fill.py` (새) | 주문 코어 시험 | 1 · 2 |
| `pc/fleet_core/fleet_core/orders/pseudocode.md` | 새 갈래 설명 | 2 |
| `pc/fleet_manager/test/test_node_admin.py` | `resume_fill` 기대값 (박정욱 님 리뷰) | 1 |
| `design/db/order_db_extra.sql`, `design/db/migrate/2026-12-09-c03-trip-notify.sql` (새), `design/db/tests/test_notify.py` | 트리거 조건 · `pause_reason` | 3 |
| `pc/service_bridge/service_bridge/core/snapshot.py` | 스냅샷 운반 건 `pause_reason`, 재고 `available_qty` | 3 · 6 |
| `pc/service_bridge/service_bridge/core/transitions.py`, `core/reports.py` | `FILLING_PAUSE → ASSIGNED`, 같은 상태 사유 이력, 접수됨 `missing` | 4 |
| `core/admin_commands.py`, `ros/convert.py`, `ros/command_sender.py`, `web/app.py` | `resume_fill` 명령 | 5 |
| `core/stock.py`, `core/intake.py`, `web/app.py` | 가용 함수 · 접수 잠금 · 재고 다시 보내기 | 6 |
| `web/static/admin/state.js` · `app.js` · `index.html` · `style.css`, `common/words.js`, `customer/state.js`, `test/*.test.js` | 화면 | 7 · 12 |
| 문서(명세 · DB 설계 · 브리지 기술 조사 · 로드맵 · 개발 요청) | 설계 4-6 | 8 · 12 |
| `design/db/order_db.sql` · `order_db_extra.sql` · `order_db.dbml` · `migrate/2026-12-09-c03-stock-outbound.sql` (새) · `tests/test_ledger.py` | `LOST`, `request_id` | 10 |
| `core/stock.py`, `web/app.py`, `test/test_stock.py` · `test_web.py` | 반출 API | 11 |

---

## PR ① 주문 흐름

### Task 1: 주문 코어 `resume_fill` (설계 4-1 표 · 다시 묶기 · R3)

**Files:**
- Modify: `pc/fleet_core/fleet_core/orders/orchestrator.py` (`on_trip_command` ~458, `_park` ~528, `_report_received` ~564, `on_order_board` ~187, `_bind` ~799, `on_robot_removed` ~570)
- Modify: `pc/fleet_core/fleet_core/common/commands.py` (거절 상수)
- Create: `pc/fleet_core/test/test_orders_resume_fill.py`
- Modify: `pc/fleet_manager/test/test_node_admin.py:327-331`

**Interfaces:**
- Produces: `on_trip_command("resume_fill", trip_id, mark_missing: dict[str, int]) -> tuple[bool, str, str]`; `self._carry_missing: dict[str, dict[str, int]]`; `_report_received(order_id, missing: dict[str, int] | None = None)`; `_park(robot, reason: str = HOLD_ARM_FAULT)`(사유 인자는 Task 2가 씀).

- [ ] **Step 1: 실패하는 시험 쓰기** (`test_orders_resume_fill.py`, 도움 함수는 `test_orders_fill_ship`의 `make` · `filling` · `bound`를 가져다 씀. 재배정 대기 만들기는 `ArmFault` 뒤 `force_partial`로)

```python
def parked(order=OrderRecord("T-1", {"A": 2, "B": 1})):
    o = filling(order)
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.on_trip_command("force_partial", "T-1", {})
    o.take_output()
    return o

def test_resume_parked_reports_received_and_rebinds_full():
    o = parked()
    assert o.on_trip_command("resume_fill", "T-1", {}) == (True, "", "")
    assert o.take_output() == [ReportTripCmd("T-1", "", "RECEIVED", {}, {})]
    assert o.parked_orders() == []
    # 다음 배정: 새 _Bound, 원래 수로 담기 요청, FILLING 보고가 나감
    ...  # on_order_board → on_dispatch_result → step: ArmFillCmd(items={"A": 2, "B": 1}), ReportTripCmd FILLING

def test_mark_missing_on_parked_rebinds_with_less():
    o = parked()
    assert o.on_trip_command("resume_fill", "T-1", {"A": 1}) == (True, "", "")
    assert o.take_output() == [ReportTripCmd("T-1", "", "RECEIVED", {}, {"A": 1})]
    # 다시 묶은 뒤: ASSIGNED 보고 missing {"A": 1}, ArmFillCmd items {"A": 1, "B": 1}, 끝 보고 PARTIAL

def test_mark_missing_everything_on_parked_cancels_without_robot_commands():
    o = parked()
    assert o.on_trip_command("resume_fill", "T-1", {"A": 2, "B": 1}) == (True, "", "")
    assert o.take_output() == [ReportOrderCmd("T-1", "", "CANCELED", {}, {"A": 2, "B": 1},
                                              "nothing could be placed, missing {'A': 2, 'B': 1}")]
    assert "T-1" in o._final and o.parked_orders() == []

def test_resume_on_a_paused_robot_resets_the_arm_and_asks_again():
    # ArmFillResult(실패, PICK_FAILED) + ArmFillPaused → resume_fill {} → [ArmResetCmd("r1"), ReportTripCmd FILLING],
    # 다음 step이 남은 것으로 ArmFillCmd

def test_mark_missing_on_a_paused_robot_with_nothing_left_ships_partial():
    # A 1개 담음 뒤 일시 중지, mark {"A": 1, "B": 1} → _finish_fill: ArmResetCmd, DispatchCmd(OUTBOUND), TRANSPORTING 보고

def test_mark_missing_on_a_paused_robot_with_nothing_placed_cancels():
    # PICK_FAILED 0개 일시 중지, mark 전부 → CANCELED, ReleaseCmd

def test_resume_while_waiting_for_arm_recover_is_rejected():
    # ArmFillPaused 뒤 ArmFillPlaced → asked resume_wait
    assert o.on_trip_command("resume_fill", "T-1", {}) == (
        False, "ORDER_STATE", "팔 재시작 뒤 [복구]를 먼저 누르세요")

def test_mark_missing_beyond_the_remaining_is_invalid():
    assert parked().on_trip_command("resume_fill", "T-1", {"A": 3}) == (False, "INVALID_REQUEST", ANY)
    # 모르는 상품 {"Z": 1}, 0 · 음수 {"A": 0}도 INVALID_REQUEST

def test_second_mark_missing_beyond_the_remaining_is_invalid():
    # 작업대 대기에서 {"A": 1} 받음 → 다시 일시 중지 → {"A": 2}(남은 1) → INVALID_REQUEST

def test_resume_rejects_filling_held_and_unknown():
    # 담는 중 ORDER_STATE, 보류(HELD) ORDER_STATE, 모르는 주문 NOT_FOUND, 재배정 대기 두 번째 [담기 재개] ORDER_STATE

def test_resume_after_the_order_left_the_board_is_not_found():
    # 재배정 대기 → on_order_board([]) → resume_fill NOT_FOUND, _carry_missing 비어 있음

def test_rebound_robot_removed_before_first_fill_keeps_the_marked_missing():
    # R3: mark {"A": 1} → 다시 묶음 → on_robot_removed("r1") → ReportTripCmd RECEIVED missing {"A": 1},
    # 다음 배정의 ArmFillCmd items {"A": 1, "B": 1}

def test_assigned_report_carries_the_marked_missing():
    # 다시 묶을 때 ReportTripCmd(..., "ASSIGNED", {}, {"A": 1})
```

- [ ] **Step 2: 실패 확인** — `PYTHONPATH=pc/fleet_core python3 -m pytest pc/fleet_core/test/test_orders_resume_fill.py -q` → `NOT_IMPLEMENTED` 등으로 FAIL.

- [ ] **Step 3: 구현**
  - `commands.py`: `REJECT_INVALID_REQUEST = "INVALID_REQUEST"`.
  - `on_trip_command`가 `resume_fill`을 받음. 갈래 순서: 재배정 대기(`trip_id in self._parked`) → 로봇에 묶인 건(`asked == ASK_PAUSED` 받음, `ASK_RESUME` 위 까닭으로 거절, 그 밖 `ORDER_STATE`) → 주문판에만 있음 `ORDER_STATE` → `NOT_FOUND`. 뺀 수 검사는 갈래를 고른 뒤, 상태를 바꾸기 전에.
  - 남은 수 = `items − placed − missing`(`_remaining`). 재배정 대기는 `placed`가 늘 0.
  - 재배정 대기 꺼내기: `b = self._parked.pop(id)`; `missing = b.missing + mark`; 남은 것이 없으면 `_cancel_parked`와 같은 꼴의 CANCELED 끝 보고(`end_reason` 없음 → `report_queue`가 `NOTHING_TO_FILL`), 있으면 `self._carry_missing[id] = missing`, `_report_received(id, missing)`.
  - 작업대 대기: `b.missing += mark` → 남은 것이 있으면 `ArmResetCmd(robot)`, `rec.asked = ""`, `_report_trip(robot, TRIP_FILLING)`; 없으면 `_finish_fill(robot)`.
  - `_bind`: `missing=self._carry_missing.pop(order.order_id, {})`, ASSIGNED 보고에 `dict(missing)`.
  - `_park`: 보고 `missing`에 `dict(b.missing)`(빈 값 박기를 거둠).
  - `on_robot_removed` 담은 0개 길: `b.missing`이 있으면 `_carry_missing`에 되돌리고 `_report_received(id, b.missing)`.
  - `on_order_board`: `_carry_missing`도 주문판에 있는 id만 남김.
  - `take_parked`는 쓰지 않으면 지움(시험 · 호출처 확인).

- [ ] **Step 4: 통과 확인** — 같은 명령 → PASS. 이어서 fleet_core 전체.

- [ ] **Step 5: fleet_manager 시험 기대값** — `test_node_admin.py:328-331`: `resume_fill`, 모르는 주문 `O-1` → `(False, "NOT_FOUND")`, 보고 한 번. 주석에 "주문 코어가 받음(C-03)". 시험 이름의 "unknown_ones_are_not_implemented"는 나머지 셋 그대로라 두고, 위 표 명령으로 돌린다. 이 파일은 박정욱 님 영역이라 커밋 메시지에 "리뷰 부탁" 줄.

- [ ] **Step 6: 커밋** — `orchestrator.py`, `commands.py`, `test_orders_resume_fill.py`, `test_node_admin.py`. 메시지 `feat(orders): resume_fill — 재배정 대기 · 작업대 대기의 [담기 재개] · [보충 불가] (C-03)`.

### Task 2: 0개 인식 부족 → 재배정 대기 · `RECOGNITION_SHORT` (설계 4-1 아래 두 절)

**Files:**
- Modify: `pc/fleet_core/fleet_core/orders/orchestrator.py` (`ArmFillResult` · `ArmFillPaused` 처리 ~305-345, `_Bound`, 담기 요청 ~670)
- Modify: `pc/fleet_core/test/test_orders_resume_fill.py`
- Modify: `pc/fleet_core/fleet_core/orders/pseudocode.md`

**Interfaces:**
- Consumes: Task 1 `_park(robot, reason)`.
- Produces: `_Bound.asked_items: dict[str, int]`(이번 담기 목표로 요청한 수. 이름은 구현자가 바꿔도 됨).

- [ ] **Step 1: 실패하는 시험**

```python
def test_recognition_error_with_nothing_placed_parks_the_order():
    o = filling(OrderRecord("T-1", {"A": 2}))
    o.on_arm_report(ArmFillResult("r1", False, {}, reason="RECOGNITION_ERROR", missing={"A": 1}))
    o.on_arm_report(ArmFillPaused("r1", "workcell", "RECOGNITION_ERROR", ""))
    out = o.take_output()
    assert ReportTripCmd("T-1", "", "FILLING_PAUSE", {}, {}, "RECOGNITION_ERROR") in out
    assert ArmResetCmd("r1") in out and ReleaseCmd("r1") in out
    assert o.parked_orders() == ["T-1"]

def test_recognition_error_after_something_placed_waits_at_the_station():
    # A 1개 진행 뒤 같은 결과 → ReportTripCmd("T-1", "r1", "FILLING_PAUSE", {"A": 1}, {}, "RECOGNITION_ERROR"), ReleaseCmd 없음

def test_pick_failed_with_nothing_placed_waits_at_the_station():
    # 사유 PICK_FAILED 0개 → 로봇 r1 그대로, 재배정 대기 아님

def test_recognition_short_event_lists_need_and_short():
    # 0개 · 1개 이상 모두: EventOut("WARN", "RECOGNITION_SHORT", "T-1: need A=2, short A=1", "r1")
    # 성공 결과 · 다른 사유에는 사건 없음

def test_repark_keeps_the_marked_missing():
    # parked → mark {"B": 1} → 다시 묶음 → 0개 RECOGNITION_ERROR → FILLING_PAUSE 보고 missing {"B": 1},
    # 다시 [담기 재개] → RECEIVED missing {"B": 1}
```

- [ ] **Step 2: 실패 확인** — 이 파일만 돌려 FAIL.
- [ ] **Step 3: 구현**
  - 담기 요청 때 `b.asked_items = dict(remaining)`.
  - `ArmFillResult` 실패 · `RECOGNITION_ERROR`: `short = report.missing`, 사건 `detail = f"{order_id}: need {k=v, …}, short {k=v, …}"`(품목 이름순, 위 시험 꼴).
  - `ArmFillPaused`: 사유 `RECOGNITION_ERROR`이고 `sum(placed) + sum(progress) == 0`이면 `_park(robot, "RECOGNITION_ERROR")`, 아니면 지금 길. `_park`는 `rec.held`가 빈 경우에도 맞게(보류 목록에 없어도 됨). `_park`의 `ArmResetCmd`는 그대로 냄(설계 4-1 "꼭 필요한 까닭").
- [ ] **Step 4: 통과 확인** — fleet_core 전체 PASS.
- [ ] **Step 5: `pseudocode.md`** — `resume_fill` 두 갈래, `_carry_missing`, 0개 인식 부족 재배정 대기, `RECOGNITION_SHORT`, 모든 보고의 뺀 수. 머리 고침 날짜.
- [ ] **Step 6: 커밋** — 세 파일. `feat(orders): 0개 인식 부족 재배정 대기 · RECOGNITION_SHORT 사건 (C-03)`.

### Task 3: DB 화면 사건 — 트리거 조건 · `pause_reason` (설계 4-4 ①, R5)

**Files:**
- Modify: `design/db/order_db_extra.sql` (`fn_notify_change` ~419-468)
- Create: `design/db/migrate/2026-12-09-c03-trip-notify.sql`
- Modify: `design/db/tests/test_notify.py`, `design/db/README.md`(`migrate/` 줄)
- Modify: `pc/service_bridge/service_bridge/core/snapshot.py`(운반 건 읽기에 `pause_reason`), `pc/service_bridge/test/test_snapshot_events.py`

**Interfaces:**
- Produces: `trip_changed` 자료와 스냅샷 운반 건에 `pause_reason`(문자열 또는 없음. `FILLING_PAUSE`일 때 마지막 이력 사유).

- [ ] **Step 1: 실패하는 시험** (`test_notify.py`)
  - `test_trip_robot_only_change_notifies`: `FILLING_PAUSE`에서 `robot_id`만 NULL로 → `trip_changed` 한 줄.
  - `test_trip_report_number_only_change_notifies`: 같은 상태 · 같은 로봇에서 `report_n`만 올림 → 한 줄.
  - `test_trip_unrelated_update_does_not_notify`: 그 밖의 칸(예: `central_acked_at`)만 바꿈 → 사건 없음.
  - `test_trip_changed_carries_pause_reason_only_while_paused`: 기존 `hold_reason` 시험과 같은 꼴.
- [ ] **Step 2: 실패 확인** — DB 시험 명령.
- [ ] **Step 3: 구현** — `IF TG_OP = 'UPDATE' AND NEW.status IS NOT DISTINCT FROM OLD.status` 조건을 운반 건에서는 `status` · `robot_id` · `report_epoch` · `report_n` 넷이 모두 같을 때만 건너뛰게 바꿈. `pause_reason`은 `hold_reason`과 같은 하위 질의. 마이그레이션은 `CREATE OR REPLACE FUNCTION` 하나(데이터 그대로). 스냅샷 운반 건에도 같은 칸.
- [ ] **Step 4: 통과 확인** — DB 시험 · 브리지 시험.
- [ ] **Step 5: 커밋** — 위 파일들. `feat(db): 운반 건 화면 사건 조건(로봇 · 보고 번호) · pause_reason (C-03)`. `design/README.md`가 아니라 `design/db/README.md`라 spec-reviewer 대상인지 훅 안내를 따름.

### Task 4: 브리지 보고 반영 — 합쳐진 보고 · 같은 상태 사유 (설계 4-3 보고 반영, R1 · R5)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/transitions.py` (`_ALLOWED["FILLING_PAUSE"]`, `rejection`)
- Modify: `pc/service_bridge/service_bridge/core/reports.py` (~55-125)
- Test: `pc/service_bridge/test/test_transitions.py`, `test_reports.py`

**Interfaces:**
- Produces: `rejection(prev: str, new: str, reason: str, robot_id: str, cur_robot: str = "") -> str`. `cur_robot` = DB 운반 건의 지금 `robot_id`(NULL이면 "").

- [ ] **Step 1: 실패하는 시험**
  - `test_transitions.py`: `rejection("FILLING_PAUSE", "ASSIGNED", "", "r2", cur_robot="") == ""`, `cur_robot="r1"`이면 `"NOT_ALLOWED"`. 기존 HELD 두 규칙은 그대로.
  - `test_reports.py`(DB): ① 재배정 대기 건에 배정됨 보고(로봇 r2, `missing {"A": 1}`) → 반영, `robot_id = r2`, `qty_missing` 1. ② 재배정 대기 건에 담는 중 보고(배정됨까지 합쳐짐) → 반영. ③ 로봇 있는 일시 중지에 배정됨 → `LATE_REPORT(NOT_ALLOWED)`. ④ 같은 상태 `FILLING_PAUSE`에서 사유만 `PICK_FAILED → RECOGNITION_ERROR` → 이력 한 줄(`from = to = FILLING_PAUSE`), 같은 사유면 이력 없음. ⑤ 접수됨 보고에 실린 `missing`이 `qty_missing`에 남음.
- [ ] **Step 2: 실패 확인** — 브리지 시험 명령(DB DSN 포함).
- [ ] **Step 3: 구현** — `_ALLOWED["FILLING_PAUSE"]`에 `"ASSIGNED"`. `rejection`에 "`FILLING_PAUSE → ASSIGNED`는 `cur_robot == ""`일 때만" 규칙(순서: 표 → HELD 두 규칙 → 이것). `reports.py`는 `FOR UPDATE` 읽기에 `robot_id`를 더해 넘김. 같은 상태 갈래: `rep.reason`이 있고 마지막 이력 사유와 다르면 이력 한 줄.
- [ ] **Step 4: 통과 확인** — 브리지 전체.
- [ ] **Step 5: 커밋** — `fix(bridge): 재배정 대기에서 합쳐진 배정 보고 · 같은 상태 사유 이력 (C-03 R1 · R5)`.

### Task 5: 브리지 `resume_fill` 명령 (설계 4-3 관리 명령)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/admin_commands.py`, `core/types.py`(`AdminCommandIn`)
- Modify: `pc/service_bridge/service_bridge/ros/convert.py:85-90`, `ros/command_sender.py:222`
- Modify: `pc/service_bridge/service_bridge/web/app.py` (`_CommandBody` ~123, `post_admin_command` ~324)
- Test: `test_admin_commands.py`, `test_convert.py`, `test_command_sender.py`, `test_web.py`

**Interfaces:**
- Produces: `AdminCommandIn.mark_missing: dict[str, int] = {}`(kind → 수); `SendItem.mark_missing: dict[str, int]`; `command_request(srv, request_id, target, mark_missing: dict[str, int] | None = None)`; 웹 본문 `mark_missing: list[{product_id: int, qty: int}] | None`.

- [ ] **Step 1: 실패하는 시험**
  - `test_web.py`: `POST /api/admin/commands/resume_fill` 본문 `{account_id, trip_id, mark_missing: [{product_id: 1, qty: 1}]}` → 202, `admin_action.action == "MARK_MISSING"`, `payload.mark_missing == {"<kind>": 1}`; 빈 목록 · 없음 → `RESUME_FILL`; `force_partial`에 `mark_missing` → 400 `BAD_REQUEST`; 모르는 `product_id` → 422 `UNKNOWN_PRODUCT`; `qty < 1` → 400; 같은 키 다른 `mark_missing` → 409.
  - `test_admin_commands.py`: `pending_sends`가 `RESUME_FILL` · `MARK_MISSING` 두 행을 `command == "resume_fill"`, `mark_missing`과 함께 돌려줌.
  - `test_convert.py`: `command_request("TripCommand", "R", "T-1", {"a": 1})` → `mark_missing == [OrderItem(kind="a", count=1)]`; 인자 없으면 빈 목록.
- [ ] **Step 2: 실패 확인.**
- [ ] **Step 3: 구현** — `CommandSpec`에 `actions: tuple[str, ...]`(첫째가 기본)과 고르는 함수 하나(예: `action_of(command, mark_missing) -> str`). `_COMMAND_OF_ACTION`은 모든 `actions`를 펼쳐 만듦. 접수 때 `product_id`를 `kind`로 바꿔(`product` 표) `payload.mark_missing`에 저장, 다시 온 요청 비교에 포함. 범위 검사는 하지 않음(주문 코어 몫). 보낼 때 `payload`에서 읽어 `command_request`에 넘김.
- [ ] **Step 4: 통과 확인** — 브리지 전체.
- [ ] **Step 5: 커밋** — `feat(bridge): resume_fill 관리 명령 · mark_missing (C-03)`.

### Task 6: 가용 재고 — 접수 잠금 · 재고 메시지 (설계 4-3 접수 · 가용, R2)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/stock.py` (새 함수), `core/intake.py` (`_place` ~95-150), `core/snapshot.py` (`stock` ~37)
- Modify: `pc/service_bridge/service_bridge/web/app.py` (`on_seq` ~173, `_send_stock` ~311)
- Test: `test_stock.py`, `test_intake.py`, `test_snapshot_events.py`, `test_web.py`

**Interfaces:**
- Produces: `stock.available(conn, product_ids: Sequence[int] | None = None) -> dict[int, int]`(잠금 없이 계산만. 잠금은 부르는 쪽); `snapshot.stock()` 품목에 `available_qty`.

- [ ] **Step 1: 실패하는 시험**
  - `test_stock.py`: 재고 10, 끝나지 않은 운반 건 8(그중 `qty_missing` 2) → 가용 4; 끝난 건 · 취소 건은 세지 않음; 재배정 대기 · 보류는 셈.
  - `test_intake.py`: 재고 10 · 잡힌 8에 3개 주문 → 422, 거절 본문 품목 가용 2; 2개는 통과. **동시 두 연결**: 가용 3에 2개 주문 둘을 두 트랜잭션으로 겹쳐 넣으면(첫째 커밋 전 둘째 시작) 하나만 통과.
  - `test_snapshot_events.py`: 스냅샷 · `stock` 메시지에 `available_qty`.
  - `test_web.py`: `trip_changed` 사건 뒤 관리자 · 고객에 `stock` 메시지가 감(가용 변경 반영).
- [ ] **Step 2: 실패 확인.**
- [ ] **Step 3: 구현** — 접수 순서: 7001 공유 → 키 확인 → 계정 · 상품 · 한도(재고 비교는 여기서 하지 않음) → 주문 · 운반 건 넣기 → `stock.lock_products()`(자문 잠금, 처음 안의 `FOR UPDATE`에서 바꿈) → `available()`(방금 넣은 것 포함) → 어느 상품이든 < 0이면 `_Rollback(PlaceError(422, …, short))`, 본문 `stock_qty` 자리에 `가용 + 이번 주문 수`. `LOW_STOCK` 알림 세기(`_count_low_stock`)는 거절 뒤 지금처럼. 웹: `on_seq`에서 `event_type == "trip_changed"`면 `_send_stock`을 비동기로 부름(같은 틱 여러 사건은 한 번으로 묶어도 됨).
- [ ] **Step 4: 통과 확인** — 브리지 전체.
- [ ] **Step 5: 커밋** — `feat(bridge): 가용 재고 — 접수 상품별 자문 잠금 · available_qty · 다시 보내기 (C-03 R2)`.

### Task 7: 관리자 · 고객 화면 (설계 4-5, 반출 창 제외)

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/static/admin/state.js`, `admin/app.js`, `admin/index.html`, `admin/style.css`, `common/words.js`, `customer/state.js`
- Test: `web/static/test/admin.test.js`, `customer.test.js`, `words.test.js`

**Interfaces:**
- Consumes: Task 3 `pause_reason`, Task 5 웹 본문 `mark_missing`, Task 6 `available_qty`, `/fleet/robots` 팔 줄(`robot_id`, `fault`, `trip_id`).
- Produces (`state.js` 순수 함수): `tripButtons(s, card) -> [{command, label, kind}]`; `remainingOf(trip) -> [{productId, name, remaining}]`; `markMissingForm(s, tripId, inputs: {productId: n}) -> {rows, total, valid, preview}`; `canSend(form) -> bool`(C-04 확인 상자 포함); `confirmOf(command, card) -> {lines, check|null}`.

- [ ] **Step 1: 실패하는 시험** (`admin.test.js` 등, 기존 `test` · `eq` 틀)
  - `admin: 재배정 대기 카드` — 로봇 없는 `FILLING_PAUSE` → 글 "재배정 대기 · Pode 풀림", `pause_reason` "인식 오류", 버튼 [담기 재개] · [보충 불가].
  - `admin: 작업대 대기 카드` — 로봇 있음 → "담기 일시 중지 · pode_2 작업대 대기".
  - `admin: 팔 상태 모름 버튼` — `FILLING` + `robots`에 `{robot_id: "arm_left", fault: "COMM_LOST", trip_id: 같은 건}` → [일부 출고 강제 처리]; 다른 건이면 없음; `fault: "NONE"`이면 없음.
  - `admin: [보충 불가] 검사` — 기본 0 → `valid false`; 남은 수 초과 → false; 합계 ≥ 1 · 범위 안 → true.
  - `admin: 남은 0인 상품은 입력 칸 없음`(Review Focus 5).
  - `admin: 보낸 뒤 글 세 갈래` — "멘토스 2 · 초코바 1 다시 배정해 담음" / 작업대 대기면 "… 마저 담음" / "담을 것이 없어 주문이 취소됩니다(결품)." / "담은 만큼 출고합니다(일부 출고)."
  - `admin: [담기 재개] 글` — 재배정 대기면 "접수됨으로 돌아가 다시 배정됩니다." 포함, `ARM_FAULT`면 "팔을 복구한 뒤 누르세요." 포함, 확인 상자 없음.
  - `admin: canSend` — `force_partial` 확인 상자 체크 전 false, 뒤 true(C-04 넘긴 시험).
  - `admin: 재고 줄 가용` — "미니멘토스 12 (가용 2)", 같으면 "미니멘토스 12".
  - `customer: 가용으로 상한` · `customer: 가용 0이면 품절`(Review Focus 4) · `customer: available_qty 없으면 stock_qty`.
  - `words: pause 사유 글` — `RECOGNITION_ERROR` "인식 오류", `PICK_FAILED` "집기 실패", `OUT_OF_STOCK` "결품", `ARM_FAULT` "팔 장애", 모르는 값은 그대로.
- [ ] **Step 2: 실패 확인** — 웹 시험 명령.
- [ ] **Step 3: 구현** — 위 순수 함수와 `words.js`(`COMMAND_LABEL.resume_fill` "담기 재개", 보충 불가 버튼 글 "보충 불가", `PAUSE_REASON_TEXT`, 확인 창 글). `commandView`의 `COMMAND_OF[kind]` 하나를 `tripButtons`로 바꿈(두 버튼은 같은 `commands[trip_id]` 칸, 보내는 중이면 둘 다 꺼짐). `app.js`: 버튼 → 창(확인 상자 창 · 수량 창), `sendCommand`가 `mark_missing`(상품 id · 수)을 본문에 실음, 막기는 `canSend`. [보충 불가] 결과 ACCEPTED 뒤 안내 한 줄 "DB 재고가 실제보다 많으면 반출로 바로잡으세요(재고 화면 준비 중)"(Task 12가 반출 창으로 바꿈). 고객 `stockOf` · 목록 · 장바구니 줄이기가 `available_qty ?? stock_qty`.
- [ ] **Step 4: 통과 확인** — 웹 시험 전체. 데모 화면(`?demo=`)에 재배정 대기 장면이 있으면 눈으로 한 번 확인하고 보고에 적음(없으면 적지 않음).
- [ ] **Step 5: 커밋** — `feat(web): [담기 재개] · [보충 불가] · 재배정 대기 표시 · 팔 상태 모름 버튼 · 가용 재고 (C-03)`.

### Task 8: 문서 (설계 4-6 ①)

**Files:**
- Modify: `docs/설계/인터페이스_명세.md`(v0.13: 3.3 `resume_fill` 줄, 4.4 `TripCommand` 주석, 5장 "담기 멈춤", 판 이력)
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md`(트리거 · `pause_reason` · 잠금 순서 한 줄 · 접수 가용, 고침 날짜)
- Modify: `docs/설계/서비스_브리지_기술_조사.md`(관리 명령 표 `resume_fill`, 합쳐진 보고 전이)
- Modify: `reports/스프린트_6회차/주문-운영-로드맵.md`(C-03 줄 · 줄 B, 판 올림)
- Modify: `reports/스프린트_6회차/개발요청_Phody_시험모드_2026-12-07_사람용.md` · `_AI용.md` 7-4, `개발요청_fleet_시험모드_재시작복구_2026-12-07_사람용.md` · `_AI용.md` 7장(설계 4-6 표의 고칠 글, 판 올림)

- [ ] **Step 1:** 설계 4-6 표대로 고침. 명세는 contract 변경 없음을 판 이력에 적음. 개발 요청 문서는 "주문판 items를 줄여 보냄" → "주문 코어가 뺀 수를 지니고 다시 묶을 때 뺌(주문판 그대로)", 인식 부족 · 재고 부족 화면 알림 → C-09a.
  - **SB-05 해석 주석(사용자 확인 2026-12-09):** SB-05 결정 본문은 고치지 않는다. 주문 DB 설계 "잠금 순서"와 브리지 조사 SB-05 줄에 "해석: 접수 · 반출의 상품별 자문 잠금 `(7003, product_id)` = 원장 행 단계, `product_id` 순(C-03). `FOR UPDATE`를 쓰지 않는 까닭(Q25-4)도 함께. 주문 DB 설계 잠금 표(7001 · 7002 행이 있는 곳)에 7003 행(두 정수 키 `(7003, product_id)`, 상품별 · 배타, 접수 · 반출, 막는 것은 접수와 반출의 겹침)을 더함" 한 줄을 더한다.
  - **계획이 더한 구현 세부(사용자 확인 2026-12-09):** 명세 · 브리지 조사에 적는다 — 코어 상수 `REJECT_INVALID_REQUEST`, 관리 명령 오류 `422 UNKNOWN_PRODUCT` · `qty < 1`은 `400`. (반출 응답 `available_qty` · `GET /api/admin/stock/available`은 Task 12 문서 단계에서.)
  - 로드맵은 "초안 판 올림"으로만 표기하고 C-03 줄을 확정으로 적지 않는다.
- [ ] **Step 2:** `grep -n "주문판 \`items\`" reports/스프린트_6회차/*.md`로 옛 문구가 남지 않았는지 확인.
- [ ] **Step 2-1: 알림 초안** — 신초희 님(Phody 개발 요청 판 올림, PR ① 뒤 RQ-H6 켜도 됨) · 박정욱 님(fleet 개발 요청 판 올림, `commands.py` 상수 한 줄, `test_node_admin.py` 기대값 변경 리뷰, `resume_fill` 연결 확인)께 보낼 알림 글 초안을 `참고사항/`(gitignore)에 만든다. 보내기는 사용자가 한다.
- [ ] **Step 3: 커밋** — 훅이 요구하는 `spec-reviewer`(명세) · `decision-scout`(문서) 결과를 컨트롤러에게 알린 뒤. `docs: C-03 반영 — 명세 v0.13 · DB 설계 · 브리지 조사 · 로드맵 · 개발 요청`.

### Task 9: PR ① 전체 확인

- [ ] **Step 1:** 위 시험 명령 다섯 묶음을 모두 돌려 수를 적음(건너뛴 것 포함).
- [ ] **Step 2: 가짜 fleet 끝까지 (할 수 있으면)** — 가짜 양팔에 0개 `RECOGNITION_ERROR`를 내는 키(`hide_kind`, fleet RQ-F4)가 있으면: 재배정 대기 → [담기 재개] → 다시 배정되어 다 담음을 확인. 없으면 "키 없음, C-20 실물 확인으로 넘김"을 보고에 적음(설계 5장 끝).
- [ ] **Step 3:** `git status --short`로 스테이징 금지 파일이 커밋에 들어가지 않았는지 확인.

---

## PR ② 재고 반출

### Task 10: DB — `LOST` · `stock_ledger.request_id` (설계 4-4 ②)

**Files:**
- Modify: `design/db/order_db_extra.sql:94`(`ck_stock_ledger_outbound` 사유에 `'LOST'`), `design/db/order_db.sql`(`stock_ledger.request_id text UNIQUE`, `reason` 주석), `design/db/order_db.dbml`
- Create: `design/db/migrate/2026-12-09-c03-stock-outbound.sql`
- Modify: `design/db/tests/test_ledger.py`, `design/db/README.md`, `docs/superpowers/specs/2026-11-18-order-db-design.md` 4.3

- [ ] **Step 1: 실패하는 시험** — `OUTBOUND` + `LOST` 넣기 성공; `INBOUND` + `LOST` 실패; 같은 `request_id` 두 줄 실패(UNIQUE); `request_id` NULL 두 줄은 됨.
- [ ] **Step 2: 실패 확인** — DB 시험 명령.
- [ ] **Step 3: 구현** — CHECK 다시 만들기(`DROP CONSTRAINT` · `ADD CONSTRAINT`)와 컬럼 더하기를 마이그레이션에 같이. `.dbml`과 `order_db.sql`이 같은 칸을 갖게.
- [ ] **Step 4: 통과 확인.**
- [ ] **Step 5: 커밋** — `spec-reviewer`(`.dbml`) 결과 확인 뒤. `feat(db): 반출 사유 LOST · 원장 request_id (C-03 ②)`.

### Task 11: 브리지 반출 API (설계 4-3 재고 반출, R2)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/stock.py`(새 `outbound()`), `core/types.py`, `web/app.py`(새 경로)
- Test: `test_stock.py`, `test_web.py`

**Interfaces:**
- Consumes: Task 6 `available()`.
- Produces: `POST /api/admin/stock/outbound`(헤더 `Idempotency-Key` 필수, 본문 `{account_id, product_id, qty, reason, note, trip_id?}`) → 200 `{ledger_id, stock_qty, available_qty}`; `GET /api/admin/stock/available?product_id=…` → `{product_id, stock_qty, available_qty}`(창이 다시 읽을 때).

- [ ] **Step 1: 실패하는 시험**
  - 성공: 원장 한 줄(`OUTBOUND`, `change_qty = −qty`, `reason`, `account_id`, `note`가 `"T-… 보충 불가: …"`로 시작(`trip_id`가 있을 때)), `stock_qty` 줄어듦, `stock` 메시지 감.
  - 같은 키 · 같은 본문 두 번 → 한 줄, 같은 답. 같은 키 · 다른 본문 → 409.
  - 가용 초과 → 422 `OVER_AVAILABLE`(본문에 가용). 재고가 0 아래로 감(`ck_stock_ledger_qty_after`) → 422 `STOCK_SHORT`(설계 4-3). 마감 중 → 409 `CLOSING`. 사유 `INPUT_ERROR` · 모르는 값 → 400. 역할 없음 → 403. 키 없음 → 400.
  - **동시:** 가용 3에 반출 2와 주문 2를 두 연결로 겹쳐 넣으면 하나만 통과.
- [ ] **Step 2: 실패 확인.**
- [ ] **Step 3: 구현** — 한 트랜잭션: 7001 공유 → 키 확인(`stock_ledger.request_id`) → `stock.lock_products()`(Task 6 자문 잠금) → `available()` → 원장 넣기. 오류는 제약 이름 · `check_violation` 문구로 가림(접수의 `BUSY_ERRORS` · `ApiError` 틀을 따름).
- [ ] **Step 4: 통과 확인** — 브리지 전체.
- [ ] **Step 5: 커밋** — `feat(bridge): 재고 반출 API (C-03 ②)`.

### Task 12: 반출 창 · 문서 (설계 4-5 반출 창, R4, 4-6 ②)

**Files:**
- Modify: `web/static/admin/state.js` · `app.js` · `index.html` · `style.css`, `common/words.js`, `test/admin.test.js`
- Modify: `docs/설계/서비스_브리지_기술_조사.md`(반출 API), `docs/superpowers/specs/2026-11-18-order-db-design.md`(반출 API)

**Interfaces:**
- Consumes: Task 11 두 경로, Task 7 `markMissingForm` 결과(뺀 상품 · 수).
- Produces: `outboundForm(s, {tripId|null, products, sentMissing}) -> {rows, ready, valid}`; `outboundReady(s, tripId, sentMissing) -> bool`(R4).

- [ ] **Step 1: 실패하는 시험**
  - `admin: 반출 창은 뺀 수 반영 뒤 켜짐` — `sentMissing {1: 1}`, 운반 건 `qty_missing` 0이면 `ready false`, `trip_changed`로 1이 되면 true, 운반 건이 끝 상태면 true.
  - `admin: 반출 줄 검사` — 뺄 수 빈 값 · 0 · 가용 초과 → 무효, 1 ~ 가용 → 유효. 사유 목록 넷(분실 · 파손 · 유통기한 · 기타), 값 `LOST` · `DAMAGED` · `EXPIRED` · `OTHER`.
  - `admin: 재고 줄에서 연 반출 창` — 상품 고르는 줄 하나, `ready true`.
- [ ] **Step 2: 실패 확인.**
- [ ] **Step 3: 구현** — Task 7의 안내 한 줄을 반출 창 열기로 바꿈. 창 글은 설계 4-5 스케치대로("실제로 없는 상품이면 DB 재고를 빼 주세요." · "창고에서 구할 수 있었던 경우라면 [건너뛰기]를 누르세요." · "진행 중 주문이 잡은 수는 출고 때 빠지므로 빼지 마세요."). `ready`가 되면 `GET …/available`로 가용을 다시 읽고 [반출 등록]을 켬. 30초 안에 안 되면 [다시 읽기]. 상품마다 새 `Idempotency-Key`로 따로 보내고 줄마다 결과. 재고 줄에 [반출] 버튼.
- [ ] **Step 4: 통과 확인** — 웹 시험 전체.
- [ ] **Step 5: 문서** — 브리지 조사 · DB 설계에 반출 API.
- [ ] **Step 6: 커밋** — `feat(web): 재고 반출 창 (C-03 ②)` (문서는 같은 커밋이나 따로, 훅 안내대로).
