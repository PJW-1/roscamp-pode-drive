# 스프린트 5 #4 강제 종료 주문 쪽 · #6 출고 재고 빼기 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Phody의 개발자 강제 종료(`OPERATOR_ABORT`)를 주문 코어 · 보고 큐 · 브리지 · DB가 받아 운반 건을 `CANCELLED`/`PARTIAL`로 끝내고, 운반 건이 SHIPPED · PARTIAL이 될 때 브리지가 재고를 0까지만 뺀다(모자라면 `NEGATIVE_STOCK`).

**Architecture:** fleet 쪽은 주문 코어(`orchestrator.py`)가 강제 종료 표시를 운반 건 기록에 두고 끝 보고(`ReportOrderCmd.end_reason`)에 사유를 싣고, 보고 큐가 그 사유를 `ReportTrip`에 옮긴다. 브리지는 `apply_report`가 끝 상태로 바뀌는 같은 트랜잭션에서 새 모듈 `core/stock.py`의 `ship_stock`을 불러 상품마다 SAVEPOINT로 원장 `SHIP` 줄을 쓴다. 가짜 작업대에 강제 종료 고장 종류를 더해 시나리오로 돌린다.

**Tech Stack:** Python 3.12, ROS 2 Jazzy(rclpy, colcon), pytest, PostgreSQL 16 + psycopg 3(`psycopg_pool`).

**Spec:** `docs/superpowers/specs/2026-12-02-sprint5-operator-abort-ship-stock-design.md` (이하 "설계"). 실행자는 계획과 설계를 함께 읽는다.

## Global Constraints

- 문서 · 주석 · 커밋 메시지는 한국어. 코드 이름은 기존 파일의 영어 이름 규칙을 따른다.
- 커밋 메시지 끝: `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`
- 브랜치 `feat/sprint5-order-manage`에서 작업. 푸시 · PR · 브랜치 생성은 하지 않는다.
- `design/db/secrets/`, `~/.pgpass`는 열지도 출력하지도 않는다. `tools/net/net_ds.sh`의 로컬 변경은 커밋하지 않는다.
- 인터페이스(`interfaces/`, `contract.yaml`, `.msg/.srv/.action`)는 바꾸지 않는다(설계 5.2).
- 사유 값은 정확히 `"OPERATOR_ABORT"`. 보고 큐의 취소 기본 사유는 `"NOTHING_TO_FILL"` 그대로.
- 원장(`stock_ledger`)에는 `INSERT ... ON CONFLICT`를 쓰지 않는다(설계 3장). 상품은 `product_id` 오름차순으로 처리한다.
- 상품 행에 `FOR UPDATE`를 걸지 않는다(설계 3장, G2 뒤에도 돌게).
- 시험 실행:
  - fleet: `cd pc/fleet_core && python3 -m pytest -q` / fleet_manager ROS 시험은 `FLEET_DOMAIN_ID=66 FLEET_LOCAL=1 source tools/net/net_ds.sh` 뒤 `cd pc/fleet_manager && python3 -m pytest -q`
  - 브리지 · DB: compose DB를 켠 뒤 `export IPONIC_DB_DSN=service=ifp_test IFP_PG_DSN=service=ifp_test_admin` 그리고 `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q`, `~/venv/iponic/bin/python -m pytest design/db/tests -q` (`design/db/README.md` · `docs/개발_규칙.md`)
  - 브리지 시험은 다른 작업 폴더의 브리지 시험과 동시에 돌리지 않는다(`conftest.py`가 `sb_tmpl`을 지우고 다시 만듦).
  - 가짜 로봇: colcon 빌드 뒤 `FLEET_DOMAIN_ID=67 FLEET_LOCAL=1 source tools/net/net_ds.sh` 그리고 `python3 -m pytest sim/fake_robots/test -q`
- `pc/fleet_core/fleet_core/arm/` 파일(박정욱 님)은 고치지 않는다.

## Review Focus

1. **시간 초과 뒤 늦게 온 강제 종료 결과**: 같은 처리에서 `ArmFillResult(OPERATOR_ABORT)` 다음 `ArmFault`가 온다 → 운반 건은 HELD, 강제 종료 표시와 `missing`은 표시 전으로 되돌아가야 한다. 시험: Task 1 `test_an_operator_abort_after_the_timeout_leaves_the_order_as_before`.
2. **같은 끝 보고를 다시 보냄**(같은 번호 · 더 큰 번호): 재고가 두 번 빠지거나 `NEGATIVE_STOCK`이 두 번 열리면 안 된다. 시험: Task 4 `test_resent_final_report_does_not_ship_twice`, `test_negative_stock_alert_once_on_resend`.
3. **재고 0인 상품의 출고**: `change_qty <> 0` 제약 때문에 줄을 넣지 않고 알림만, 상태는 저장. 시험: Task 4 `test_ship_with_zero_stock_writes_no_row_but_alerts`.
4. **두 운반 건이 같은 상품을 동시에 출고**: 교착 없이 둘 다 SHIPPED, 재고 0에서 멈춤. 시험: Task 4 `test_two_trips_ship_the_last_unit_at_once`.
5. **사용자 취소 뒤 fleet이 같은 취소를 보냄**(못 담은 수가 다름): 늦은 보고 알림 없이 `APPLIED`. 시험: Task 5 `test_cancelled_same_status_with_other_missing_is_applied`.

---

## File Structure

| 파일 | 할 일 |
|---|---|
| `pc/fleet_core/fleet_core/common/commands.py` | `ReportOrderCmd.end_reason` 칸 |
| `pc/fleet_core/fleet_core/orders/orchestrator.py` | 강제 종료 받기 · 되돌리기 · 끝 상태 |
| `pc/fleet_core/test/test_orders_fill_ship.py` | 주문 코어 강제 종료 시험(xfail 지우기 포함) |
| `pc/fleet_manager/fleet_manager/report_queue.py` | `end_reason` → `ReportTrip.reason` |
| `pc/fleet_manager/fleet_manager/adapters.py` | `trip_status`도 같은 규칙 |
| `pc/fleet_manager/test/test_report_queue.py`, `test_adapters.py` | 변환 시험 |
| `pc/service_bridge/service_bridge/core/transitions.py` | `TRIP_REASONS`에 `OPERATOR_ABORT` |
| `design/db/order_db_extra.sql`, `design/db/order_db.sql` | 이력 사유 CHECK, E9 부분 UNIQUE, 칸 설명 |
| `pc/service_bridge/service_bridge/core/stock.py` (새 파일) | `ship_stock` |
| `pc/service_bridge/service_bridge/core/reports.py` | `ship_stock` 부르기, 끝 상태 같은 상태 보고 막기 |
| `pc/service_bridge/test/test_stock.py` (새 파일) | 재고 빼기 시험 |
| `pc/service_bridge/test/test_reports.py` | 사유 · 같은 상태 보고 시험 |
| `sim/fake_robots/fake_robots/scenario_cfg.py`, `motion.py`, `fake_workcell_node.py` | `operator_abort` 고장 종류 |
| `sim/fake_robots/scenarios/operator_abort.yaml` (새 파일) | 시나리오 |
| `sim/fake_robots/test/test_ros_workcell.py` | 가짜 작업대 시험 |
| 문서들 (Task 7) | 설계 8장 목록 |

---

### Task 1: 주문 코어 — 강제 종료 받기

**Files:**
- Modify: `pc/fleet_core/fleet_core/common/commands.py:136-143` (`ReportOrderCmd`)
- Modify: `pc/fleet_core/fleet_core/orders/orchestrator.py` (`_Bound` `:74-88`, `ArmFillResult` 처리 `:275-293`, `ArmFault` 처리 `:330-352`, 교환 끝 상태 `:368`, `_finish_fill` `:521-541`, `_report_final` `:543-560`)
- Test: `pc/fleet_core/test/test_orders_fill_ship.py`

**Interfaces:**
- Produces: `ReportOrderCmd(..., hold_reason: str = "", end_reason: str = "")` — 끝 보고(SHIPPED · PARTIAL · CANCELED)에서 강제 종료면 `end_reason == "OPERATOR_ABORT"`, 아니면 `""`. HELD에서는 늘 `""`.
- 상수: `commands.py`에 `OPERATOR_ABORT = "OPERATOR_ABORT"`를 둔다(팔 쪽 `fill_outcome.ABORT`와 같은 값. 팔 쪽 파일은 고치지 않음).

- [ ] **Step 1: 시험 쓰기** — `test_orders_fill_ship.py`에서 `test_an_operator_abort_ends_the_fill_without_asking_again`의 `@pytest.mark.xfail(...)` 줄을 지우고, 같은 파일의 그 시험 틀(`OrdersAndArm(STATIONS, load_params(), ["r1","r2"], lambda: 0.0)`, 주문 → 배차 → `step` → `on_fill_result`)로 아래를 더한다. 출고 끝까지 가야 하는 시험은 이 파일의 기존 출고 시험이 교환 결과(`on_swap_result`)를 넣는 방식을 그대로 쓴다.

```python
def test_an_operator_abort_with_items_placed_ships_as_partial_with_the_reason():
    # 주문 {"A": 2}, 결과 placed {"A": 1}, reason OPERATOR_ABORT → 출고 → 교환
    # 끝 보고: ReportOrderCmd(status=PARTIAL, end_reason="OPERATOR_ABORT", missing={"A": 1})
    # ArmFailedCmd 없음

def test_an_operator_abort_after_placing_everything_still_ships_as_partial():
    # 주문 {"A": 2}, placed {"A": 2}, OPERATOR_ABORT → 끝 보고 PARTIAL, end_reason OPERATOR_ABORT, missing {}

def test_an_operator_abort_with_nothing_placed_cancels_with_the_reason():
    # placed {} → ReportOrderCmd(status=CANCELED, end_reason="OPERATOR_ABORT"), FillCmd 없음

def test_an_operator_abort_counts_held_items_as_missing():
    # 주문 {"A": 2}, placed {"A": 1}, uncertain {"A": 1} → 끝 보고 missing {"A": 1}

def test_an_operator_abort_after_the_timeout_leaves_the_order_as_before():
    # 결과(placed {"A": 1}, OPERATOR_ABORT) 직후 같은 로봇에 ArmFault(FILL)를 넣음
    # → ReportOrderCmd(HELD, hold_reason ARM_FAULT, end_reason "")
    # → 내부 _Bound: aborted False, missing == 표시 전 값({})
    # → 그 뒤 HELD 해제 흐름은 이 시험 범위 밖. 남은 것(_remaining)이 {"A": 1}인지 assert

def test_other_fill_failures_are_unchanged():
    # reason PICK_FAILED 결과 → ArmFailedCmd가 나감, 끝 보고 없음
```

- [ ] **Step 2: 실패 확인** — Run: `cd pc/fleet_core && python3 -m pytest -q test/test_orders_fill_ship.py -k "operator_abort or other_fill_failures"` / Expected: 새 시험과 xfail을 지운 시험이 FAIL(`end_reason` 없음, FillCmd가 다시 나감).

- [ ] **Step 3: 구현**
  - `commands.py`: `ReportOrderCmd`에 `end_reason: str = ""`(맨 뒤), `OPERATOR_ABORT` 상수.
  - `_Bound`에 `aborted: bool = False`, `missing_before_abort: dict[str, int] | None = None`(맨 뒤, 기본값).
  - `ArmFillResult` 처리: `not report.success and report.reason == OPERATOR_ABORT`이면 placed 더하기 · progress 비우기는 지금대로, 그 뒤 `b.missing_before_abort = dict(b.missing)`, `b.missing = self._remaining_of(b.items, b.placed)`, `b.aborted = True`, **`ArmFailedCmd` 내지 않음**. 그 밖은 지금 코드 그대로.
  - `ArmFault` 처리(FILL 보류): 보고를 내기 전에 `b.aborted`면 `b.aborted = False`, `b.missing = b.missing_before_abort or {}`, `b.missing_before_abort = None`.
  - 교환 끝 상태(`:368`): `PARTIAL if b.missing or b.aborted else SHIPPED`.
  - `_report_final`: `ReportOrderCmd(..., end_reason=OPERATOR_ABORT if b.aborted else "")`. `_finish_fill`의 CANCELED도 `_report_final`을 지나므로 따로 고칠 것 없음.

- [ ] **Step 4: 통과 확인** — Run: `cd pc/fleet_core && python3 -m pytest -q` / Expected: 전부 PASS, xfailed는 dev의 zone 7개만(강제 종료 xfail 3개가 사라짐).

- [ ] **Step 5: 커밋**

```bash
git add pc/fleet_core/fleet_core/common/commands.py pc/fleet_core/fleet_core/orders/orchestrator.py pc/fleet_core/test/test_orders_fill_ship.py
git commit -m "feat(fleet_core): 주문 코어가 개발자 강제 종료를 받아 일부 출고 · 취소로 끝냄 (로드맵 #4, TT-60)"
```

---

### Task 2: 보고 큐 — 끝 보고 사유 싣기

**Files:**
- Modify: `pc/fleet_manager/fleet_manager/report_queue.py:181-189` (`_payload`)
- Modify: `pc/fleet_manager/fleet_manager/adapters.py:324-333` (`trip_status`)
- Test: `pc/fleet_manager/test/test_report_queue.py:133-140`, `pc/fleet_manager/test/test_adapters.py:~495-502`

**Interfaces:**
- Consumes: Task 1의 `ReportOrderCmd.end_reason`.
- Produces: `adapters.trip_status(status: str, hold_reason: str = "", end_reason: str = "") -> tuple[str, str]`.

- [ ] **Step 1: 시험 쓰기** — `test_order_status_is_spelled_for_the_bridge`의 parametrize를 `(status, hold, end, trip_status, reason)`로 늘리고 줄을 더한다:

```python
(CANCELED, "", "", "CANCELLED", "NOTHING_TO_FILL"),
(CANCELED, "", "OPERATOR_ABORT", "CANCELLED", "OPERATOR_ABORT"),
(PARTIAL, "", "OPERATOR_ABORT", "PARTIAL", "OPERATOR_ABORT"),
(PARTIAL, "", "", "PARTIAL", ""),
(SHIPPED, "", "", "SHIPPED", ""),
(HELD, HOLD_ROBOT_FAULT, "", HELD, HOLD_ROBOT_FAULT),
```
`test_adapters.py`의 `trip_status` 시험에도 같은 표(ROS 상수 철자)를 더한다.

- [ ] **Step 2: 실패 확인** — Run: `FLEET_DOMAIN_ID=66 FLEET_LOCAL=1 source tools/net/net_ds.sh && cd pc/fleet_manager && python3 -m pytest -q test/test_report_queue.py test/test_adapters.py` / Expected: 새 줄 FAIL.

- [ ] **Step 3: 구현** — 규칙(설계 5.3): CANCELED → (`CANCELLED`, `end_reason or NOTHING_TO_FILL`); HELD → (`HELD`, `hold_reason`); 그 밖 → (status, `end_reason`). `report_queue._payload`와 `adapters.trip_status`가 같은 규칙.

- [ ] **Step 4: 통과 확인** — Run: 위 명령, 이어서 `python3 -m pytest -q`(fleet_manager 전체) / Expected: PASS.

- [ ] **Step 5: 커밋**

```bash
git add pc/fleet_manager/fleet_manager/report_queue.py pc/fleet_manager/fleet_manager/adapters.py pc/fleet_manager/test/test_report_queue.py pc/fleet_manager/test/test_adapters.py
git commit -m "feat(fleet_manager): 끝 보고 사유(end_reason)를 ReportTrip에 실음 (로드맵 #4, F4-R8)"
```

---

### Task 3: 브리지 · DB 사유 목록과 E9 고유 제약

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/transitions.py:12-17` (`TRIP_REASONS`, 주석의 "13개" → "14개")
- Modify: `design/db/order_db_extra.sql:39-41` (`ck_status_history_reason`), 부분 UNIQUE 묶음(`:96-104` 근처)에 E9 인덱스
- Modify: `design/db/order_db.sql:282` (`status_history.reason` 칸 설명), `stock_ledger` 표 설명이 있으면 E9 한 줄
- Test: `pc/service_bridge/test/test_reports.py`, `design/db/tests/test_constraints.py`

**Interfaces:**
- Produces: DB 인덱스 `ux_stock_ledger_ship ON stock_ledger (trip_id, product_id) WHERE entry_type = 'SHIP'` (Task 4가 기댐).

- [ ] **Step 1: 시험 쓰기**

```python
# test_reports.py
def test_operator_abort_is_kept_as_the_history_reason(pool, conn, seeded):
    # FILLING 뒤 CANCELLED reason=OPERATOR_ABORT → APPLIED,
    # status_history 마지막 줄 reason == "OPERATOR_ABORT", detail IS NULL

# design/db/tests/test_constraints.py (그 파일의 기존 틀을 따름)
def test_second_ship_row_for_the_same_trip_and_product_is_refused(...):
    # 같은 trip_id · product_id로 SHIP 두 줄 → 두 번째 INSERT가 UniqueViolation
    # (다른 상품 · 다른 운반 건은 됨)
```

- [ ] **Step 2: 실패 확인** — Run: 브리지 · DB 시험 명령(Global Constraints) / Expected: 두 시험 FAIL.

- [ ] **Step 3: 구현** — `TRIP_REASONS`와 CHECK 목록에 `'OPERATOR_ABORT'`. 인덱스 이름은 위 Produces 그대로. SQL 파일만 고치면 시험 DB는 `conftest.py`가 새로 만든다. 개발 DB는 compose를 다시 띄워야 반영됨(커밋 메시지에 적음).

- [ ] **Step 4: 통과 확인** — Run: 같은 명령 / Expected: PASS, 기존 시험도 PASS.

- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/core/transitions.py design/db/order_db_extra.sql design/db/order_db.sql pc/service_bridge/test/test_reports.py design/db/tests/test_constraints.py
git commit -m "feat(db): 이력 사유에 OPERATOR_ABORT, 원장 SHIP (운반 건, 상품) 고유 제약 E9 (로드맵 #4 · #6)"
```

---

### Task 4: 브리지 출고 재고 빼기 (`ship_stock`)

**Files:**
- Create: `pc/service_bridge/service_bridge/core/stock.py`
- Modify: `pc/service_bridge/service_bridge/core/reports.py:93-111` (상태가 바뀐 가지, 주문 요약 다음)
- Test: Create `pc/service_bridge/test/test_stock.py` (시험 틀은 `test_reports.py`의 `trip_of` · `rep_for` · `count` · `D`를 그대로 가져오거나 복사)

**Interfaces:**
- Consumes: Task 3의 `ux_stock_ledger_ship`.
- Produces: `ship_stock(conn: psycopg.Connection, trip_id: str, order_id: str, *, status: str, epoch: int, n: int) -> None` — `apply_report`가 새 상태 ∈ {SHIPPED, PARTIAL}이고 상태가 바뀐 때만 부른다. 반환 없음. 일시적 오류만 밖으로 올린다.
- 알림 값(설계 6.3):
  - `NEGATIVE_STOCK`: `level='ERROR'`, `source='order_service'`, `event_id=f"NEG:{trip_id}:{product_id}"`, `order_id` · `trip_id` · `product_id`, `detail` 키 `placed`, `deducted`, `short`, `stock_before`, `status`, `epoch`, `n`. `ON CONFLICT (event_id) DO NOTHING`.
  - `STOCK_SHIP_FAILED`: `level='ERROR'`, `event_id=f"SHIPFAIL:{trip_id}:{product_id}"`, `detail` 키 `placed`, `sqlstate`, `constraint`, `status`, `epoch`, `n`.
  - 줄인 출고 줄의 `note`: `f"모자람 {short}"`.

- [ ] **Step 1: 시험 쓰기** — 재고는 `seeded`(상품마다 20). 재고를 낮출 때는 원장 `OUTBOUND`(reason `'OTHER'`, note 필수) 줄을 넣는다. 운반 건은 `ASSIGNED → FILLING → TRANSPORTING → SHIPPED/PARTIAL` 보고로 끝낸다.

```python
def test_shipped_writes_one_ship_row_per_placed_product(pool, conn, seeded):
    # mentos 2, mygummy 1 출고 → SHIP 두 줄(-2, -1), qty_after 18 · 19, 재고 18 · 19

def test_partial_deducts_only_what_was_placed(...):
    # mentos 주문 2, placed 1, missing 1, PARTIAL → SHIP -1 하나

def test_product_with_zero_placed_gets_no_row(...):
    # 두 상품 주문, 한 상품만 placed → 그 상품만 줄

def test_cancelled_and_held_write_no_ship_rows(...):
    # CANCELLED(OPERATOR_ABORT), HELD → stock_ledger where entry_type='SHIP' 0줄

def test_resent_final_report_does_not_ship_twice(...):
    # 같은 SHIPPED를 같은 번호로(DUPLICATE) · 더 큰 번호로(APPLIED) 다시 → SHIP 줄 수 그대로, 재고 그대로

def test_short_stock_ships_down_to_zero_and_alerts(...):
    # mentos 재고를 OUTBOUND로 1까지 낮춤, mentos 2 · mygummy 1 SHIPPED
    # → trip SHIPPED, mentos SHIP -1(note "모자람 1"), mygummy -1, mentos 재고 0
    # → NEGATIVE_STOCK 1건, detail short 1 · deducted 1 · placed 2 · stock_before 1

def test_ship_with_zero_stock_writes_no_row_but_alerts(...):
    # 재고 0에서 출고 → mentos SHIP 0줄, 알림 1건, trip SHIPPED

def test_negative_stock_alert_once_on_resend(...):
    # 부족 출고 뒤 같은 SHIPPED를 더 큰 번호로 → NEGATIVE_STOCK 그대로 1건

def test_existing_ship_row_is_skipped(...):
    # 출고 전에 그 (trip, mentos) SHIP 줄을 직접 넣어 둠 → 보고 APPLIED, mentos 줄 1개 그대로, 재고 한 번만 빠짐

def test_other_integrity_error_alerts_and_keeps_the_status(..., monkeypatch):
    # 원장 INSERT가 제약 이름 없는 CheckViolation을 내게 함
    # (예: 시험 안에서 stock_ledger BEFORE INSERT 트리거를 하나 더 만들어 RAISE ... USING ERRCODE='check_violation')
    # → trip SHIPPED, STOCK_SHIP_FAILED 1건, 다른 상품은 빠짐

def test_locked_product_row_gives_db_error_then_applies(...):
    # 다른 연결이 product 행을 FOR UPDATE로 잡은 동안 보고 → ReportOut(False, "DB_ERROR")(마감 시간 안)
    # 풀고 같은 보고 → APPLIED, SHIP 줄 1개   (test_reports.py:141 꼴)

def test_two_trips_ship_the_last_unit_at_once(...):
    # mentos 재고 1, 운반 건 두 개가 각 1개를 스레드 두 개로 동시에 SHIPPED
    # → 둘 다 SHIPPED, SHIP -1 줄 1개, 재고 0, NEGATIVE_STOCK 1건, 교착 없음

def test_ship_is_allowed_during_a_close(...):
    # stock_close IN_PROGRESS 행을 만든 뒤 출고 → 재고 빠짐 (design/db/tests/test_ledger.py:86 참고)
```

- [ ] **Step 2: 실패 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_stock.py -q` / Expected: 모두 FAIL(SHIP 줄 없음).

- [ ] **Step 3: `ship_stock` 구현** — 대상: `trip_item`에서 `qty_placed > 0`, `ORDER BY product_id`. 상품마다(설계 6.2):

```text
if SHIP 줄 있음 (SELECT EXISTS): 건너뜀
try:  with conn.transaction(): INSERT SHIP change_qty=-placed
except CheckViolation as e  (블록 바깥에서 잡음):
    if e.diag.constraint_name in ("ck_product_stock_qty", "ck_stock_ledger_qty_after"):
        최대 2번: s = SELECT stock_qty
                  s == 0 → 줄 없음, 끝
                  try: with conn.transaction(): INSERT SHIP change_qty=-s, note="모자람 {placed-s}"
                  except CheckViolation(같은 제약): 다시 (2번째도 실패면 raise)
        NEGATIVE_STOCK 알림
    else: STOCK_SHIP_FAILED 알림 + log.error
except IntegrityError (그 밖 23xxx, UniqueViolation 포함): STOCK_SHIP_FAILED 알림 + log.error
(잠금 · 교착 · 연결 오류는 잡지 않음)
```
  알림 INSERT도 SAVEPOINT 안에서 한다(알림 실패가 출고를 되돌리지 않게. 단 일시적 오류는 올림).

- [ ] **Step 4: `apply_report`에서 부르기** — 상태가 바뀐 가지에서 `recompute_order_summary` 다음: `if rep.status in ("SHIPPED", "PARTIAL"): ship_stock(conn, rep.trip_id, order_id, status=rep.status, epoch=rep.epoch, n=rep.n)`. 같은 상태 가지에서는 부르지 않는다.

- [ ] **Step 5: 통과 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q` 그리고 `~/venv/iponic/bin/python -m pytest design/db/tests -q` / Expected: 전부 PASS.

- [ ] **Step 6: 커밋**

```bash
git add pc/service_bridge/service_bridge/core/stock.py pc/service_bridge/service_bridge/core/reports.py pc/service_bridge/test/test_stock.py
git commit -m "feat(service_bridge): 출고 · 일부 출고 때 재고 빼기, 모자라면 0까지와 NEGATIVE_STOCK (로드맵 #6, OMS-06 · E9 · E10)"
```

---

### Task 5: 끝난 운반 건의 같은 상태 보고 막기

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/reports.py:77-91` (수량 쓰기 · 같은 상태 가지)
- Test: `pc/service_bridge/test/test_reports.py`

**Interfaces:**
- Consumes: 기존 `_late(conn, rep, order_id, why)`; `why`는 `"NOT_ALLOWED"`.

- [ ] **Step 1: 시험 쓰기**

```python
def test_shipped_same_status_with_other_placed_is_late_report(pool, conn, seeded):
    # SHIPPED(placed mentos 2) 뒤 더 큰 번호 SHIPPED(placed mentos 1)
    # → == ReportOut(True, "LATE_REPORT", "NOT_ALLOWED"), trip_item.qty_placed 2 그대로,
    #   LATE_REPORT 알림 1건(detail late_reason NOT_ALLOWED), 번호(report_n) 그대로

def test_shipped_same_status_with_same_placed_is_applied(...):
    # 같은 placed, 더 큰 번호 → APPLIED, report_n 갱신

def test_cancelled_same_status_with_other_missing_is_applied(...):
    # CANCELLED(missing mentos 1) 뒤 더 큰 번호 CANCELLED(missing mentos 2) → APPLIED, 알림 없음
```

- [ ] **Step 2: 실패 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_reports.py -q` / Expected: 첫 시험 FAIL.

- [ ] **Step 3: 구현** — 수량을 쓰기 **전에**: `cur in ("SHIPPED", "PARTIAL") and rep.status == cur`이고 `new_qty`의 담은 수가 `items`의 지금 `qty_placed`와 하나라도 다르면 `return _late(conn, rep, order_id, "NOT_ALLOWED")`. 그 밖은 지금 흐름.

- [ ] **Step 4: 통과 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q` / Expected: PASS.

- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/core/reports.py pc/service_bridge/test/test_reports.py
git commit -m "fix(service_bridge): 끝난 운반 건의 같은 상태 보고가 담은 수를 바꾸면 늦은 보고로 (로드맵 #6, E9)"
```

---

### Task 6: 가짜 작업대 강제 종료 고장 종류와 시나리오

**Files:**
- Modify: `sim/fake_robots/fake_robots/scenario_cfg.py:11` (`ARM_FAULTS`), `:94-101` (`Fault` 칸 설명)
- Modify: `sim/fake_robots/fake_robots/motion.py:324-346` (`ArmFaults`)
- Modify: `sim/fake_robots/fake_robots/fake_workcell_node.py` (`_plan_failures` `:230-241`, 결과 만들기 `:290-302`, `_work` `:322-350`)
- Create: `sim/fake_robots/scenarios/operator_abort.yaml`
- Test: `sim/fake_robots/test/test_ros_workcell.py`, `sim/fake_robots/test/test_scenario.py`(고장 종류 검사가 있으면)

**Interfaces:**
- 고장 종류 `operator_abort`: 칸 `arm`, `count`, `after_items`(`arm_fail`과 같은 뜻), `holding: bool = False`(True면 `after_items`번째 물건을 집어 놓는 도중에 멈춰 그 물건이 `uncertain`).
- `ArmFaults.take_operator_abort(arm: str, t: float, units: int) -> tuple[int, bool] | None` — (몇 번째 전에 멈추는지, holding).
- 결과: `success=False`, `reason="OPERATOR_ABORT"`, `placed`/`placed_confirmed` = 그때까지 놓은 것, `uncertain` = holding이면 그 1개, `missing=[]`. 팔은 ERROR로 가지 않는다(`run.errored`에 넣지 않음). 한 팔에서 나도 두 팔 모두 멈춘다(설계 P8-S5와 같게).

- [ ] **Step 1: 시험 쓰기** (`test_ros_workcell.py`, 기존 `Cell(harness, tmp_path, faults=[...])` 틀)

```python
def test_operator_abort_returns_what_was_placed_with_the_reason(harness, tmp_path):
    # faults [{"at_s":0,"arm":"arm_left","type":"operator_abort","count":1,"after_items":1}]
    # fill(A=2) → success False, reason "OPERATOR_ABORT", placed {"A":1}, missing [], uncertain []

def test_operator_abort_while_holding_reports_the_item_as_uncertain(...):
    # holding True, after_items 1 → placed {"A":1}, uncertain {"A":1}

def test_operator_abort_does_not_leave_the_arm_in_error(...):
    # 결과 뒤 팔 상태가 ERROR가 아님(arm_fail 시험이 ERROR를 보는 방식의 반대)
```

- [ ] **Step 2: 실패 확인** — Run: (colcon 빌드 뒤) `FLEET_DOMAIN_ID=67 FLEET_LOCAL=1 source tools/net/net_ds.sh && python3 -m pytest -q sim/fake_robots/test/test_ros_workcell.py -k operator_abort` / Expected: FAIL(모르는 고장 종류).

- [ ] **Step 3: 구현** — 위 Interfaces대로. 결과 사유 우선순위: 강제 종료 > 팔 고장 > 취소.

- [ ] **Step 4: 시나리오 쓰기** — `operator_abort.yaml`(`arm_fault.yaml`을 본뜸, 맨 위 주석에 각 주문의 기대를 한국어로):
  - O-001 `{A: 2}`: `after_items: 1` → 일부 출고
  - O-002 `{A: 1}`(앞 고장이 다 쓴 뒤): `after_items: 0` → 취소
  - O-003 `{A: 2}`: `after_items: 1, holding: true` → 일부 출고
  - O-004 `{C: 1}` → 정상 출고(강제 종료 뒤 작업대가 다시 열림)
  - `expect`: `all_orders_finished: true`, `order_results: {O-001: PARTIAL, O-002: CANCELED, O-003: PARTIAL, O-004: SHIPPED}`, `orders_held: 0`, `events_include: [FILL_ABORTED]`, `event_counts: {FILL_ABORTED: 3, ARM_ERROR: 0}`. 같은 팔에 고장 세 개가 차례로 쓰이도록 `at_s`를 띄운다(시간은 돌려 보고 맞춤).

- [ ] **Step 5: 통과 확인** — Run: `python3 -m pytest -q sim/fake_robots/test` 그리고 시나리오 실행(README의 시나리오 명령, `scenario:=operator_abort`) / Expected: 시험 PASS, 시나리오 판정 PASS. 사유(`OPERATOR_ABORT`)는 시나리오가 아니라 Task 1 · 2 · 3 시험으로 확인한다(설계 5.5).

- [ ] **Step 6: 커밋**

```bash
git add sim/fake_robots/fake_robots/scenario_cfg.py sim/fake_robots/fake_robots/motion.py sim/fake_robots/fake_robots/fake_workcell_node.py sim/fake_robots/scenarios/operator_abort.yaml sim/fake_robots/test/test_ros_workcell.py
git commit -m "test(sim): 가짜 작업대 operator_abort 고장과 강제 종료 시나리오 (로드맵 #4, F4-R6)"
```

---

### Task 7: 문서 맞추기

**Files:**
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md:480-481` (재고 차감 · 0 아래로 가면), `:483`의 "관리자 확인 뒤 출고 차감" 옆에 "5회차는 알림만"
- Modify: `docs/설계/백엔드_검토_목록.md` E9 · E10 줄 → "반영(#6, 2026-12-02)"
- Modify: `reports/스프린트_5회차/주문-운영-로드맵.md`: 3장 #6 행의 "가짜 central과 기대값 맞춤"에 같은 곳 · 다른 곳(설계 6.6), 8장 표에 L-02 · L-03(설계 8장 문구), 0장 진행 · 변경 이력 v1.8
- Modify: `design/db/README.md` — "재고 부족(`NEGATIVE_STOCK`) 바로잡기(개발용 SQL)": 실사 · 수시 조정 줄 넣기 → 알림 `status='RESOLVED'`, `resolved_at` 채우기. 마감 중에는 안 됨(L-03)
- Test: 없음(링크 · 번호 확인)

- [ ] **Step 1: 고치기** — 위 목록. 설계 문서 "(b) 0까지만 빼기"의 뜻(원장 SHIP = 장부에서 실제로 뺀 수, 출고 수는 `trip_item.qty_placed`)을 주문 DB 설계에 그대로 옮긴다.
- [ ] **Step 2: 확인** — Run: `grep -n "OPERATOR_ABORT\|NEGATIVE_STOCK" docs/superpowers/specs/2026-11-18-order-db-design.md reports/스프린트_5회차/주문-운영-로드맵.md design/db/README.md` / Expected: 새 문구가 보임, 링크한 파일이 모두 있음.
- [ ] **Step 3: 커밋**

```bash
git add docs/superpowers/specs/2026-11-18-order-db-design.md docs/설계/백엔드_검토_목록.md reports/스프린트_5회차/주문-운영-로드맵.md design/db/README.md
git commit -m "docs: 재고 부족은 0까지만 빼고 NEGATIVE_STOCK (E10 (b)), 로드맵 v1.8 한계점 L-02 · L-03"
```

---

## 끝난 뒤 (사용자에게 넘길 것, 실행자가 하지 않음)

- 기능 목록 OMS-06 메모 수정 요청(Google 시트): "5회차 구현. 모자라면 0까지만 빼고 `NEGATIVE_STOCK`".
- 박정욱 님께 메모: 가짜 central과 다른 점(설계 6.6), `sim/` 변경(Task 6) 검토 요청.
- 개발 DB는 SQL이 바뀌었으므로 compose를 다시 띄워야 함.
