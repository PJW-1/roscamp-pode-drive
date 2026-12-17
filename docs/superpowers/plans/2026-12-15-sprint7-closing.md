# 7회차 마감 본체(C-13, TT-76) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 관리자가 마감을 시작하면 서비스가 정지(PAUSE)되고, 진행 건이 끝나면 실사를 열어 센 수량으로 장부를 맞춘 뒤 확정하거나 취소하고, 끝나면 시작 전 작업 모드로 돌아가게 한다.

**Architecture:** DB 트리거가 마지막 방어선(잠금 보유 · 차단 운반 건 · 실사 완료 · 재고 일치)을 지키고, 브리지 core의 새 모듈 `core/close.py`가 네 전이(시작 · 실사 열기 · 확정 · 취소)와 실사 저장을 한 트랜잭션씩 처리한다. central 반영 확인(`hold_acked_at` · `release_acked_at`)은 기존 1초 주기 `RunModeSender`가 적고, 화면은 `work_state.close`(WS)와 스냅샷 `close_counts`로 따라간다. ROS 인터페이스(contract)는 바뀌지 않는다.

**Tech Stack:** PostgreSQL(plpgsql 트리거), Python 3 · psycopg 3 · FastAPI, rclpy(보내기만), 바닐라 JS(관리자 화면) · headless chromium 시험.

**Spec:** [7회차 마감 완료 설계안 v0.5](../specs/2026-12-15-sprint7-closing-design.md)와 그 근거 [12-03 마감 설계 4 · 5장](../specs/2026-12-03-sprint5-closing-design.md)(C-1a ~ C-12). 두 문서를 함께 읽는다.

**기준 판:** 팀 `origin/dev` `09ab5dd`. 브랜치는 `dev`에서 `feat/sprint7-close`로 딴다(PR로만 병합, `docs/브랜치_운영_안내.md`).

**범위 밖:** C-13b(시험 모드 진입 · 해제 마감, TM-03 구현 뒤 별도 계획), 비상정지 판정(보류, 설계 부록 A), `SetAssignHold`, 대기 주문 자동 취소(C-3), 수시 조정 화면 · API. C-14 서비스 계정 자체는 TT-77 일이고, 이 계획은 새 객체의 GRANT와 허용 시험만 맞춘다(Task 1 Step 6).

## Global Constraints

- 잠금 순서: `pg_advisory_xact_lock(7001)` → `stock_close` → `run_state FOR UPDATE`. 마감 네 전이는 7001 **배타**, 실사 저장은 7001 **공유**. 앱이 트랜잭션 첫 문장에서 잡고 트리거는 보유만 확인한다(C-4 ②). `hold_acked_at` · `release_acked_at`만 바꾸는 갱신은 잠금 대상이 아니다.
- 연결은 read committed(A8). 마감 상태 검사는 행 잠금을 얻은 **뒤 별도 SELECT 문**으로 읽는다. `run_state(id=1)` 행이 없는 길(UPSERT)은 새 코드에서 쓰지 않는다.
- 실사 열기는 `hold_acked_at + 10초` 뒤부터. 상수 `CLOSE_SETTLE_SEC = 10.0`(`core/close.py`). 근거 `report_retry_max_s: 10.0`(fleet 파라미터, F-49).
- 재배정 대기 = 로봇 없는 `FILLING_PAUSE`이고 `trip_item.qty_placed` 합이 0. 이 식은 DB 뷰 `v_reassign_wait` **한 곳**에만 쓰고, 트리거 · `blocking.py` · 409 · 화면이 모두 이 뷰를 읽는다(설계 2절, 8장 ③).
- 거절 코드: 마감 때문에 거절 = 409 `CLOSING`(작업 모드 변경, 진행 중 마감이 있을 때 새 마감 시작). 막힘 = 409 `CLOSE_BLOCKED` + `detail.reasons`. 시험 모드 = 409 `TEST_MODE`. 단계가 맞지 않음 = 409 `CLOSE_STATE`. 없는 마감 = 404 `UNKNOWN_CLOSE`. `CLOSE_IN_PROGRESS`는 쓰지 않는다.
- `CLOSE_BLOCKED` 까닭 코드: `MODE_SWITCHING` · `HOLD_NOT_ACKED` · `HOLD_SETTLING`(`wait_s`) · `IN_FLIGHT`(`trip_ids`) · `NOT_COUNTED`(`product_ids`) · `NO_REASON`(`product_ids`) · `STOCK_MOVED`(`product_ids`) · `OPEN_ALERTS`(`alerts`).
- 요청 키(`Idempotency-Key`, UUID 필수)는 전이마다 `admin_action`의 `CLOSE_*` 한 줄에만 싣는다. 실사 저장의 키는 새 이력 표 `stock_count_history.request_id`. 거절된 요청은 아무것도 쓰지 않으므로 같은 키로 다시 오면 처음부터 다시 검사한다.
- 확정을 막는 알림(C-5): 열린 `NEGATIVE_STOCK` · `STOCK_SHIP_FAILED` 전부, 열린 `LATE_REPORT` 중 `detail->>'late_reason' IN ('NOT_ALLOWED','INVALID_REPORT')`이고 `detail->>'status' IN ('SHIPPED','PARTIAL')`이며 `detail->'placed'`의 값 하나라도 > 0. 처리 사유는 `COUNTED_ALREADY` · `NO_STOCK_IMPACT`뿐(C-6).
- 실사 사유: API는 `COUNT_DIFF` · `RECOGNITION_ERROR` · `DAMAGE_FOUND` · `LOST` · `INPUT_ERROR` · `OTHER`(메모 필수)만 받는다. `TEST_RUN`은 `MANUAL`에서 받지 않는다(C-11).
- 화면 문구: 작업 모드 409 `CLOSING`은 "마감 중이라 할 수 없습니다." 하나(8장 ②). 재실사 권고는 차이 상품 3개 이상(`RECOUNT_WARN_PRODUCTS = 3`, 막지 않음, C-10). 화면에 "fleet" 같은 내부 이름을 쓰지 않는다.
- 인터페이스 명세 3.1에 API · 거절 코드 · `work_state.close`를 **코드보다 먼저** 적는다(IR-91, Task 2).
- 시험 명령의 DB: `IFP_PG_DSN=service=ifp_test_admin`. ROS를 부르는 브리지 시험은 ROS 환경을 켠 터미널에서. 본 checkout 빌드는 `cd ~/iponic_ws && colcon build`(symlink 없이).

## Review Focus

1. **확정 중 도착한 출고 보고:** 확정이 7001 배타를 쥔 동안 `apply_report`의 SHIP은 `lock_timeout`(500 ms)으로 실패하고 `accepted=false`, 같은 번호로 다시 오면 확정 뒤 정상 반영되어야 한다 → Task 6 `test_ship_during_confirm_retries_after`.
2. **이미 PAUSE에서 시작한 마감:** 시작이 `run_state`를 바꾸지 않아도 `hold_acked_at`은 1초 주기로 한 번 적히고, 끝날 때 `release_acked_at`은 종료 트랜잭션에서 바로 적힌다 → Task 7 `test_hold_ack_when_started_paused`, Task 5 `test_cancel_from_paused_acks_release_now`.
3. **마감 뒤 관리자가 따로 누른 RUN:** 이전 마감의 `release_acked_at`으로 적히면 안 된다 → Task 7 `test_release_ack_skips_after_manual_mode_change`.
4. **빈칸과 0:** 실사 입력에서 칸을 비운 것(`counted_qty: null`)과 0은 다르게 저장되고, 칸이 없으면 수량을 건드리지 않는다(사유만 바꿈 → `book_qty` 유지) → Task 6 `test_counts_blank_zero_absent`.
5. **브리지 재시작 · 화면 재접속:** 진행 중 마감의 단계와 실사 저장 상태가 스냅샷에서 그대로 복원된다 → Task 8 `test_snapshot_restores_close`.

---

## 파일 구조

| 파일 | 할 일 |
|---|---|
| `design/db/order_db.dbml` → `order_db.sql`(생성) | 새 표 `stock_count_history` |
| `design/db/order_db_extra.sql` | `admin_action` 값 둘, 뷰 `v_reassign_wait`, `fn_assert_lock_7001`, `fn_close_guard` 고침, `book_qty` 찍기 트리거, 이력 표 제약 |
| `design/db/migrate/2026-12-16-c13-close.sql` | 이미 있는 DB용 같은 변경 |
| `design/db/tests/helpers.py` · `test_close.py` · `test_close_blocking.py` | 도우미가 7001을 먼저 잡게, 새 규칙 시험 |
| `pc/service_bridge/service_bridge/core/run_mode.py` | 쓰기 도우미 `write_run_mode` 분리, 마감 중 409 `CLOSING` |
| `.../core/blocking.py` | `reassign_wait`를 뷰에서 읽음 |
| `.../core/close.py` (새) | 마감 전이 · 실사 저장 · 막힘 판정 · 화면용 읽기 · 반영 기록 |
| `.../core/mode_switch.py` | `current_switch()`가 모듈 값 `_current`(기본 None)를 돌려줌 |
| `.../core/snapshot.py` | `work_state`에 `close`, 관리자 스냅샷에 `close_counts` |
| `.../ros/run_mode_sender.py` | 1초 주기에서 `record_acks` 부름 |
| `.../web/listener.py` · `web/app.py` | `stock_close` 알림 전달, 마감 API 다섯, `close` 상자 |
| `.../web/static/admin/` `index.html` · `app.js` · `state.js` · `style.css`, `static/test/admin.test.js` | 마감 패널, 작업 모드 버튼 끄기, 409 문구 |
| `docs/설계/인터페이스_명세.md` 3.1, `docs/설계/설계_검토_사항.md` Q-07, `docs/superpowers/specs/2026-11-18-order-db-design.md` 4.10 · 4.11 · 4.12 · 5절, `design/db/README.md`, `pc/service_bridge/README.md` | 명세 · 설계 · 손 시험 절차 |

---

### Task 1: DB 층 — 잠금 확인, 재배정 대기 뷰, `book_qty` 찍기, 이력 표

**Files:**
- Modify: `design/db/order_db.dbml`, `design/db/order_db.sql`(`tools/gen_sql.sh`로 생성), `design/db/order_db_extra.sql:49-60`(admin_action CHECK) · `:144-169`(뷰) · `:202-208`(`CLOSE_ADJUST` 잠금 확인) · `:284-369`(마감 · 실사 트리거)
- Create: `design/db/migrate/2026-12-16-c13-close.sql`
- Modify: `design/db/tests/helpers.py:69-92`, `design/db/tests/test_close.py`, `design/db/tests/test_close_blocking.py`
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md`(4.10 · 4.11 · 4.12 · 5절 마감), `design/db/README.md`

**Interfaces:**
- Produces (SQL):
  - 표 `stock_count_history(history_id bigserial pk, count_id bigint not null → stock_count, close_id bigint not null → stock_close, product_id bigint not null → product, counted_qty integer, book_qty integer, reason text, note text, account_id bigint not null → account, request_id text not null, created_at timestamptz not null default now())`, `UNIQUE (request_id, product_id)`. 실사 저장 한 번 = 상품마다 한 줄(U5).
  - `admin_action.action` 값에 `CLOSE_COUNTING`(실사 열기) · `ALERT_RESOLVE`(확정 화면의 알림 처리) 추가.
  - 뷰 `v_reassign_wait(trip_id)`: `status = 'FILLING_PAUSE' AND robot_id IS NULL AND COALESCE((SELECT sum(qty_placed) FROM trip_item WHERE trip_id = t.trip_id), 0) = 0`.
  - `run_state(id=1)` 행 보장: `INSERT INTO run_state (id, run_mode) VALUES (1, 'PAUSE') ON CONFLICT (id) DO NOTHING`(새 DB · 마이그레이션 둘 다). 새 코드는 행이 있다고 가정한다.
  - 함수 `fn_assert_lock_7001(p_what text) RETURNS void`: 지금 연결이 7001 배타(`ExclusiveLock`)를 쥐지 않았으면 `RAISE EXCEPTION '<p_what>은 배타 잠금을 먼저 잡아야 함' USING ERRCODE='check_violation'`. 확인 식은 기존 `CLOSE_ADJUST` 확인(`order_db_extra.sql:202-208`)과 같고, 그 자리도 이 함수를 부르게 바꾼다.
  - `fn_close_guard`: INSERT · 실사 열기 · `CONFIRMED` · `CANCELLED` 전이에서 `pg_advisory_xact_lock(7001)`을 지우고 `fn_assert_lock_7001`을 부른다. 실사 열기와 확정의 `v_in_flight` 검사를 `EXISTS (SELECT 1 FROM v_close_blocking b WHERE b.trip_id NOT IN (SELECT trip_id FROM v_reassign_wait))`로 바꾼다. 나머지 검사(실사 누락 · `book_qty` · 사유 · `stock_qty = counted_qty`)는 그대로.
  - `fn_count_guard`: 마감 행(`close_id IS NOT NULL`)이면 `NEW.in_transit_qty := 0`, UPDATE에서는 `NEW.book_qty := OLD.book_qty`(앱 값 무시).
  - 새 트리거 `tg_stock_count_stamp BEFORE INSERT OR UPDATE OF counted_qty ON stock_count FOR EACH ROW WHEN (NEW.close_id IS NOT NULL) EXECUTE FUNCTION fn_count_stamp()`: `NEW.book_qty := (SELECT stock_qty FROM product WHERE product_id = NEW.product_id)`. 이름순으로 `tg_stock_count_guard` 뒤에 돈다(그래서 찍기가 유지를 덮음).
- Produces (Python 시험 도우미): `helpers.lock_7001(conn)`; `start_close` · `open_counting` · `confirm_close`는 첫 문장에서 `lock_7001`을 부른다.

- [ ] **Step 1: 실패하는 시험을 쓴다** (`design/db/tests/test_close.py`)

```python
def test_transitions_require_lock_7001(conn, acc):        # 잠금 없이 시작 · 실사 열기 · 확정 · 취소 → CheckViolation "배타 잠금"
def test_split_order_receive_does_not_block_counting(conn, acc):   # 기존 :52 뒤집기: 시작된 나뉜 주문의 남은 RECEIVED는 실사를 막지 않음
def test_reassign_wait_zero_placed_does_not_block(conn, acc):      # 로봇 없는 FILLING_PAUSE, 담은 수 0 → 실사 열림 · 확정 통과
def test_reassign_wait_with_placed_blocks(conn, acc):              # 같은데 qty_placed 1 → 실사 열기 거절
def test_book_qty_stamped_on_save_ignoring_app_value(conn, acc):   # INSERT에 book_qty=999 → stock_qty로 찍힘, in_transit_qty=0
def test_book_qty_restamped_on_same_count(conn, acc):              # counted_qty 같은 값으로 UPDATE → 그 사이 바뀐 stock_qty로 다시 찍힘
def test_book_qty_kept_on_reason_only_update(conn, acc):           # reason만 UPDATE → book_qty 그대로
def test_history_request_product_unique(conn, acc):                # (request_id, product_id) 두 번 → UniqueViolation
def test_admin_action_new_values(conn, acc):                       # CLOSE_COUNTING · ALERT_RESOLVE INSERT 통과
```

`test_close_blocking.py`에 `test_v_reassign_wait_rule`: 네 줄(로봇 있음 · 없음+0 · 없음+1 · 다른 상태)을 만들고 뷰가 "없음+0" 한 줄만 낸다.

- [ ] **Step 2: 실패를 확인한다**

Run: `cd design/db && IFP_PG_DSN=service=ifp_test_admin python -m pytest tests/test_close.py tests/test_close_blocking.py -q`
Expected: 위 새 시험들 FAIL(잠금 없이 통과 · 뷰 없음 · 표 없음)

- [ ] **Step 3: `order_db.dbml`에 표를 더하고 `bash design/db/tools/gen_sql.sh`로 `order_db.sql`을 다시 만든다.** 노트는 "실사 저장 이력 (U5, 7회차 마감). 저장 한 번 = 상품마다 한 줄, request_id는 Idempotency-Key".

- [ ] **Step 4: `order_db_extra.sql`을 Interfaces대로 고친다.** 도우미(`helpers.py`)도 고친다. 기존 시험 중 트리거가 잠금을 직접 잡는 것에 기대던 것(`test_confirm_txn_blocks_concurrent_ship` 등)은 도우미의 `lock_7001`로 같은 뜻을 유지한다.

- [ ] **Step 5: 마이그레이션 파일을 쓴다.** 머리 주석 세 줄은 기존 파일(`2026-12-10-c15-close-blocking.sql`)과 같은 모양("이미 있는 DB용", "배포 순서: DB → 브리지", "두 번 돌려도 된다"는 `CREATE OR REPLACE` · `IF NOT EXISTS`로 지킴). `admin_action` CHECK 목록은 지금 `order_db_extra.sql`의 목록 전체(`REQUEUE_TRIP` 포함)에 새 값 둘을 더한 것.

- [ ] **Step 6: 권한을 맞춘다.** C-14 마이그레이션(TT-77)이 이미 dev에 있으면 이 마이그레이션 맨 끝에 새 표 · 시퀀스 · 뷰 · 함수의 GRANT를 더하고, 허용 시험에 브리지 계정의 `stock_count_history` INSERT, `stock_close.hold_acked_at` · `release_acked_at` UPDATE, `run_state` UPDATE를 넣는다. 아직 없으면 같은 목록을 마이그레이션 머리 주석에 "C-14에서 줄 권한"으로 적고 TT-77 담당에게 알린다. 마감 트리거는 다른 표에 쓰지 않으므로 `SECURITY DEFINER`를 쓰지 않는다.

- [ ] **Step 7: 시험 전체를 돌린다**

Run: `cd design/db && IFP_PG_DSN=service=ifp_test_admin python -m pytest tests -q`
Expected: 모두 PASS

- [ ] **Step 8: 마이그레이션을 빈 옛 판 DB에 적용해 본다**

Run: `git show origin/dev:design/db/order_db.sql > /tmp/old.sql; git show origin/dev:design/db/order_db_extra.sql > /tmp/old_extra.sql` 뒤 임시 DB에 두 파일 → 마이그레이션 두 번 적용
Expected: 오류 없음, `\d stock_count_history`가 보임

- [ ] **Step 9: 설계 문서([DB] 4.10 · 4.11 · 4.12 · 5절)와 `design/db/README.md`의 "`book_qty`는 확정 때" 문장을 "실사 저장 때 트리거가 찍음(C-4 ①)"으로, 잠금 설명을 C-4 ②로 고친다.**

- [ ] **Step 10: Commit**

```bash
git add design/db docs/superpowers/specs/2026-11-18-order-db-design.md
git commit -m "feat(db): 마감 DB 층 — 7001 앱 선잠금 확인, 재배정 대기 뷰, book_qty 찍기, 실사 이력 표 (C-13)"
```

---

### Task 2: 인터페이스 명세 3.1을 먼저 적는다 (IR-91)

**Files:**
- Modify: `docs/설계/인터페이스_명세.md` 3.1 표 · `work_state` 줄 · 머리 판 번호와 이력, `docs/설계/설계_검토_사항.md` Q-07 "남은 것"

**Interfaces:**
- Produces (문서, Task 8 · 9가 따름):
  - `POST /api/admin/close` 본문 `{account_id}` → 202 `{close_id, status, run_mode}`
  - `POST /api/admin/close/{close_id}/counting` 본문 `{account_id}` → 202 같은 모양
  - `PUT /api/admin/close/{close_id}/counts` 본문 `{account_id, items:[{product_id, counted_qty?, reason?, note?}]}` → 202 `{items:[{product_id, counted, has_diff, reason, note}]}`
  - `POST /api/admin/close/{close_id}/confirm` 본문 `{account_id, alerts:[{alert_id, resolution}]}` → 202 `{close_id, status, run_mode, adjusted, recheck_short}`
  - `POST /api/admin/close/{close_id}/cancel` 본문 `{account_id, note?}` → 202 `{close_id, status, run_mode}`
  - 공통: ADMIN · DEV만(403 `NOT_ADMIN`), `Idempotency-Key` UUID 필수(400), 같은 키 다른 본문 409 `IDEMPOTENCY_CONFLICT`, 잠금 대기 503 `BUSY` + `Retry-After: 1`, 시험 모드 409 `TEST_MODE`, 그리고 Global Constraints의 코드들. 모르는 칸은 거절.
  - `POST /api/admin/run_mode` 오류에 409 `CLOSING` 추가.
  - `work_state`에 `close`: 없으면 `null`, 있으면 `{close_id, phase, started_at, hold_acked_at, counting_started_at, finished_at, in_flight:[trip_id], blockers:[code]}`. `phase`: `WAIT_HOLD` · `WAITING` · `COUNTING` · `CONFIRMED` · `CANCELLED`(끝난 것은 다음 마감 전까지). 관리자 스냅샷에 `close_counts`(진행 중 마감의 저장 상태, 수량 · 장부 값 없음).

- [ ] **Step 1: 명세를 고친다.** 판 번호를 하나 올리고 이력 줄을 쓴다.
- [ ] **Step 2: contract 검사** — Run: `python tools/ci/check_contract.py --base origin/dev` (커밋 뒤) → 통과. ROS 인터페이스는 바뀌지 않았으므로 `contract.yaml`은 그대로.
- [ ] **Step 3: Commit** — `git commit -m "docs(명세): 마감 API · work_state.close · 409 CLOSING (IR-91)"`

---

### Task 3: 작업 모드 — 쓰기 도우미 분리와 마감 중 409 `CLOSING`

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/run_mode.py:37-107`
- Test: `pc/service_bridge/test/test_run_mode.py`

**Interfaces:**
- Produces: `write_run_mode(conn, mode: str, account_id: int | None, via: str, close_id: int | None = None) -> str` — 부르는 쪽이 이미 `run_state FOR UPDATE`를 쥔 트랜잭션 안에서 부른다. 이전 값을 돌려준다. 값이 바뀌었을 때만 `run_state`를 고치고 `admin_action`(`SERVICE_PAUSE` · `SERVICE_RESUME`, `result LOCAL`, `request_id` NULL, `close_id`, `payload {from, to, via}`) 한 줄을 쓴다. 바뀌지 않으면 아무것도 쓰지 않는다.
- Produces: `set_run_mode`는 그대로의 시그니처. `_set`이 `FOR UPDATE` → 같은 키 확인 → **별도 SELECT**로 `stock_close`에 `IN_PROGRESS`가 있으면 `PlaceError(409, "CLOSING", "마감 중에는 작업 모드를 바꿀 수 없음")`. 버튼 쓰기는 지금처럼 같은 값이어도 기록을 남긴다(`via="button"`, 키 있음) — 이 길은 `write_run_mode`를 쓰지 않고 지금 코드를 유지한다.

- [ ] **Step 1: 실패하는 시험**

```python
def test_run_mode_rejected_while_closing(conn, admin):   # IN_PROGRESS 마감 줄을 만든 뒤 RUN · PAUSE 모두 PlaceError 409 CLOSING, run_state · admin_action 그대로
def test_run_mode_replay_wins_over_closing(conn, admin):  # 마감 전에 성공한 키를 마감 중 다시 보냄 → 처음 답(replayed=True)
def test_write_run_mode_writes_only_on_change(conn, admin):  # PAUSE→PAUSE: 줄 0개, PAUSE→RUN: SERVICE_RESUME 한 줄, payload via="close", close_id 채움
```

(마감 줄은 시험 안에서 `SELECT pg_advisory_xact_lock(7001)` 뒤 INSERT로 만든다. Task 1 트리거 때문)

- [ ] **Step 2: 실패 확인** — Run: `IFP_PG_DSN=service=ifp_test_admin python -m pytest pc/service_bridge/test/test_run_mode.py -q` → 새 셋 FAIL
- [ ] **Step 3: 구현** (`write_run_mode`, `_set`의 마감 검사)
- [ ] **Step 4: 통과 확인** — 같은 명령, 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): 작업 모드 쓰기 도우미 분리, 마감 중 변경은 409 CLOSING (C-1d)"`

---

### Task 4: 막는 운반 건 목록이 뷰의 재배정 대기를 씀

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/blocking.py:15-45`
- Test: `pc/service_bridge/test/test_blocking.py`

**Interfaces:**
- Consumes: 뷰 `v_reassign_wait`(Task 1)
- Produces: `blocking_trips(conn) -> list[BlockingTrip]` 시그니처 그대로. `reassign_wait`는 `EXISTS (SELECT 1 FROM v_reassign_wait w WHERE w.trip_id = b.trip_id)`로 SQL에서 구한다. 새 함수 `hard_blocking(trips: list[BlockingTrip]) -> list[BlockingTrip]` = `reassign_wait`가 아닌 것(마감 · 전환이 같이 씀). docstring의 "마감에서 막을지는 정하지 않았다"를 "재배정 대기는 마감 · 전환 모두 막지 않는다(7회차 설계 8장 ③)"로 고친다.

- [ ] **Step 1: 실패하는 시험** — `test_reassign_wait_needs_zero_placed`: 로봇 없는 `FILLING_PAUSE`에 `qty_placed` 1 → `reassign_wait=False`. `test_hard_blocking_drops_reassign_wait`.
- [ ] **Step 2: 실패 확인** — `python -m pytest pc/service_bridge/test/test_blocking.py -q`
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인**
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): 재배정 대기 판정을 DB 뷰 하나로 (C-2, U-12 수량 조건)"`

---

### Task 5: `core/close.py` — 시작 · 취소와 작업 모드 복원

**Files:**
- Create: `pc/service_bridge/service_bridge/core/close.py`
- Modify: `pc/service_bridge/service_bridge/core/mode_switch.py`(`current_switch`만)
- Test: `pc/service_bridge/test/test_close.py` (새)

**Interfaces:**
- Consumes: `write_run_mode`(Task 3), `blocking_trips` · `hard_blocking`(Task 4)
- Produces:

```python
CLOSE_SETTLE_SEC = 10.0

@dataclass(frozen=True)
class CloseOk:
    close_id: int
    status: str            # IN_PROGRESS · CONFIRMED · CANCELLED
    run_mode: str          # 이 전이 뒤 run_state 값
    replayed: bool = False
    adjusted: tuple[dict, ...] = ()       # 확정만: [{product_id, change_qty}]
    recheck_short: tuple[str, ...] = ()   # 확정만: fn_recheck_rejects() 주문 번호

def start_close(conn, account_id: int, key: str, *, switching: bool) -> CloseOk | PlaceError
def cancel_close(conn, close_id: int, account_id: int, key: str, note: str | None) -> CloseOk | PlaceError
```

- `mode_switch.current_switch()`: 모듈 값 `_current: SwitchState | None = None`을 돌려준다(나머지 함수는 그대로 `NotImplementedError`). 웹이 `switching=current_switch() is not None`을 넘긴다. 전환 쪽에서 마감을 거절하는 일은 TM-03 몫이다.
- 트랜잭션 순서(시작): `pg_advisory_xact_lock(7001)` → 같은 키 확인(`admin_action.request_id`, 행동이 `CLOSE_START`가 아니면 409 `IDEMPOTENCY_CONFLICT`, 맞으면 처음 답) → `switching`이면 409 `CLOSE_BLOCKED {reasons:[{code:"MODE_SWITCHING"}]}` → 진행 중 마감이 있으면 409 `CLOSING` → `run_state FOR UPDATE`로 `before` → INSERT `stock_close` → `write_run_mode(conn, "PAUSE", account_id, "close", close_id)` → `admin_action CLOSE_START(request_id=key, close_id, result LOCAL, payload {run_mode_before})`.
- 종료(취소 · 확정 공통 꼬리 `_finish`): `run_state FOR UPDATE` → `before`(= `CLOSE_START.payload.run_mode_before`)로 `write_run_mode(..., "close", close_id)` → `stock_close` 상태 · `finished_at` · `finished_by` · `note` 갱신, `before == "PAUSE"`면 같은 UPDATE에서 `release_acked_at = now()` → `admin_action CLOSE_CONFIRM | CLOSE_CANCEL`(키, `payload {run_mode_before, run_mode_after, adjusted, recheck_short}`)을 **마지막에** 쓴다(Task 7의 번호 비교가 이 순서에 기댄다).
- 취소 검사: 없는 번호 404 `UNKNOWN_CLOSE`, 끝난 마감 또는 `OPS_RESUME` 409 `CLOSE_STATE {phase}`.
- `_KeyRace` 처리는 `run_mode.set_run_mode`와 같은 모양(SAVEPOINT 뒤 `admin_action_request_id_key` 충돌 → 새 트랜잭션에서 처음 답).

- [ ] **Step 1: 실패하는 시험**

```python
def test_start_pauses_and_records(conn, admin):        # RUN에서 시작 → run_state PAUSE, admin_action 두 줄(SERVICE_PAUSE via=close · CLOSE_START payload.run_mode_before="RUN"), stock_close IN_PROGRESS
def test_start_from_paused_writes_one_row(conn, admin): # PAUSE에서 → CLOSE_START 한 줄만
def test_start_while_open_is_409_closing(conn, admin)
def test_start_while_switching_is_close_blocked(conn, admin)   # reasons == [{"code": "MODE_SWITCHING"}], 아무것도 안 씀
def test_start_replay_same_key(conn, admin)                    # replayed=True, 줄 수 그대로
def test_cancel_restores_run(conn, admin)                      # RUN 시작 → 취소 → run_state RUN, SERVICE_RESUME 줄 번호 < CLOSE_CANCEL 줄 번호, release_acked_at NULL
def test_cancel_keeps_counts_and_stock(conn, admin)            # (사례 2) 실사 저장 뒤 취소 → stock_count · stock_count_history 그대로, stock_qty 그대로, CLOSE_ADJUST 0줄
def test_cancel_from_paused_acks_release_now(conn, admin)      # PAUSE 시작 → 취소 → release_acked_at NOT NULL, run_state PAUSE
def test_cancel_finished_is_close_state(conn, admin)
def test_run_mode_api_vs_start_race(conn_factory, admin)       # 두 순서: API가 먼저 커밋하면 run_mode_before가 그 값, 마감이 먼저면 API 409 CLOSING (두 연결, 하나가 run_state 잠금을 쥔 채 대기)
```

- [ ] **Step 2: 실패 확인** — `python -m pytest pc/service_bridge/test/test_close.py -q`
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인**
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): 마감 시작 · 취소와 시작 전 작업 모드 복원 (C-1a · C-1c)"`

---

### Task 6: `core/close.py` — 실사 열기 · 실사 저장 · 확정

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/close.py`
- Test: `pc/service_bridge/test/test_close.py`

**Interfaces:**
- Produces:

```python
COUNT_REASONS = ("COUNT_DIFF", "RECOGNITION_ERROR", "DAMAGE_FOUND", "LOST", "INPUT_ERROR", "OTHER")
RESOLUTIONS = ("COUNTED_ALREADY", "NO_STOCK_IMPACT")
BLOCKING_ALERT_SQL: str   # Global Constraints의 알림 조건, SELECT alert_id, code, message FROM alert a WHERE ...

@dataclass(frozen=True)
class CountItem:
    product_id: int
    counted_set: bool          # 요청에 counted_qty 칸이 있었는가
    counted_qty: int | None    # 칸이 있고 null이면 빈칸으로 되돌림
    reason_set: bool
    reason: str | None
    note: str | None

@dataclass(frozen=True)
class CountsOk:
    items: tuple[dict, ...]    # [{product_id, counted: bool, has_diff: bool, reason, note}] 저장한 상품만
    replayed: bool = False

def open_counting(conn, close_id: int, account_id: int, key: str, *, now_sec: float | None = None) -> CloseOk | PlaceError
def save_counts(conn, close_id: int, account_id: int, key: str, items: list[CountItem]) -> CountsOk | PlaceError
def confirm_close(conn, close_id: int, account_id: int, key: str, resolutions: dict[int, str]) -> CloseOk | PlaceError
def close_blockers(conn, close_id: int, step: str, resolutions: dict[int, str] | None = None) -> list[dict]
    # step "counting": HOLD_NOT_ACKED · HOLD_SETTLING{wait_s} · IN_FLIGHT{trip_ids}
    # step "confirm":  IN_FLIGHT · NOT_COUNTED · NO_REASON · STOCK_MOVED · OPEN_ALERTS{alerts:[{alert_id, code, message}]} (resolutions에 없는 것만)
```

- `open_counting`: 7001 배타 → 키 확인(`CLOSE_COUNTING`) → 없는 번호 404, 끝났거나 이미 실사 중이면 409 `CLOSE_STATE` → `close_blockers(step="counting")`가 비지 않으면 409 `CLOSE_BLOCKED` → `counting_started_at = now()` → `admin_action CLOSE_COUNTING`. `HOLD_SETTLING.wait_s`는 DB `now()`와 `hold_acked_at` 차이로 구하고 올림한 정수.
- `save_counts`: 7001 **공유** → 키가 `stock_count_history`에 있으면 같은 `close_id` · 같은 상품 집합일 때 지금 값으로 `CountsOk(replayed=True)`, 다르면 409 `IDEMPOTENCY_CONFLICT` → 실사가 열린 진행 중 마감이 아니면 409 `CLOSE_STATE` → 상품마다 UPSERT(`counted_set`이면 `counted_qty`를 SET에 넣음 → 트리거가 다시 찍음, `reason_set`이면 `reason` · `note`) → 상품마다 이력 한 줄. 검사(400 `BAD_REQUEST`): 음수, 사유 목록 밖(`TEST_RUN` 포함), `OTHER`에 메모 없음, 같은 상품 두 번. 모르는 상품은 422 `UNKNOWN_PRODUCT`.
- `confirm_close`: 7001 배타 → 키 확인(`CLOSE_CONFIRM`) → 상태 검사 → `resolutions`의 알림이 막는 알림 목록 밖이거나 사유가 `RESOLUTIONS` 밖이면 400 → `close_blockers(step="confirm", resolutions)`가 비지 않으면 409 `CLOSE_BLOCKED` → 알림마다 `status='RESOLVED', resolved_at=now(), resolved_by` + `admin_action ALERT_RESOLVE(alert_id, close_id, payload {resolution})` → `diff_qty <> 0`인 행마다 원장 `CLOSE_ADJUST`(`count_id`, `change_qty = diff_qty`) → `stock_close` `CONFIRMED`(트리거 최종 검사) → `SELECT order_id FROM fn_recheck_rejects()`(읽기만) → `_finish`(Task 5). `STOCK_MOVED`는 조정 **전에** `product.stock_qty <> stock_count.book_qty`로 본다.

- [ ] **Step 1: 실패하는 시험**

```python
def test_counting_blocked_reasons(conn, admin)          # ack 없음 → HOLD_NOT_ACKED; ack 3초 전 → HOLD_SETTLING wait_s in (7, 8); ASSIGNED 하나 → IN_FLIGHT trip_ids
def test_counting_opens_after_settle(conn, admin)       # hold_acked_at = now() - 11s, 막는 건 없음 → counting_started_at, CLOSE_COUNTING 줄
def test_counting_ignores_reassign_wait(conn, admin)
def test_counts_blank_zero_absent(conn, admin)          # (Review Focus 4) null → counted_qty NULL; 0 → 0; 칸 없음 + reason만 → counted_qty · book_qty 그대로
def test_counts_replay_no_restamp(conn, admin)          # 같은 키 재전송 → 이력 줄 수 그대로, book_qty 그대로 (그 사이 출고가 있어도)
def test_counts_reject_test_run_and_other_without_note(conn, admin)
def test_confirm_blocked_reasons(conn, admin)           # NOT_COUNTED · NO_REASON · STOCK_MOVED(저장 뒤 SHIP) · OPEN_ALERTS(NEGATIVE_STOCK) 각각
def test_late_ship_before_confirm_then_recount(conn, admin)  # (사례 4) 저장 뒤 늦은 SHIP → 확정 409 STOCK_MOVED → 그 상품 다시 저장 → 확정 통과, 그 상품 CLOSE_ADJUST는 (센 수 − 출고 뒤 장부)로 한 번만
def test_confirm_late_report_rule(conn, admin)          # LATE_REPORT: NOT_ALLOWED+SHIPPED+placed>0 막음, STALE_EPOCH 막지 않음, placed 모두 0 막지 않음
def test_confirm_with_resolutions(conn, admin)          # 알림 RESOLVED + ALERT_RESOLVE 줄, CLOSE_ADJUST는 차이 행만, recheck_short 목록, 주문 상태 그대로, run_state 복원
def test_confirm_replay_same_answer(conn, admin)        # 같은 키 → adjusted · recheck_short 처음 답, 원장 줄 수 그대로
def test_rejected_confirm_same_key_rechecks(conn, admin)  # 409 뒤 문제를 고치고 같은 키로 → 통과
def test_ship_during_confirm_retries_after(conn_factory, admin)  # (Review Focus 1) 확정 트랜잭션이 7001을 쥔 동안 reports.apply_report SHIP → accepted=False; 확정 커밋 뒤 같은 번호 → APPLIED, 재고 한 번만 차감
```

- [ ] **Step 2: 실패 확인**
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — `python -m pytest pc/service_bridge/test/test_close.py -q`, 그리고 기존 `test_reports.py · test_stock.py`도 PASS
- [ ] **Step 5: 확정 시간을 잰다.** 상품 20개 · 차이 10개 · 알림 3개로 `confirm_close`가 1.5초(`statement_timeout`) 안에 끝나는지 시험 하나(`test_confirm_fits_timeouts`)로 남긴다(C-7, IR-50).
- [ ] **Step 6: Commit** — `git commit -m "feat(bridge): 실사 열기 · 실사 저장 · 확정 (C-1b · C-4 · C-5 · C-6 · C-3)"`

---

### Task 7: 정지 · 재개 반영 기록 (`hold_acked_at` · `release_acked_at`)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/close.py`, `pc/service_bridge/service_bridge/ros/run_mode_sender.py:61-76`(`_tick`)
- Test: `pc/service_bridge/test/test_close.py`, `pc/service_bridge/test/test_run_mode_sender.py`

**Interfaces:**
- Produces: `record_acks(conn, *, pause_applied: bool, run_applied: bool) -> None`
  - `pause_applied`: `UPDATE stock_close SET hold_acked_at = now() WHERE status = 'IN_PROGRESS' AND hold_acked_at IS NULL AND (SELECT run_mode FROM run_state WHERE id = 1) = 'PAUSE'`
  - `run_applied`: 가장 최근에 끝난 마감 `c`에 대해 `c.release_acked_at IS NULL`, `run_state = 'RUN'`, 그리고 `c`의 `CLOSE_CONFIRM` · `CLOSE_CANCEL` 줄보다 `action_id`가 큰 `SERVICE_PAUSE` · `SERVICE_RESUME` 줄이 **없을 때만** `release_acked_at = now()`.
- `RunModeSender._tick`: DB 읽기와 같은 연결 블록에서, `view = self._watch.view(now)`, `boot = current_boot_id()`로 `record_acks(conn, pause_applied=(view == "RUNNING" and self._sync.is_applied(boot, "PAUSE")), run_applied=(view == "RUNNING" and self._sync.is_applied(boot, "RUN")))`. 실패는 지금의 읽기 실패처럼 경고 로그만.

- [ ] **Step 1: 실패하는 시험**

```python
# test_close.py (ROS 없음)
def test_record_acks_hold_once(conn, admin)                     # 두 번 불러도 hold_acked_at 그대로
def test_hold_ack_when_started_paused(conn, admin)              # (Review Focus 2) PAUSE에서 시작한 마감도 적힘
def test_record_acks_not_when_run(conn, admin)                  # run_state RUN이면 pause_applied여도 안 씀
def test_release_ack_after_restore(conn, admin)                 # RUN 시작 → 확정 → run_applied → release_acked_at
def test_release_ack_skips_after_manual_mode_change(conn, admin)  # (Review Focus 3) 확정 뒤 관리자 PAUSE → RUN을 누름 → 안 씀
# test_run_mode_sender.py (ROS)
def test_tick_records_hold_ack_when_running_and_applied(make_env, seeded, conn)
def test_tick_no_ack_when_lost(make_env, seeded, conn)
```

- [ ] **Step 2: 실패 확인** — `python -m pytest pc/service_bridge/test/test_close.py pc/service_bridge/test/test_run_mode_sender.py -q`(ROS 환경)
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인**
- [ ] **Step 5: Commit** — `git commit -m "feat(bridge): central 정지 · 재개 반영을 마감에 기록 (C-1b · C-1c)"`

---

### Task 8: 웹 — 마감 API 다섯, `work_state.close`, 스냅샷 복원

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/app.py`, `web/listener.py:63-75`, `core/snapshot.py:100-117`, `core/close.py`
- Test: `pc/service_bridge/test/test_web.py`

**Interfaces:**
- Consumes: Task 5 · 6 · 7의 함수, `mode_switch.current_switch`
- Produces:
  - `close.read_close_view(conn) -> dict | None` — 가장 최근 마감 한 줄로 명세 모양(`phase`는 `IN_PROGRESS`면 `hold_acked_at`/`counting_started_at` 유무로, 끝났으면 상태), `in_flight`는 `hard_blocking(blocking_trips(conn))`의 `trip_id`, `blockers`는 진행 중이면 `close_blockers(step="counting" | "confirm")`의 `code`만.
  - `close.close_counts(conn) -> list[dict]` — 진행 중 마감의 저장 상태(`counted`, `has_diff`, `reason`, `note`).
  - `snapshot.work_state(mode, central, run_mode, close=None)`, `admin_snapshot(..., close=None, close_counts=None)`가 `work_state.close`와 최상위 `close_counts`를 싣는다.
  - `run_listener(..., on_status: Callable[[dict], Awaitable[None]] | None = None)` — 순번 없는 알림을 버리지 않고 `on_status(payload)`로 넘긴다.
  - `app.state.close`(LatestBox, 처음 `None`)와 `request_close()` 일꾼(재고 일꾼과 같은 모양: 하나만, 도는 동안 온 요청은 한 번 더 읽기로 묶음). 부르는 때: `stock_close` 알림, `trip_changed` · `alert_raised` · `alert_resolved` 사건, 마감 API 성공, 그리고 `robots_ticker`가 1초마다 `phase`가 `WAIT_HOLD` · `WAITING`일 때. 상자 버전이 바뀌면 `work_state`를 다시 보낸다.
  - 마감 API 다섯(Task 2 모양). 시험 모드면 처음에 409 `TEST_MODE`. 성공하고 다시 온 요청이 아니면 `wake_run_mode()`(시작 · 확정 · 취소), `_send_stock()`(확정), `request_close()`.
  - `PUT counts` 본문 모델은 `counted_qty`를 `int | None`으로 받고 칸이 있었는지는 `model_fields_set`으로 본다.

- [ ] **Step 1: 실패하는 시험** (`test_web.py`)

```python
def test_close_api_auth_and_key(client, ...)          # 403 NOT_ADMIN, 400 키 없음 · UUID 아님, 404 UNKNOWN_ACCOUNT
def test_close_api_test_mode_409(test_client_test_mode)
def test_run_mode_409_closing_during_close(client, ...)
def test_order_503_service_paused_during_close(client, ...)   # C-1e
def test_close_full_flow(client, ...)                  # 시작 → (record_acks · hold_acked_at 11초 전으로 고침) → 실사 열기 → 저장 → 확정 202, work_state.close phase가 WAIT_HOLD → WAITING → COUNTING → CONFIRMED 순서로 옴
def test_close_blocked_detail_matches_view(client, ...)  # 409 CLOSE_BLOCKED IN_FLIGHT trip_ids == work_state.close.in_flight (사례 5)
def test_snapshot_restores_close(client, ...)          # (Review Focus 5) 저장 뒤 새 스냅샷의 work_state.close · close_counts가 같음
def test_stock_close_notify_pushes_work_state(client, ...)
```

- [ ] **Step 2: 실패 확인** — `python -m pytest pc/service_bridge/test/test_web.py -q`
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — 브리지 시험 전체: `IFP_PG_DSN=service=ifp_test_admin python -m pytest pc/service_bridge/test -q` → 모두 PASS
- [ ] **Step 5: Commit** — `git commit -m "feat(web): 마감 API · work_state.close · 스냅샷 복원 (C-7 · C-8 · C-9)"`

---

### Task 9: 관리자 화면 — 마감 패널

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/static/admin/state.js`, `app.js`, `index.html`, `style.css`
- Test: `pc/service_bridge/service_bridge/web/static/test/admin.test.js`

**Interfaces:**
- Consumes: Task 2의 API · WS 모양
- Produces (`state.js`, 순수 함수):

```js
export const RECOUNT_WARN_PRODUCTS = 3;
export function closeView(s)            // {phase, canStart, canOpenCounting, canConfirm, canCancel, waitTrips:[{trip_id, status, reason}], blockerTexts:[string]}
export function countPayload(rows)      // rows: [{product_id, text, reason, note, touched}] → {items:[...]} 또는 {error}; 빈 글 "" → counted_qty null, 손대지 않은 줄은 칸을 넣지 않음
export function recountWarning(counts)  // has_diff 상품 수 >= RECOUNT_WARN_PRODUCTS
export function confirmAlertRows(body)  // 409 OPEN_ALERTS detail → [{alert_id, code, message, resolution: ""}]
```

- `runModeButton(s)`: 진행 중 마감이면 `{..., disabled: true, note: "마감 중이라 할 수 없습니다."}`. `applyRunModeReply`: 409 `CLOSING`이면 `runModeError = "마감 중이라 할 수 없습니다."`, 그 밖의 409는 지금 문구.
- `applyMessage`: `work_state.close` · 스냅샷 `close_counts`를 `s.close` · `s.closeCounts`에 넣는다.
- 화면(`app.js`): [마감 시작](확인 창: "새 배정을 멈추고 진행 중인 작업이 끝나면 실사를 엽니다"), 기다리는 운반 건 목록(번호 · 상태 · 사유), [실사 열기], 상품별 입력 표(장부 수량 칸 없음, 사유 고르기에 `TEST_RUN` 없음, `OTHER`면 메모), [저장], 재실사 권고 문구, [확정](409 `OPEN_ALERTS`면 알림마다 처리 사유를 고르는 창 → 새 키로 다시 보냄), 확정 결과(조정 상품 수, 재고가 모자랄 수 있는 대기 주문 목록), [마감 취소](메모). 시험 모드면 패널 버튼을 모두 끄고 "시험 모드에서는 마감하지 않습니다"를 보인다. 사유 표시 글: `COUNT_DIFF` 셈 차이 · `RECOGNITION_ERROR` 인식 오류 · `DAMAGE_FOUND` 파손 발견 · `LOST` 분실 · `INPUT_ERROR` 입력 오류 · `OTHER` 기타. 까닭 글: `HOLD_NOT_ACKED` "정지 반영을 기다리는 중" · `HOLD_SETTLING` "늦은 보고를 기다리는 중(n초)" · `IN_FLIGHT` "진행 중인 운반 건이 있음" · `NOT_COUNTED` "세지 않은 상품이 있음" · `NO_REASON` "차이 사유가 없음" · `STOCK_MOVED` "센 뒤 재고가 바뀜, 다시 세 주세요" · `OPEN_ALERTS` "처리할 알림이 있음" · `MODE_SWITCHING` "운영 모드를 바꾸는 중".

- [ ] **Step 1: 실패하는 시험** (`admin.test.js`) — 단계별 버튼(`closeView` 다섯 단계), `countPayload` 빈칸 · 0 · 안 건드림 · 음수 오류 · `OTHER` 메모 없음 오류, `recountWarning` 2 → false · 3 → true, `runModeButton` 마감 중 꺼짐, `applyRunModeReply` 409 `CLOSING` 문구, `confirmAlertRows`.
- [ ] **Step 2: 실패 확인** — Run: `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` → 실패 수 > 0
- [ ] **Step 3: 구현** (`state.js` 먼저, 그다음 `index.html` · `app.js` · `style.css`)
- [ ] **Step 4: 통과 확인** — 같은 명령, `결과: 통과 N · 실패 0`
- [ ] **Step 5: 손으로 본다** — 가짜 fleet 실행(`pc/service_bridge/README.md`)으로 관리자 화면을 열어 한 바퀴(시작 → 실사 열기 → 저장 → 확정)
- [ ] **Step 6: Commit** — `git commit -m "feat(admin): 마감 패널, 마감 중 작업 모드 버튼 끄기 (C-1d · C-8 · C-10)"`

---

### Task 10: 손 시험 절차 · 예행 준비 · 마무리 문서

**Files:**
- Modify: `pc/service_bridge/README.md`(손 시험 절차), `docs/superpowers/specs/2026-12-15-sprint7-closing-design.md`(판 기록에 구현 반영 줄), `reports/스프린트_7회차/주문-운영-로드맵.md`(C-13 상태), `docs/설계/백엔드_검토_목록.md`(마감 항목 상태)

- [ ] **Step 1: README에 손 시험 절차를 적는다.** 설계 6장 필수 사례 1 ~ 3 순서: seed `RUN` → 나뉜 주문 하나(첫 건 출고) + 보통 주문 하나 → 마감 시작 → `hold_acked_at` 확인(`SELECT`) → 10초 → 실사 열기(남은 나뉜 건이 있어도) → 저장 → 확정 → `RUN` → 남은 건 배정. 사례 2(PAUSE에서 확정, RUN · PAUSE 시작 각각 취소), 사례 3(마감 중 두 버튼 꺼짐 · API 409). 마이그레이션 적용 명령(`psql -f design/db/migrate/2026-12-16-c13-close.sql`)과 배포 순서(DB → 브리지).
- [ ] **Step 2: 전체 시험** — `ruff check .`; DB 시험; 브리지 시험; 화면 시험; `bash tools/ci/run_ros_local.sh service_bridge`(마지막 줄 `run_ros_local: 통과`)
- [ ] **Step 3: 설계 6장 자동 시험 목록과 대조한다.** 늦은 출고(Task 6), 재전송(Task 5 · 6), 작업 모드 경합(Task 5), 이미 PAUSE에서 시작 · 마감 뒤 RUN(Task 7), 화면 · API · DB 차단 일치 · 재접속(Task 8). 전환 경합은 TM-03 진입점이 있을 때만 — 없으면 결과에 "미검증"으로 적는다.
- [ ] **Step 4: 문서 상태를 고친다.** 로드맵 C-13 줄, 백엔드 검토 목록의 마감 줄, 설계 판 기록.
- [ ] **Step 5: Commit** — `git commit -m "docs: 마감 손 시험 절차와 구현 반영 (C-13)"`

---

## 일정 (로드맵 4-1과 맞춤)

| 날 | Task |
|---|---|
| 12-15(화) 저녁 ~ 12-16(수) 오전 | 1 (마이그레이션은 C-14 · TM-06과 같은 날 넣음, 로드맵 1-4) |
| 12-16(수) | 2 · 3 · 4 · 5 · 6 · 7. **저녁 확인:** C-14 서비스 계정, TM-03 진입점 유무(설계 6장) |
| 12-17(목) | 8 · 9 · 10, 예행(필수 사례 1 ~ 3) |
| 12-18(금) | 5차 연동 시험 4-3의 7번 |
