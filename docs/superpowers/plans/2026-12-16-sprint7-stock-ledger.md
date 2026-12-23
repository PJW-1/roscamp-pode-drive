# 재고 이력(PR 2, AW-07) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 관리자가 현황 화면에서 상품별 재고 이력(원장)을 보고, 실사 중에는 남은 수량만 가려 보게 한다.

**Architecture:** 브리지에 잠그지 않는 읽기 API `GET /api/admin/stock/ledger` 하나(SQL 한 문장, 원장 → 실사 표 · 계정 표 LEFT JOIN)를 더한다. 화면은 줄 → 칸 글 변환과 가림 판단을 `admin/state.js` 순수 함수로 두고, `admin/app.js`가 "재고 마감" 칸 아래에 표를 그린다. DB 구조 변경 없음.

**Tech Stack:** Python 3.12 · FastAPI · psycopg 3, 바닐라 ES 모듈, pytest, `test/run_headless.sh`.

**Spec:** `docs/superpowers/specs/2026-12-16-sprint7-closing-followup-design.md` v0.2 (5장 · 6장 PR 2 줄 · 7장 PR 2)

**계획 판:** v0.2 (12-17, codex 계획 검토 반영 — 판 기록은 문서 끝)

## Global Constraints

- 브랜치 `feat/sprint7-stock-ledger`, 최신 `dev`에서 PR #82(시험 모드) 병합을 확인한 뒤 땀. PR 1(`feat/sprint7-close-followup`)과 동시에 시작해도 되지만 병합은 PR 1 뒤(완료 조건). 예행 뒤라도 됨. PR 1이 고치는 `admin/state.js`의 `closeConfirmText` · `runModeBadge` 근처는 건드리지 않음.
- 줄 번호는 `feat/sprint7-test-mode` `cea5e19` 기준.
- 블라인드: 서버는 `qty_after`를 늘 보냄(결정 4 (가)). 가림은 화면에서만. 마감 단계가 `COUNTING`이거나, 연결이 끊긴 뒤 다시 연결되어 첫 상태(스냅샷)를 받기 전까지는 남은 수량 칸이 "가림".
- 화면 글은 한국어, "central" · "DB" · 내부 이름 없이. HTTP 오류는 안내문 한 줄로 보이고 오류 코드를 보이지 않음. 예외: 원장에 화면 이름표에 없는 사유 · 종류 코드가 있으면 그 코드를 그대로 보임(설계 5-2 "모르는 코드는 코드 그대로").
- 명세는 코드보다 먼저(IR-91): 명세 3.1에 `GET /api/admin/stock/ledger` 줄(쿼리 · 답 · 오류 · 신원 한계). PR 1의 v0.24가 아직 `dev`에 없으면 v0.24 "보탬", 있으면 v0.25. 병합 직전 `dev` 최신 판으로 다시 매김.
- 커밋 규칙 · 시험 명령(`IFP_PG_DSN=service=ifp_test_admin` 필수) · ROS 없는 수집 검사 · ruff는 PR 1 계획(`2026-12-16-sprint7-close-followup.md`) Global Constraints와 같음.
- 사유 이름표는 `common/words.js`에 재고 이력용으로 새로 둠. `OUTBOUND_REASONS`(`common/words.js:260`) · `CLOSE_REASONS`(`admin/state.js:856`)는 옮기거나 지우지 않음.

## Review Focus

1. 상품은 있는데 원장 기록이 하나도 없음 → 200 `{"product_id", "items": [], "next_before": null}`, 화면은 "기록이 없습니다." 한 줄. (Task 1 · 3 시험)
2. `before`가 가장 오래된 기록보다 작거나 같음 → 200 빈 `items`, `next_before: null`. (Task 1 시험)
3. `limit` 경계: 200은 받고 201 · 0은 400, `before=0`은 400. (Task 2 시험)
4. 상품을 바꾼 직후 앞 상품의 늦은 답이 옴, 또는 [더 보기]를 연달아 누름 → 늦은 답은 버리고, 같은 쪽이 두 번 붙지 않음. (Task 4 시험)
5. 표를 보는 중에 마감이 `COUNTING`으로 바뀌거나 연결이 끊김 → 다시 읽지 않고도 남은 수량 칸이 "가림"으로 다시 그려지고, 다시 연결된 뒤 첫 스냅샷이 오기 전까지 가림이 유지됨. (Task 3 · 4 시험)

---

### Task 0 (컨트롤러): 브랜치와 명세

- [ ] 최신 `dev`에서 PR #82 병합 확인 뒤 `git switch -c feat/sprint7-stock-ledger dev`. 설계 v0.2와 이 계획이 `dev`에 없으면(PR 1 미병합) 이 계획(과 설계)을 브랜치에 넣고, spec-reviewer · decision-scout → 사용자 확인 → `--mark` → 커밋(훅 대상).
- [ ] 명세 3.1의 `GET /api/admin/stock/available` 줄(123행) 아래에 재고 이력 줄을 더함. 내용은 아래 Task 1 · 2의 Interfaces와 설계 5-1 그대로, 신원 한계 한 줄("`account_id`는 요청이 주는 번호이고 로그인 신원 확인은 없음, 다른 관리 API와 같음") 포함. 판 · 판 기록. spec-reviewer · decision-scout → 사용자 확인 → `--mark` → 커밋.
- [ ] 병합 직전: 최신 `dev`의 명세 판을 보고 머리 · 판 기록 번호를 다시 매김(PR 1 v0.24가 들어왔으면 v0.25, 비상정지 웹 PR이 끼면 다음 번호).

### Task 1: 원장 읽기 함수

**Files:**
- Create: `pc/service_bridge/service_bridge/core/stock_ledger.py`
- Test: `pc/service_bridge/test/test_stock_ledger.py`(새 파일, `conn` · `seeded` 고정 장치는 `test_stock.py`처럼)

**Interfaces:**
- Produces:
  - `LEDGER_LIMIT_DEFAULT = 50`, `LEDGER_LIMIT_MAX = 200`, `BIGINT_MAX = 9223372036854775807`
  - `read_ledger(conn, product_id: int, before: int | None, limit: int) -> dict | None` — 상품이 없으면 `None`. 있으면 `{"product_id", "items": [...], "next_before": int | None}`. 줄 칸: `ledger_id, created_at(ISO 문자열), entry_type, change_qty, qty_after, reason, note, actor, trip_id, close_id`.

- [ ] **Step 1: 실패하는 시험** — 시험 틀:
  - `seeded`(`tools/seed.py`)는 상품마다 입고(`INBOUND`) 원장 한 줄을 이미 만듦. 줄 수를 셀 때 이 한 줄을 넣어 셈.
  - 기록 없는 상품은 `INSERT INTO product (kind, name, updated_at) VALUES ('empty_x', '빈 상품', now())`로 따로 만듦.
  - 입고 줄 더하기: `INSERT INTO stock_ledger (product_id, entry_type, change_qty, reason, account_id) VALUES (%s, 'INBOUND', 1, 'REGULAR', %s)`(트리거가 `qty_after`를 채우는지 `order_db_extra.sql`에서 확인, 안 채우면 값을 직접 넣음).
  - 출고 줄: `test_stock.py`의 autouse `session` 고정 장치(18행, `bridge_session` fleet 세대 E)를 새 시험 파일에도 같게 두고, `lower_stock(conn, pid, 1)` 뒤 2개 담은 운반 건을 `ship(...)`(`test_stock.py:26`)으로 출고 → `SHIP` 줄 `change_qty -1`, `note "모자람 1"`.
  - 마감 조정 줄: `test_close.py`의 `_counting(conn, admin)` → `_save_all(conn, admin, close_id, seeded, mentos=(18, "OTHER", "상자 아래"))` → `confirm_close(conn, close_id, admin, key, {})` 순(재고 20에서 18로 센다고 보고 `CLOSE_ADJUST -2`). 도우미는 import하거나 같은 모양으로 옮김.
  - 시험:
    - `test_unknown_product_is_none`: `read_ledger(conn, 99999, None, 50) is None`.
    - `test_no_rows_is_empty`: 빈 상품 → `{"product_id": pid, "items": [], "next_before": None}`.
    - `test_newest_first_and_paging`: 시드 1줄 + 입고 4줄 = 5줄 → `limit=2` 첫 쪽 `ledger_id` 내림차순 2줄, `next_before == items[-1]["ledger_id"]`; 다음 쪽 2줄; 마지막 쪽 1줄(시드 줄) `next_before is None`; 가장 작은 `ledger_id`를 `before`로 → 빈 `items` · `None`; `before = BIGINT_MAX + 1` → 첫 쪽과 같음.
    - `test_close_adjust_takes_reason_note_close_from_count`: `CLOSE_ADJUST` 줄 `reason == "OTHER"`, `note == "상자 아래"`, `close_id == close_id`, `change_qty == -2`, `actor`가 관리자 이름.
    - `test_ship_row_has_trip_and_no_actor`: `SHIP` 줄 `trip_id`가 운반 건 번호, `actor is None`, `reason is None`, `note == "모자람 1"`.
    - `test_actor_is_name_or_login`: 입고 줄 처리자가 `account.name`, `UPDATE account SET name = NULL`인 계정이면 `login_id`.
- [ ] **Step 2:** `pytest pc/service_bridge/test/test_stock_ledger.py` → `ModuleNotFoundError`.
- [ ] **Step 3:** 구현. `before`가 `BIGINT_MAX`보다 크면 `None`으로 봄(커서 없음 = 첫 쪽). 상품 있음을 `SELECT 1 FROM product WHERE product_id = %s`로 먼저 확인. 본문은 한 문장: `stock_ledger l LEFT JOIN stock_count c ON c.count_id = l.count_id LEFT JOIN account a ON a.account_id = l.account_id WHERE l.product_id = %s AND (%s::bigint IS NULL OR l.ledger_id < %s) ORDER BY l.ledger_id DESC LIMIT limit + 1`. `reason`/`note`는 `entry_type IN ('CLOSE_ADJUST','SPOT_ADJUST')`면 `c.reason`/`c.note`, 아니면 `l.reason`/`l.note`. `actor = COALESCE(a.name, a.login_id)`. `close_id = c.close_id`. `limit + 1`번째 줄은 더 있는지만 보고 버림. 잠금 없음.
- [ ] **Step 4:** 통과. ruff 새 지적 0.
- [ ] **Step 5: 커밋** `feat(bridge): 재고 원장 읽기 read_ledger (AW-07 5-1)`

### Task 2: `GET /api/admin/stock/ledger`

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/app.py`(`get_stock_available` 바로 뒤, 971행 근처)
- Test: `pc/service_bridge/test/test_web.py`(1181행 `test_get_available` 근처)

**Interfaces:**
- Consumes: `read_ledger`, `LEDGER_LIMIT_DEFAULT` · `LEDGER_LIMIT_MAX`(Task 1), `current_account(conn, account_id, ADMIN_ROLES)`(`web/app.py:80`), `BUSY_ERRORS`(`:55`).
- Produces: `GET /api/admin/stock/ledger?account_id=&product_id=&before=&limit=` → 200 `read_ledger` 결과. 오류: 필수 값 빠짐 · 정수 아님 · `limit` 1~200 밖 · `before < 1` → 400 `BAD_REQUEST`(`from fastapi import Query`를 더하고 `Query(ge=, le=)` 검증 → 기존 `RequestValidationError` 처리기 `web/app.py:590`), 없는 계정 404 `UNKNOWN_ACCOUNT`, 역할 아님 403 `NOT_ADMIN`, 상품 없음 404 `UNKNOWN_PRODUCT`, `BUSY_ERRORS` → 503 `BUSY` + `Retry-After: 1`.

- [ ] **Step 1: 실패하는 시험** `test_get_stock_ledger`
  - 관리자 계정 · 상품으로 반출 한 번(`_outbound`, `test_web.py:1076`) → 200, `items[0]["entry_type"] == "OUTBOUND"`, `actor`가 관리자 이름.
  - 기록 없는 상품(따로 넣은 상품) → 200 `{"product_id": pid, "items": [], "next_before": None}`.
  - `account_id` 빠짐 · `product_id` 빠짐 · `product_id=abc` · `limit=0` · `limit=201` · `before=0` → 400 `BAD_REQUEST`; `limit=200` → 200.
  - 없는 계정 → 404 `UNKNOWN_ACCOUNT`; 고객 계정 → 403 `NOT_ADMIN`; `product_id=99999` → 404 `UNKNOWN_PRODUCT`.
  - `test_get_stock_ledger_busy_is_503`: `monkeypatch`로 `read_ledger`가 `PoolTimeout`을 올리게 → 503 `BUSY`, 응답 헤더 `Retry-After == "1"`.
  - `test_get_stock_ledger_reads_test_db_in_test_mode(client2, seeded, seeded2, conn, conn2)`: 두 DB의 같은 상품에 메모가 다른 입고 줄(운영 "운영 줄", 시험 "시험 줄")을 넣음 → NORMAL에서 읽으면 "운영 줄"만 → `client2.holder.swap("TEST", client2.bundle2)`(`test_web.py:1587`처럼) 뒤 읽으면 "시험 줄"만.
- [ ] **Step 2:** 실패 확인(404 Not Found).
- [ ] **Step 3:** 구현. 요청 하나는 `snap = db.current()`를 한 번 잡아 `snap.bundle.web_pool`로 계정 확인과 `read_ledger`를 같은 연결에서. `None`이면 `ApiError(PlaceError(404, "UNKNOWN_PRODUCT", "모르는 상품", {"product_id": ...}))`. `BUSY_ERRORS`는 반출 API(942행)와 같은 503.
- [ ] **Step 4:** 통과. 이 파일만 돌림.
- [ ] **Step 5: 커밋** `feat(bridge): GET /api/admin/stock/ledger 재고 이력 읽기 (AW-07 5-1)`

### Task 3: 줄 → 칸 글, 가림 판단

**Files:**
- Modify: `web/static/common/words.js`(새 표), `web/static/admin/state.js`(새 함수, 파일 끝 쪽)
- Test: `web/static/test/admin.test.js`, `web/static/test/words.test.js`
(이하 `web/static/`는 `pc/service_bridge/service_bridge/web/static/`)

**Interfaces:**
- Produces:
  - words.js `LEDGER_TYPE_TEXT = { INBOUND: "입고", OUTBOUND: "반출", SHIP: "주문 출고", CLOSE_ADJUST: "마감 조정", SPOT_ADJUST: "수시 조정" }`
  - words.js `LEDGER_REASON_TEXT` — 입고 `REGULAR` 정기 입고 · `ADDITIONAL` 추가 입고 · `INPUT_ERROR` 입력 오류 · `OTHER` 기타, 반출 `LOST` 분실 · `DAMAGED` 파손 · `EXPIRED` 유통기한, 마감 · 수시 `COUNT_DIFF` 셈 차이 · `RECOGNITION_ERROR` 인식 오류 · `DAMAGE_FOUND` 파손 발견 · `TEST_RUN` 운영 재개 마감 (`LOST` · `INPUT_ERROR` · `OTHER`는 한 번씩, 같은 화면 말).
  - words.js `LEDGER_TEXT = { hidden: "가림", hiddenNote: "실사 중에는 남은 수량을 가립니다.", empty: "기록이 없습니다.", failed: "재고 이력을 불러오지 못했습니다. [새로 고침]을 누르세요.", auto: "자동", none: "—" }`
  - state.js `ledgerHidden(s, fresh) -> boolean` = `!fresh || (!!s.close && s.close.phase === "COUNTING")`. `fresh`는 "지금 연결에서 첫 스냅샷을 받았는가"(Task 4가 관리)
  - state.js `ledgerCells(item, hidden, now) -> [시각, 종류, 변화량, 남은 수량, 사유, 처리자, 운반 건, 마감 번호]`(문자열 8개)

- [ ] **Step 1: 실패하는 시험**
  - `ledger: ledgerCells` — 시각은 `alertTimeText(created_at, now)`와 같음. 종류 다섯의 글. 변화량 `3 → "+3"`, `-1 → "−1"`(U+2212), `0 → "0"`. 남은 수량 `11 → "11"`, hidden이면 "가림". 사유: `{reason:"OTHER", note:"상자 아래"} → "기타: 상자 아래"`, `{reason:"LOST", note:null} → "분실"`, `{reason:null, note:"모자람 1"} → "모자람 1"`, 둘 다 없음 → "—", 모르는 코드 `"XYZ"` → "XYZ". 처리자: `SHIP` → "자동", 그 밖에 `null` → "—", 이름 그대로. 운반 건: `SHIP`이면 `trip_id`, 아니면 "—". 마감 번호 `5 → "마감 5"`, `null → "—"`.
  - `ledger: ledgerHidden` — fresh + 마감 없음 false, fresh + `COUNTING` true, fresh + `WAITING` false, fresh 아님(끊김 또는 다시 연결 뒤 첫 스냅샷 전) + 마감 없음 true.
  - words: 위 세 표의 모든 문자열 값에 "DB" · "central" 없음.
- [ ] **Step 2:** 실패 확인.
- [ ] **Step 3:** 구현.
- [ ] **Step 4:** `run_headless.sh` 통과.
- [ ] **Step 5: 커밋** `feat(admin): 재고 이력 칸 글과 실사 중 가림 판단 (AW-07 5-2 · 5-4)`

### Task 4: 재고 이력 칸

**Files:**
- Modify: `web/static/admin/index.html:49-50`("재고 마감" 칸 바로 아래에 제목과 칸을 한 덩어리로: `<div id="ledger-box" hidden><h2 class="sec">재고 이력</h2><div id="ledger-panel" class="close-panel"></div></div>`), `web/static/admin/state.js`(`ledgerReply` · `ledgerVisible`), `web/static/admin/app.js`, `web/static/admin/style.css`(필요하면, 기존 `ob-table` 모양 재사용)
- Modify: `web/static/common/live.js`(새 메서드), `web/static/common/demo.js`(같은 이름, 없는 기능이면 404 꼴 — 기존 `getAvailable` 처리와 같게)
- Test: `web/static/test/admin.test.js`

**Interfaces:**
- Consumes: Task 3의 `ledgerCells` · `ledgerHidden` · `LEDGER_TEXT`, `s.role`(`admin/state.js:556`).
- Produces:
  - live.js `getLedger(accountId, productId, before) -> {status, body}`(`limit`은 보내지 않음 = 서버 기본 50, `before`가 null이면 빼고 받은 값을 셈 없이 그대로 붙임)
  - state.js `ledgerReply(lg, seq, status, body) -> lg` — `lg = {productId, seq, items, nextBefore, error, loading}`. `seq !== lg.seq`면 `lg` 그대로(늦은 답 버림). 같은 seq면 `loading = false`, 200이면 `items`에 이어 붙이고 `nextBefore = body.next_before`, `error = ""`. 그 밖은 `error = LEDGER_TEXT.failed`, 쌓인 줄은 그대로.
  - state.js `ledgerVisible(s) -> boolean` = `s.role === "ADMIN" || s.role === "DEV"`.
  - Task 3의 `ledgerHidden(s, fresh)`: 두 번째 인자는 "지금 연결에서 첫 스냅샷을 받았는가"(아래 Step 3).

- [ ] **Step 1: 실패하는 시험**
  - `ledger: ledgerReply 늦은 답 버림` — seq 2를 기다리는데 seq 1 답(200, 줄 3개) → 그대로; seq 2 답 → 줄 붙음 · `nextBefore` 설정; seq 2의 503 → `error`가 `LEDGER_TEXT.failed`.
  - `ledger: ledgerVisible` — ADMIN · DEV true, `null` · CUSTOMER false.
  - `ledger: ledgerReply loading` — 같은 seq 답이 오면 `loading` false, 오류 뒤 성공 답이면 `error` 지워짐.
- [ ] **Step 2:** 실패 확인.
- [ ] **Step 3:** 구현(app.js).
  - 칸: 상품 고르기(`s.products`, 이름 `productName`) · [새로 고침] · 표(여덟 칸 머리: 시각 · 종류 · 변화량 · 남은 수량 · 사유 · 처리자 · 운반 건 · 마감 번호) · 표 위 한 줄(오류, 또는 가림 안내 `LEDGER_TEXT.hiddenNote`, 줄이 없으면 `empty`) · [더 보기](`nextBefore`가 있을 때만).
  - 첫 쪽부터 다시 읽기(`lg.seq += 1`, `items = []`, `nextBefore = null`, `error = ""`, `loading = true`): 상품을 고를 때, [새로 고침], 그리고 **다시 연결된 뒤 첫 WS 스냅샷을 받았을 때**(시험 · 운영 전환도 화면 연결을 끊었다 다시 붙음). 마감 요청 뒤 `reloadSnapshot()`이 내는 스냅샷으로는 다시 읽지 않음. 상품이 안 골라져 있으면 읽지 않음.
  - [더 보기]: `lg.loading`이면 무시. 아니면 `loading = true`로 같은 seq에 `nextBefore`를 붙여 읽음(잠긴 동안 버튼 `disabled`).
  - 연결: `fresh` 변수 하나. `onState`가 `open`이 아닌 상태(끊김 · 다시 연결 중)를 받으면 `fresh = false`, `lg.seq += 1`(진행 중 요청 무효), 그리고 다시 그림. `open`만으로는 `fresh`를 켜지 않음. 그 뒤 첫 `snapshot` 메시지에서 `fresh = true`(그 스냅샷이 다시 연결 뒤 첫 것이면 위 "첫 쪽부터 다시 읽기").
  - `render()`마다 `ledgerHidden(s, fresh)`로 표를 다시 그림(다시 읽지 않음).
  - 자동 갱신 없음(`stock` 메시지로 다시 읽지 않음).
  - `ledger-box`는 `ledgerVisible(s) && accountId !== null`일 때만 보임. 역할은 연결 뒤 `readRole()`(`app.js:421`)이 늦게 채울 수 있으므로, 보이게 바뀌는 순간 상품이 골라져 있고 줄이 없으면 첫 쪽을 읽음.
- [ ] **Step 4:** `run_headless.sh` 통과. demo 화면(`?account=900&demo=...` 중 하나)에서 칸이 깨지지 않는지 눈으로 한 번.
- [ ] **Step 5: 커밋** `feat(admin): 현황에 재고 이력 칸 (AW-07 5-3)`

### Task 5: DB 권한, 마무리

- [ ] C-14(DB 계정 나누기) 확인은 **병합 직전에 최신 `dev`에서** 한 번 더 함(`git log dev --oneline | grep -i "C-14"`, `design/db/`의 계정 · 권한 파일).
  - C-14가 먼저 들어왔으면: 컨트롤러가 관리자 서비스 계정 `ifp_ops` · `ifp_ops_test`에 `stock_ledger` · `stock_count` · `account` 읽기(SELECT)를 그 권한 파일에 더하고(훅 대상이면 그 절차), 그때의 `db.current().bundle.web_pool`이 여전히 관리자 풀인지(`core/db.py:85` 근처) 확인한 뒤, 관리자 풀 계정으로 이 API가 200인지 한 번 확인.
  - C-14가 뒤면: C-14 권한 표(`docs/설계/설계_검토_사항.md` Q-25 결정 줄 근처, 331행)에 "`ifp_ops` · `ifp_ops_test`: `stock_ledger` · `stock_count` · `account` SELECT(재고 이력 API, PR 2)"를 넘겨주기 줄로 남김(컨트롤러, 훅 절차). PR 설명에도 같은 줄.
- [ ] (컨트롤러) 로드맵 AW-07 줄 상태만 갱신.
- [ ] 브리지 전체 pytest 한 번, ROS 없는 수집 검사 오류 0, `run_headless.sh`, `check_contract.py` 심각 0, ruff.
- [ ] `~/iponic_ws` 빌드, 브리지 재시작은 사용자에게 묻고, 실물 확인: 재고 이력에서 반출 · 주문 출고 · 마감 조정 줄이 보이고, 마감 실사 중에 남은 수량이 "가림". 브리지를 껐다 켜는 동안(끊김 → 다시 연결) 남은 수량이 한 번도 보이지 않고, 다시 연결 뒤 첫 쪽부터 다시 읽힘. [더 보기]를 빠르게 두 번 눌러도 줄이 겹치지 않음.

## 계획 판 기록

| 판 | 날짜 | 내용 |
|---|---|---|
| v0.1 | 2026-12-16 | 처음 씀(설계 v0.2 기준) |
| v0.2 | 2026-12-17 | codex 계획 검토 반영(처리안 사용자 승인 12-17): 다시 연결 뒤 첫 스냅샷 전까지 가림 · 다시 읽기는 다시 연결 때만(마감 요청 뒤 다시 읽기로는 비우지 않음) · 끊기면 진행 중 요청 무효. [더 보기] 잠금, 성공 때 오류 지움, 제목과 표를 한 덩어리로 숨김, 늦게 온 역할에도 첫 쪽 읽기. 시험 틀 구체화(시드 입고 줄, 빈 상품, fleet 세션, 모자란 출고, 마감 조정 순서, 두 DB 시험, 503 `Retry-After`, 정수 아님 400, 빈 목록 200). `before`가 bigint보다 크면 첫 쪽. 화면 글 예외(모르는 원장 코드는 그대로). C-14 병합 직전 재확인과 넘겨주기 줄. `IFP_PG_DSN` · ROS 없는 수집 검사 · Task 0 `dev` 확인 · 훅 절차 · 병합 직전 판 번호 · 완료 조건. 줄 번호 `cea5e19` 기준 |
