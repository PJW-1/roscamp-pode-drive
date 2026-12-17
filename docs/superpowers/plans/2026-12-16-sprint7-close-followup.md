# 마감 보완(PR 1) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 마감 확정 창에 센 수량을 보이고, 새로고침 뒤 센 수량을 다시 채우며, 배지 · 화면 말 · 이탈 경고 · 실사 중 반출 막기를 넣는다.

**Architecture:** 서버는 실사 한 줄 모양 `count_view`에 `counted_qty` 하나만 더한다. 나머지는 관리자 화면이다. 판단은 `admin/state.js`의 순수 함수로 떼어 `run_headless.sh` 시험으로 고정하고, `admin/app.js`는 그 함수를 부르기만 한다.

**Tech Stack:** Python 3.12 · FastAPI · psycopg 3(브리지), 바닐라 ES 모듈(화면), pytest, 헤드리스 브라우저 시험(`test/run_headless.sh`).

**Spec:** `docs/superpowers/specs/2026-12-16-sprint7-closing-followup-design.md` v0.2 (4장 · 6장 PR 1 줄 · 7장 PR 1 · 8장)

**계획 판:** v0.2 (12-17, codex 계획 검토 반영 — 판 기록은 문서 끝)

## Global Constraints

- 브랜치: 시험 모드 PR #82가 `dev`에 merge commit으로 들어간 것을 최신 `dev`에서 확인한 뒤 `feat/sprint7-close-followup`을 땀. 옛 `feat/sprint7-close`는 합치지 않음.
- 완료 조건: PR 1은 12-17 예행 전에 병합(배지가 예행에 보여야 함, 설계 결정 5). PR 2보다 먼저 병합.
- 줄 번호는 `feat/sprint7-test-mode` `cea5e19` 기준(병합 뒤 `dev`에서 같음).
- DB 구조 · contract · 통신 규칙 변경 없음.
- 블라인드: 장부 수량(`book_qty`) · 차이 값(`diff_qty`)은 어떤 답 · 화면에도 싣지 않음. `has_diff`(bool)만.
- 다시 채운 수량은 `qtyTouched: false`. 사유만 고쳐 저장한 본문에 `counted_qty`가 실리면 실패(장부 시점이 다시 찍힘).
- 화면 글(원문 한 줄 · 괄호 속 코드 제외)에 "central" · "DB"를 쓰지 않음. 화면 글은 한국어.
- 명세는 코드보다 먼저(IR-91): 명세 3.1 `PUT .../counts` 답 · 관리자 스냅샷 `close_counts` 줄 모양에 `counted_qty`, 판 v0.24(병합 직전 `dev` 최신 판 기준으로 다시 매김).
- 커밋: 구현자는 코드 · 시험 경로만 적어 커밋(`git add -A` · `commit -a` 금지). `docs/설계/*` · `docs/superpowers/*`는 작업 트리에 두고 보고 → 컨트롤러가 spec-reviewer · decision-scout · `--mark` 뒤 커밋. 커밋 꼬리 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 시험 명령:
  - 화면: `cd pc/service_bridge/service_bridge/web/static && bash test/run_headless.sh` → "결과: 통과 N · 실패 0" (`node --test`는 불러오기만 하므로 쓰지 않음)
  - 브리지 한 파일(`IFP_PG_DSN`이 없으면 conftest가 코드 2로 멈춤: `export IFP_PG_DSN=service=ifp_test_admin`): `source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash && source ~/venv/iponic/bin/activate && export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_DISCOVERY_SERVER; PYTHONPATH=pc/fleet_core:pc/service_bridge:$PYTHONPATH python -m pytest pc/service_bridge/test/<파일> -q`
  - 브리지 전체는 마지막 Task에서 한 번(약 6.5분). 두 pytest를 동시에 돌리지 않음.
  - PR 전 ROS 없는 수집 검사(CI pytest와 같은 조건): `env -u AMENT_PREFIX_PATH -u PYTHONPATH bash -c 'source ~/venv/iponic/bin/activate; PYTHONPATH=pc/fleet_core:pc/service_bridge python -m pytest --collect-only -q pc/service_bridge/test'` 오류 0.
  - ruff: `uvx "ruff==0.17.6" check <바뀐 py 파일>` 새 지적 0.

## Review Focus

1. 연결이 끊긴 채 [확정]을 누름(스냅샷 읽기 실패, status 0) → 확인 창 없이 실사 표 아래 한 줄, 확정 요청은 보내지 않음. 알림 처리 뒤 다시 확정할 때도 같음. (Task 2 시험)
2. 반출 창이 열려 있고 [보충 불가] 대기열(`obQueue`)에 다른 건이 남은 채 마감이 시작됨 → 창이 닫히고 대기열도 비워져 다음 창이 열리지 않음. (Task 6: 판단 함수 시험 + 처리 순서 명시 + Task 7 실물 확인. app.js는 시험 틀이 불러오지 않으므로 가짜 연결 시험 틀은 만들지 않음, 사용자 12-17)
3. 같은 탭에서 마감을 취소하고 곧 새 마감을 시작 → 새 표에 앞 마감의 센 수량이 채워지지 않음. (Task 3 시험)
4. 작업 모드를 아직 모르는데(`runMode` null) 마감이 열려 있음 → 배지 "마감". (Task 4 시험)
5. 수량을 저장하고 답을 기다리는 사이 사유만 바꿈 → 다음 본문에는 사유 · 메모만 실리고 `counted_qty`는 없음(장부 시점이 다시 찍히지 않음), 이탈 경고는 켜짐. (Task 3 시험)

---

### Task 0 (컨트롤러): 브랜치와 문서

- [ ] 최신 `dev`를 받아 PR #82 병합 커밋이 있는지 확인하고 `git switch -c feat/sprint7-close-followup dev`.
- [ ] 본 checkout의 설계 v0.2 · 이 계획 · 비상정지 설계(`2026-12-15-sprint7-estop-design.md`, 12-16 보탬)를 브랜치에 옮김. spec-reviewer · decision-scout → 사용자 확인 → `--mark` → 커밋 `docs: 마감 보완 · 재고 이력 설계 v0.2와 PR 1 계획`.
- [ ] 명세 3.1 `PUT .../counts` 답과 156행 관리자 스냅샷 `close_counts` 줄 모양에 `counted_qty`(정수 또는 `null`, 관리자가 넣은 센 수량)를 더하고, 156행의 "수량 · 장부 값 없음"을 "장부 값 없음(센 수량 `counted_qty`는 실음)"으로 고침. 판 v0.24 · 판 기록 줄. 같은 절차로 커밋(코드보다 먼저).
- [ ] 병합 직전: 최신 `dev`의 명세 판을 보고 머리 · 판 기록 번호를 다시 매김(비상정지 웹 PR이 먼저 들어왔으면 다음 번호).

### Task 1: `count_view`에 `counted_qty`

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/close.py:457-462`
- Modify: `pc/service_bridge/service_bridge/core/close_view.py:44-52`(docstring 줄 모양만)
- Test: `pc/service_bridge/test/test_close.py`, `pc/service_bridge/test/test_web.py`

**Interfaces:**
- Produces: `count_view(pid, counted, reason, note, diff) -> {"product_id", "counted": bool, "counted_qty": int | None, "has_diff": bool, "reason", "note"}`. `PUT .../counts` 답 `items` · `_replay_counts` 답 · 관리자 스냅샷 `close_counts`가 모두 이 모양.

- [ ] **Step 1: 실패하는 시험**
  - `test_close.py::test_count_view_carries_counted_qty`: `count_view(3, None, None, None, None)["counted_qty"] is None`, `count_view(3, 0, None, None, -2)` → `counted_qty == 0`, `counted is True`, `has_diff is True`, 그리고 키 집합이 정확히 `{"product_id","counted","counted_qty","has_diff","reason","note"}`(`book_qty` · `diff_qty` 없음).
  - `test_web.py::test_counts_reply_replay_and_snapshot_share_counted_qty`: `close_id = _counting_close(client, conn, seeded)`(`test_web.py:1236`)로 시작. 상품 셋에 `counted_qty` `null` · `0` · `7`을 PUT → 202 `items`의 `counted_qty`가 `None` · 0 · 7. 같은 키로 다시 PUT → 같은 `items`. `GET /api/snapshot?view=admin`의 `close_counts`도 같은 값. 세 곳 모두 줄의 키 집합이 정확히 `{"product_id","counted","counted_qty","has_diff","reason","note"}`.
- [ ] **Step 2:** 두 시험 실행 → `KeyError: 'counted_qty'` 또는 assert 실패.
- [ ] **Step 3:** `count_view` 반환에 `"counted_qty": counted` 한 칸. docstring "블라인드: 장부 수량 · 차이 값은 싣지 않는다. 센 수량은 관리자가 넣은 값이라 싣는다". `close_counts` docstring 줄 모양 갱신.
- [ ] **Step 4:** 두 시험과 `test_close.py` · `test_web.py` 통과. 줄 모양을 `==`로 비교하던 기존 시험(`test_web.py` 1236 · 1286 · 1401행 근처 등, `grep -n '"counted":' pc/service_bridge/test/`)은 `counted_qty`를 더해 고침.
- [ ] **Step 5: 커밋** `feat(bridge): 실사 한 줄에 센 수량 counted_qty (마감 보완 4-1)`

### Task 2: 확정 창에 센 수량, 확정 절차 하나로 새로 읽기

**Files:**
- Modify: `web/static/admin/state.js:884-892`(`closeConfirmText`), 새 함수 `confirmCountsOf`
- Modify: `web/static/admin/app.js:705-712`(`cl-alert-send`), `:765-776`(`onCloseConfirmClick` · `onCloseConfirm`)
- Test: `web/static/test/admin.test.js`(새 시험 + 확정 문장 전체를 비교하던 102 · 1102행 근처 기대값 고침)
(이하 `web/static/`는 `pc/service_bridge/service_bridge/web/static/`)

**Interfaces:**
- Consumes: 서버 `close_counts` 줄의 `counted_qty`(Task 1), `source.getSnapshot() -> {status, body}`(`common/live.js:136`, demo `common/demo.js:93`).
- Produces:
  - `closeConfirmText(counts, names, unsaved) -> string`(모양 그대로, 차이 상품을 "이름 n개"로)
  - `confirmCountsOf(body, closeId) -> {counts} | {error}` — `body`가 객체이고 `body.work_state.close.close_id === closeId`이고 그 `phase === "COUNTING"`이고 `Array.isArray(body.close_counts)`일 때만 `{counts: body.close_counts}`.

- [ ] **Step 1: 실패하는 시험**
  - `close: closeConfirmText 차이 상품에 센 수량`: counts `[{product_id:1, counted:true, counted_qty:0, has_diff:true}, {product_id:2, counted:true, counted_qty:11, has_diff:true}, {product_id:3, counted:true, counted_qty:5, has_diff:false}]`, names `{1:"콜라",2:"사이다",3:"물"}` → 정확히
    `"마감을 확정하면 차이가 난 상품 2개의 재고가 센 수량으로 바뀝니다: 콜라 0개, 사이다 11개\n선반에서 직접 센 수량이 맞을 때만 [확인]을 누르세요."`. `counted_qty`가 없으면(옛 답) 이름만. 차이 없음 · 저장 안 한 줄 문장은 그대로.
  - `close: confirmCountsOf`: 같은 번호 · `COUNTING` · 배열 → `{counts}`; 번호가 다름(6 대 5) · 단계가 `CONFIRMED` → `{error: "마감 상태가 바뀌었습니다. 화면을 확인하고 다시 누르세요."}`; `body` null · `close_counts` 없음 → `{error: "실사 내용을 다시 읽지 못했습니다. 다시 누르세요."}`.
- [ ] **Step 2:** `run_headless.sh` → 새 시험 실패.
- [ ] **Step 3:** 구현.
  - state.js: 위 두 함수.
  - app.js: 확정 절차를 `async function confirmFlow(alerts)` 하나로 합침. [확정] 버튼은 `confirmFlow(null)`, 알림 처리 창의 [보내기](`cl-alert-send`)는 고른 처리 사유로 `confirmFlow(rows…)`(설계 4-1: 알림 처리 뒤에도 같음).
  - `confirmFlow` 순서:
    1. `cl.busy || cl.confirming`이면 끝. `cl.confirming = true`, `const closeId = s.close.close_id`(누른 때 번호를 잡음).
    2. `const r = await source.getSnapshot()`; `const got = confirmCountsOf(r.status === 200 ? r.body : null, closeId)`.
    3. `got.error`면 `cl.error = got.error; cl.confirming = false; renderClose()` 뒤 끝(창 없음, POST 없음).
    4. `window.confirm(closeConfirmText(got.counts, productNames(), unsavedRows(...)))`(Task 5 전에는 지금 셈 그대로) — 취소면 `cl.confirming = false` 뒤 끝.
    5. `closeRequest("POST", `/${closeId}/confirm`, …)`로 잡아 둔 번호에 보냄. 결과 처리(`cl.result`, 409 알림 창)는 지금 `onCloseConfirm` 그대로, `close_id`도 잡아 둔 번호로. 끝나면 `cl.confirming = false`.
  - 새로 읽은 `counts`는 창에만 씀(`s.closeCounts`는 건드리지 않음).
  - `renderClose`의 [확정] 버튼 `disabled`에 `cl.confirming`을 더함.
- [ ] **Step 4:** `run_headless.sh` 통과.
- [ ] **Step 5: 커밋** `feat(admin): 확정 창에 센 수량, 확정 절차 하나로 실사 다시 읽기 (마감 보완 4-1)`

### Task 3: 센 수량 다시 채우기 · 마감 번호에 묶기 · 저장 중 고친 칸

**Files:**
- Modify: `web/static/admin/state.js:57-75`(`applyMessage` snapshot), `:917-972` 근처에 새 함수
- Modify: `web/static/admin/app.js:746-763`(`onCloseSave` · `mergeCounts`), `:796-820`(`buildCountRows`), `:821-866`(`renderClose`), `:677`(`cl`)
- Test: `web/static/test/admin.test.js`

**Interfaces:**
- Produces:
  - 상태 칸 `s.closeCountsFor: number | null` — 스냅샷의 `work_state.close.close_id`(없으면 null). `close_counts`와 함께 스냅샷에서만 바뀜(`work_state` 메시지는 건드리지 않음).
  - `savedCountsFor(s, closeId) -> list` — `s.closeCountsFor === closeId`이면 `s.closeCounts`, 아니면 `[]`.
  - `refillDraft(d, saved) -> d` — `saved` 없으면 그대로. `!d.pairTouched`면 사유 · 메모를 저장값으로, `!d.qtyTouched`면 `d.text = saved.counted_qty == null ? "" : String(saved.counted_qty)`. `qtyTouched` · `pairTouched`는 바꾸지 않음.
  - `sentFields(pay, drafts) -> {[product_id]: {qty?: string, pair?: {reason, note}}}` — `pay.items`에 실린 상품과 칸만: `counted_qty` 키가 있으면 `qty`에 그때 `drafts[pid].text`, `reason` 키가 있으면 `pair`에 그때 `drafts[pid].reason` · `.note`.
  - `settleSaved(drafts, sent) -> drafts` — 상품마다 `sent.qty`가 있고 지금 `text`가 같으면 `qtyTouched = false`, `sent.pair`가 있고 지금 사유 · 메모가 같으면 `pairTouched = false`. `touched = qtyTouched || pairTouched`.

- [ ] **Step 1: 실패하는 시험**
  - `close: refillDraft` — 저장값 0 → "0", null → "", `qtyTouched`면 수량을 덮지 않음, `pairTouched`면 사유를 덮지 않음, 채운 뒤 `qtyTouched` false 그대로.
  - `close: 다시 채운 뒤 사유만 바꿔 저장한 본문에 counted_qty 없음`: `refillDraft`로 채운 draft에서 `reason`만 바꾸고 `pairTouched = touched = true` → `countPayload([...]).items[0]`에 `counted_qty` 키 없음.
  - `close: savedCountsFor` — 스냅샷(close 5, `close_counts` 한 줄) 뒤 `savedCountsFor(s, 5).length === 1`, `savedCountsFor(s, 6)` → `[]`. 이어 `work_state`로 close가 6이 되어도 `s.closeCountsFor === 5`.
  - `close: settleSaved 저장 중에 사유만 고친 줄` — 줄 A를 `text "3"`(qtyTouched)로 보냄(`sentFields`) → 답 전에 A의 사유를 "LOST"로 바꿈(`pairTouched = touched = true`) → `settleSaved` 뒤 A `qtyTouched === false`, `pairTouched === true`, `touched === true` → 다음 `countPayload`의 A 줄에 `reason` · `note`는 있고 `counted_qty` 키는 없음.
  - `close: settleSaved 저장 중에 수량을 고친 줄` — "3"을 보낸 뒤 "4"로 바꿈 → `qtyTouched === true`, 다음 본문 `counted_qty === 4`.
- [ ] **Step 2:** `run_headless.sh` → 새 시험 실패.
- [ ] **Step 3:** 구현.
  - `applyMessage` snapshot에 `closeCountsFor`.
  - `buildCountRows(closeId)`: 상품 줄마다 `refillDraft(d, savedCountsFor(s, closeId) 속 같은 상품)`. 입력 칸 값은 draft에서 씀(지금 그대로).
  - `renderClose`: 표 열쇠(`cl.tableKey`)는 지금 그대로. 그 밖에 `cl.refilledFor`를 두고, 표가 있는데 `cl.refilledFor !== c.close_id`이고 `s.closeCountsFor === c.close_id`이면(표가 스냅샷보다 먼저 만들어진 경우) `buildCountRows(c.close_id)`를 한 번 더 부르고 `cl.refilledFor = c.close_id`. 표를 만들 때도 `savedCountsFor`가 비어 있지 않으면 `cl.refilledFor`를 그 번호로.
  - 저장 상태 칸(`countRowState`)과 재실사 경고(`recountWarning`)는 `savedCountsFor(s, c.close_id)`를 씀.
  - `onCloseSave`: 보낼 때 `const closeId = s.close.close_id`, `const sent = sentFields(pay, cl.drafts)`. 202 뒤 `cl.drafts = settleSaved(cl.drafts, sent)`. 답 줄 합치기는 `s.closeCountsFor === closeId`일 때만 `mergeCounts`, 아니면 `closeCounts = 답 줄`, `closeCountsFor = closeId`.
  - 쓰지 않는 `cl.countsFor`는 지움.
- [ ] **Step 4:** `run_headless.sh` 통과.
- [ ] **Step 5: 커밋** `feat(admin): 새로고침 뒤 센 수량 다시 채우기, 마감 번호에 묶기, 저장 중 고친 칸 지킴 (마감 보완 4-2)`

### Task 4: 배지 조각과 화면 말

**Files:**
- Modify: `web/static/admin/state.js:516-523`(`runModeBadge`)
- Modify: `web/static/common/words.js:53-55`(`centralText`), `ALERT_CODE_TEXT.CENTRAL_RESTART`, `:251` · `:269` · `:272`("DB 재고")
- Test: `web/static/test/admin.test.js:272-276`(배지, 새 글로) · `:104-107`(`centralBadge` 기대값 넷, "주문 처리: …"로), `web/static/test/words.test.js`

**Interfaces:**
- Produces: `runModeBadge(s) -> {text, tone: "warn"} | null`. 조각 순서 ① 작업 모드 ② 마감 ③ (빈 자리, 비상정지 브랜치가 더함) — 함수 안에서 `parts` 배열을 만들어 `" · "`로 이음.

- [ ] **Step 1: 실패하는 시험** (`wsOf(runMode, applied)` 도우미 그대로, 마감은 `s.close = {close_id: 1, phase}`)
  - RUN · 반영 → `null`; RUN · 미반영 → "작업 시작 전달 중"; PAUSE · 반영 → "서비스 정지"; PAUSE · 미반영 → "서비스 정지 전달 중"; PAUSE · 반영 + phase `COUNTING` → "서비스 정지 · 마감"; `WAIT_HOLD`도 " · 마감"; `CONFIRMED` · `CANCELLED`면 " · 마감" 없음; `initialState()` + phase `COUNTING` → "마감"; `initialState()` → `null`.
  - words: `centralText("RUNNING")`이 "주문 처리: "로 시작하고 "central" 없음. `ALERT_CODE_TEXT.CENTRAL_RESTART === "주문 처리 다시 시작"`. `OUTBOUND_TEXT.cols[1] === "재고"`, `OUTBOUND_TEXT` · 251행이 속한 표의 글 어디에도 "DB" 없음(모든 문자열 값을 모아 검사).
- [ ] **Step 2:** 실패 확인.
- [ ] **Step 3:** 구현. "전달 중" 글은 위 그대로(설계 9장이 빌더에 맡긴 다듬기는 이 글로 정함). `web/static/` 아래 `.js` · `.html` 화면 글에서 "central" · "DB"를 한 번 grep해 같은 원칙으로 바꿈(시험 이름 · 주석 · `a-raw` 원문 줄 · 오류 코드 값은 그대로). 바꾼 곳을 보고서에 목록으로.
- [ ] **Step 4:** `run_headless.sh` 통과(옛 "central 반영 대기" · "central: …" 기대는 새 글로 바뀌어 있어야 함, `grep -rn "central" web/static/test/`로 남은 화면 글 기대가 없는지 확인).
- [ ] **Step 5: 커밋** `feat(admin): 배지에 마감 조각, 화면 말에서 central · DB 뺌 (마감 보완 4-3)`

### Task 5: 실사 중 새로고침 · 탭 닫기 경고

**Files:**
- Modify: `web/static/admin/state.js`(새 함수), `web/static/admin/app.js:766`(저장 안 한 줄 셈), 시작부(`buildClosePanel()` 근처)에 `beforeunload` 한 번
- Test: `web/static/test/admin.test.js`

**Interfaces:**
- Produces: `unsavedRows(drafts) -> number`(`touched`인 줄 수), `leaveWarning(s, drafts) -> boolean`(= 마감 중(`closing(s)`)이고 `unsavedRows(drafts) >= 1`).

- [ ] **Step 1: 실패하는 시험** `close: leaveWarning` — 마감 없음 + touched 1 → false; `COUNTING` + touched 0 → false; `COUNTING` + touched 1 → true; `WAITING` + touched 1 → true; `CONFIRMED` + touched 1 → false.
- [ ] **Step 2:** 실패 확인.
- [ ] **Step 3:** 구현. 확정 절차(Task 2 `confirmFlow`)의 저장 안 한 줄 셈을 `unsavedRows(cl.drafts)`로(`cl.drafts`는 `renderClose`의 `keepDrafts`가 마감 번호가 바뀌면 비우므로 지금 마감의 것만 남음). `window.addEventListener("beforeunload", (e) => { if (leaveWarning(s, cl.drafts)) e.preventDefault(); })`. 문구는 브라우저 기본.
- [ ] **Step 4:** 통과.
- [ ] **Step 5: 커밋** `feat(admin): 저장 안 한 실사 입력이 있으면 떠날 때 경고 (마감 보완 4-4)`

### Task 6: 마감 중 반출 막기

**Files:**
- Modify: `web/static/admin/state.js`(새 함수), `web/static/admin/app.js:162-167`(`setState`), `:207-225`(`openOutbound` · `closeOutbound`), `:959`(`stock-out` hidden)
- Test: `web/static/test/admin.test.js`

**Interfaces:**
- Produces: `outboundAllowed(s) -> boolean` = `!closing(s)`. (`closing`의 `OPEN_PHASES` = `WAIT_HOLD` · `WAITING` · `COUNTING`)

- [ ] **Step 1: 실패하는 시험** `close: outboundAllowed` — 마감 없음 true, `WAIT_HOLD` · `WAITING` · `COUNTING` false, `CONFIRMED` · `CANCELLED` true.
- [ ] **Step 2:** 실패 확인.
- [ ] **Step 3:** 구현.
  - `render()`: `stock-out` hidden 조건에 `|| !outboundAllowed(s)`.
  - `setState(next)` 순서를 이대로 고정: ① `prev = s; s = next` ② `!outboundAllowed(s)`이면 `obQueue.length = 0` 뒤 `ob`가 있으면 `closeOutbound()`(대기열을 먼저 비워 `closeOutbound`가 다음 창을 열지 않게) ③ `render()` ④ `outboundAllowed(s) && accountId !== null`일 때만 `outboundToOpen(prev, s)`로 창을 엶.
  - `openOutbound()` 맨 앞: `!outboundAllowed(s)`면 아무것도 하지 않음(늦게 온 [보충 불가] 결과 · 30초 확인 경로도 여기서 막힘).
  - 마감이 끝나 다시 허용돼도 닫힌 창을 다시 열지 않음(대기열은 이미 비었음).
  - 서버 반출 거절 범위는 `stock_close` `IN_PROGRESS`(원장 트리거, `design/db/order_db_extra.sql:201`)이고 화면의 세 열린 단계와 같음(codex 확인 12-17). 이 판단 함수의 시험 값이 그 근거.
  - app.js는 시험 틀이 불러오지 않으므로 창 · 대기열 동작은 Task 7 실물 확인으로 봄(가짜 연결 시험 틀은 만들지 않음, 사용자 12-17).
- [ ] **Step 4:** 통과.
- [ ] **Step 5: 커밋** `feat(admin): 마감 중에는 반출 창을 열지 않음 — 장부 수량 가림 (마감 보완 4-6)`

### Task 7: 마감 설계 한 줄, 전체 시험, 실물 확인

- [ ] (컨트롤러) `docs/superpowers/specs/2026-12-15-sprint7-closing-design.md` 7장 한계에 설계 4-5의 인용문 한 줄(마지막 두 문장 포함)을 더하고 판 기록 "12-16 보탬, 판 그대로". 훅 절차로 커밋.
- [ ] 브리지 전체 pytest 한 번, `run_headless.sh`, `python tools/ci/check_contract.py`(심각 0), 바뀐 py 파일 ruff.
- [ ] `cd ~/iponic_ws && colcon build --packages-select service_bridge`(symlink 없이). 정적 파일만이면 재시작 없음, `close.py`가 바뀌었으므로 브리지 재시작은 사용자에게 묻고.
- [ ] 실물 확인(설계 7장 끝 줄): 반출 창을 열어 둔 채(가능하면 [보충 불가] 두 건으로 대기열까지) 마감 시작 → 창이 닫히고 다음 창이 열리지 않음 · [반출] 사라짐 → 실사 몇 줄 저장 → 새로고침(값이 돌아옴) → 수량 저장 직후 사유만 바꿔 다시 저장(두 번째 PUT 본문에 `counted_qty`가 없음: 브라우저 네트워크 탭 또는 Playwright 요청 기록) → 한 줄 고치고 탭 닫기 시도(경고) → 다른 탭에서 한 줄 저장 → [확정] 창 숫자(다른 탭 값) → 확정 → 마감 끝나 [반출] 다시 보임, 창은 다시 열리지 않음. Playwright MCP 쓰면 `.playwright-mcp` 지움.
- [ ] ROS 없는 수집 검사(Global Constraints) 오류 0.

## 계획 판 기록

| 판 | 날짜 | 내용 |
|---|---|---|
| v0.1 | 2026-12-16 | 처음 씀(설계 v0.2 기준) |
| v0.2 | 2026-12-17 | codex 계획 검토 반영(처리안 사용자 승인 12-17): Task 2 확정 절차 하나(`confirmFlow`, 알림 처리 뒤에도 새로 읽기, 누른 때 마감 번호 고정, 읽는 중 다시 누름 막기, `confirmCountsOf`가 단계 · 배열도 봄). Task 3 마감 번호를 저장 상태 · 재실사 경고 · 답 합치기까지, 표가 스냅샷보다 먼저면 한 번 다시 채움, 저장 중 고친 것은 칸 단위(`sentFields` · `settleSaved`). Task 6 `setState` 처리 순서 고정, 시험은 판단 함수 + 실물 확인(가짜 연결 시험 틀 만들지 않음). 줄 번호 `cea5e19` 기준(words.js 251 · 269 · 272), 기존 기대값 고칠 곳, `IFP_PG_DSN`, ROS 없는 수집 검사, Task 0 `dev` 확인 · 병합 직전 판 번호 · 완료 조건 |
