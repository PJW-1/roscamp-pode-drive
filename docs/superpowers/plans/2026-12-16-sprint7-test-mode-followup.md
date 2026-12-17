# 시험 모드 보완 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 12-16 실물 · 화면 시험에서 나온 보완 사항 중 사용자 담당분을 고친다. 고치는 것은 [운행 복귀 확인] 버튼, 알림 본문, `hide_kind` 상품 목록, 시험 주문 상품 이름, 작은 화면 고침, 실행 안내다.

**Architecture:** 브리지는 이미 있는 관리 명령 흐름(`admin_action` → `pending_sends` → `command_sender`)에 `confirm_clear` 한 줄과 `zone_ids` 칸을 더한다. 화면은 열린 `ROBOT_ISOLATED` 알림 글 끝 `holds [...]`에서 구역을 읽어 버튼과 확인 창을 만든다. contract · 통신 규칙은 바꾸지 않는다.

**Tech Stack:** Python 3.12 · FastAPI · pydantic · psycopg · rclpy (브리지), 순수 ES 모듈 JS + `node --test` (화면), PostgreSQL.

**Spec:** `docs/superpowers/specs/2026-12-16-sprint7-test-mode-followup-design.md` (v0.1, 12-16 승인)

## Global Constraints

- 작업 위치: worktree `/home/ane/dev_ws/roscamp-test-mode`, 브랜치 `feat/sprint7-test-mode`. push · PR은 사용자 확인 뒤.
- contract(`interfaces/fleet_interfaces/contract.yaml`) · 통신 규칙은 바꾸지 않는다. `/fleet/confirm_clear`(`fleet_interfaces/srv/ConfirmClear`)는 이미 contract에 있다.
- 명세는 v0.23 안에 "12-16 보탬" 한 줄로 적는다. 판은 올리지 않는다.
- 화면 글에 내부 이름 · 전문 용어(fleet, central, bridge, DB, 날것 코드, UUID)를 쓰지 않는다. 구역 코드는 이름 뒤 괄호로만 쓴다(예 `복도(HALL)`).
- 구역 이름표(그대로 씀): `HALL` 복도, `WORK_DOCK` 작업대 도크, `OUT_DOCK` 출고 도크, `EXPRESS` 급행 통로, `J_E` 급행 동쪽 입구. 모르는 코드는 코드 그대로, 여럿은 ` · `로 잇는다.
- `zone_ids` 규칙: `confirm_clear`에만 필수, 0 ~ 8개, 각 `^[A-Z][A-Z0-9_]{0,31}$`. 다른 명령에 오면 400 `BAD_REQUEST`.
- 알림에서 구역을 읽는 규칙: 그 Pode(`robot_id`)의 열린 `ROBOT_ISOLATED` 알림 중 가장 최근 것, 글 끝이 `holds [ ... ]`. `holds []`는 빈 목록. 그 밖의 모양 · 알림 없음 · 이름이 `^[A-Z][A-Z0-9_]*$`가 아님 → 모름(`null`).
- `hide_kind` 값: `choco_bar` · `mentos` · `choco_ball` (`mnms`는 뺀다).
- 빌드는 `cd ~/iponic_ws && colcon build`(symlink 없이). 브리지 pytest는 한 번에 하나만 돌린다.
- 브리지 시험 명령: `cd /home/ane/dev_ws/roscamp-test-mode && source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash && source ~/venv/iponic/bin/activate && PYTHONPATH=pc/fleet_core:pc/service_bridge python -m pytest pc/service_bridge/test -q -rs`
- JS 시험 명령: `cd /home/ane/dev_ws/roscamp-test-mode/pc/service_bridge/service_bridge/web/static && node --test test/*.test.js`
- 커밋 꼬리: `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. `docs/설계/*` · `docs/superpowers/*`를 건드린 커밋은 spec-reviewer · decision-scout를 먼저 돌리고 `bash /home/ane/dev_ws/roscamp-repo-2/.claude/hooks/precommit-review.sh --mark`로 표시한다. [확인 필요] · [담당자 협의 필요]는 사용자에게 보인다.

## Review Focus

1. **격리 알림이 여러 개 열린 Pode** (같은 Pode가 두 번 격리되고 앞 알림을 안 닫음): 가장 최근 알림의 구역을 쓴다. Task 2의 `isolationZones` 시험에서 확인한다.
2. **격리 알림이 닫힌 뒤 `fault=ERROR`가 남음** (누가 알림을 먼저 닫음): 버튼은 꺼지고 명령줄 안내가 나온다. Task 2에서 확인한다.
3. **같은 요청 키로 `zone_ids`만 다르게 다시 보냄** (창을 다시 열어 보낸 경우): basket과 같게 409 `CONFLICT`가 난다. Task 1에서 확인한다.
4. **구역 코드에 소문자 · 공백 · 따옴표가 섞인 알림 글** (`holds ['hall']`, `holds [HALL WORK_DOCK]`): 모름으로 처리해 잘못된 구역을 보내지 않는다. Task 2에서 확인한다.
5. **이름이 겹치거나 공백만 다른 상품 이름** (`자유시간Mini` vs `자유시간 Mini`): 공백 · 대소문자를 무시하고 정확히 같을 때만 맞는다. 부분 일치는 안 한다. Task 5에서 확인한다.

---

### Task 1: 브리지 `confirm_clear` 명령

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/admin_commands.py` (`COMMANDS` 45-56, `AdminCommandIn`, `place_command` 259-265, `_replay_or_conflict` 290-297, `SendItem`, `pending_sends` 327-343)
- Modify: `pc/service_bridge/service_bridge/web/app.py` (`_CommandBody` 160-170, `post_admin_command` 655-695)
- Modify: `pc/service_bridge/service_bridge/ros/convert.py` (`command_request` 102-118)
- Modify: `pc/service_bridge/service_bridge/ros/command_sender.py:238`
- Modify: `docs/설계/인터페이스_명세.md` (3.1 `/api/admin/commands/{command}` 줄 120 근처)
- Test: `pc/service_bridge/test/test_admin_commands.py`, `test_web.py`, `test_convert.py`, `test_command_sender.py`

**Interfaces:**
- Produces:
  - `COMMANDS["confirm_clear"] = CommandSpec("ConfirmClear", "robot_id", ("CONFIRM_CLEAR",), targets=PODES)`. 역할은 `reinstate`와 같다.
  - `AdminCommandIn.zone_ids: tuple[str, ...] | None = None`
  - `SendItem.zone_ids: tuple[str, ...] = ()`
  - `convert.command_request(srv, request_id, target, mark_missing=None, basket="", force=None, zone_ids=())`. `srv == "ConfirmClear"`이면 `ConfirmClear.Request(robot_id=target, zone_ids=list(zone_ids), note="관리자 화면 운행 복귀 확인", request_id=request_id)`.
  - HTTP: `POST /api/admin/commands/confirm_clear` 본문 `{account_id, robot_id, zone_ids, via, confirm}`.

- [ ] **Step 1: 실패하는 시험 쓰기**

`test_convert.py`:
```python
def test_command_request_confirm_clear_carries_zones():
    req = convert.command_request("ConfirmClear", "rid-1", "pode2", zone_ids=("HALL", "WORK_DOCK"))
    assert (req.robot_id, list(req.zone_ids), req.request_id) == ("pode2", ["HALL", "WORK_DOCK"], "rid-1")
    assert req.note == "관리자 화면 운행 복귀 확인"
```
`test_admin_commands.py`:
- `test_confirm_clear_is_placed_for_a_pode_with_its_zones`: `place_command`에 `zone_ids=("HALL",)` → `admin_action` payload `zone_ids == ["HALL"]`, action `CONFIRM_CLEAR`.
- `test_confirm_clear_same_key_other_zones_is_409`: 같은 키에 `("HALL",)` 다음 `("WORK_DOCK",)` → 충돌.
- `test_pending_sends_carries_the_zones`: `pending_sends` 결과 `SendItem.zone_ids == ("HALL",)`.
- `test_confirm_clear_empty_zones_is_kept`: `zone_ids=()` → payload `[]`, `SendItem.zone_ids == ()`.
- `test_confirm_clear_targets_podes_only`: `arm_left` 대상은 기존 대상 거절과 같은 결과.

`test_web.py` (기존 `_cmd` 도우미 사용, 모두 `_admin_actions(conn) == 0`, `wake_cmd.count == 0`도 확인):
- `test_confirm_clear_without_zone_ids_is_400` → `(400, "BAD_REQUEST")`
- `test_confirm_clear_nine_zones_is_400` → `zone_ids=["Z1",…,"Z9"]` → 400
- `test_confirm_clear_lowercase_zone_is_400` → `["hall"]` → 400
- `test_zone_ids_on_other_command_is_400` → `reinstate`에 `basket="EMPTY", zone_ids=["HALL"]` → 400
- `test_admin_command_confirm_clear_202` → `zone_ids=["HALL","WORK_DOCK"]` → 202, `admin_action` 1줄, `wake_cmd.count == 1`

`test_command_sender.py`: 가짜 fleet 서비스 목록에 `/fleet/confirm_clear` 받기를 더하고(`/fleet/reinstate` 87줄과 같은 꼴), `test_confirm_clear_carries_the_zones`에서 받은 요청의 `zone_ids == ["HALL"]` · `robot_id == "pode2"`를 확인한다.

- [ ] **Step 2: 시험이 실패하는지 확인**

Run: 브리지 시험 명령에 `-k "confirm_clear or zone"`
Expected: FAIL (`KeyError: 'confirm_clear'`, `unexpected keyword 'zone_ids'` 등)

- [ ] **Step 3: 구현**

- `admin_commands.py`: `COMMANDS`에 위 한 줄을 넣는다. payload는 `confirm_clear`일 때만 `zone_ids` 목록을 넣는다. `_replay_or_conflict`는 `payload.get("zone_ids")`와 `list(req.zone_ids)`를 비교한다(`None`과 빈 목록을 구분). `pending_sends`는 `tuple(payload.get("zone_ids") or ())`를 `SendItem`에 담는다.
- `app.py`: `_CommandBody.zone_ids: list[str] | None = None`. `post_admin_command`의 `basket` 검사 옆에, `command == "confirm_clear"`이면 `zone_ids`가 `None`이 아니고 길이 ≤ 8, 각 항목이 Global Constraints의 정규식에 맞아야 한다. 그 밖의 명령은 `zone_ids is None`이어야 한다. 어긋나면 기존 400 응답(`BAD_REQUEST`)을 쓴다. `AdminCommandIn(..., zone_ids=tuple(body.zone_ids) if body.zone_ids is not None else None)`.
- `convert.py`: `ConfirmClear`를 가져오고 위 가지를 더한다.
- `command_sender.py:238`: `item.zone_ids`를 넘긴다.
- 명세 3.1 줄: 명령 목록에 `confirm_clear`를 더하고, "`zone_ids`(confirm_clear만, 0 ~ 8개, 대문자 구역 코드)"를 적는다. 명세 머리 이력 v0.23 줄 끝에 "12-16 보탬: `confirm_clear` · `zone_ids`"를 붙인다.

- [ ] **Step 4: 시험 통과 확인**

Run: 브리지 시험 명령 (전체)
Expected: 모두 PASS (기존 skip 수는 그대로)

- [ ] **Step 5: 커밋** (명세를 건드렸으므로 spec-reviewer · decision-scout → `--mark` 먼저)

```bash
git add pc/service_bridge docs/설계/인터페이스_명세.md
git commit -m "feat(admin): 운행 복귀 확인 명령 confirm_clear · zone_ids (C-15 보완)"
```

---

### Task 2: 화면 [운행 복귀 확인] 버튼

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/static/common/words.js` (`COMMAND_LABEL` 161-163, `CONFIRM_TEXT` 168ff 근처)
- Modify: `pc/service_bridge/service_bridge/web/static/admin/state.js` (`commandView` 166-177, `button` 200-204, `confirmOf` 285-296, `sendPayload` 325-338)
- Modify: `pc/service_bridge/service_bridge/web/static/admin/app.js` (`commandBox` 44ff: 꺼진 버튼 안내 줄)
- Test: `web/static/test/admin.test.js`, `web/static/test/words.test.js`

**Interfaces:**
- Consumes: Task 1의 HTTP 본문 `{account_id, robot_id, zone_ids, via:"button", confirm:true}`.
- Produces:
  - `words.js`: `export const ZONE_TEXT = { HALL: "복도", WORK_DOCK: "작업대 도크", OUT_DOCK: "출고 도크", EXPRESS: "급행 통로", J_E: "급행 동쪽 입구" }`, `export function zoneText(zones: string[]): string`. 예: `zoneText(["HALL","WORK_DOCK"]) === "복도(HALL) · 작업대 도크(WORK_DOCK)"`, 모르는 코드 `"X1"`은 `"X1"`.
  - `words.js`: `COMMAND_LABEL.confirm_clear = "운행 복귀 확인"`, `export const CONFIRM_CLEAR_UNKNOWN = "쥔 구역을 알 수 없음 · 실행 안내 4절 명령줄로"`.
  - `state.js`: `export function isolationZones(s, robotId): string[] | null`. Task 3도 이것을 쓴다.
  - `commandView` 결과에 `note: string | null`과 버튼별 `disabled: boolean`.

- [ ] **Step 1: 실패하는 시험 쓰기**

`admin.test.js`의 `isolationZones` 경우(알림은 `{alert_id, code:"ROBOT_ISOLATED", robot_id:"pode1", message, created_at}`):
- `"ROBOT_ERROR (FORCED ); holds ['HALL', 'WORK_DOCK']"` → `["HALL","WORK_DOCK"]`
- `"...; holds []"` → `[]`
- `"...; holds ['hall']"` → `null`, `"...; holds [HALL WORK_DOCK]"` → `null`, `"holds ['HALL'] trailing"` → `null`
- 알림 없음 → `null`. 다른 Pode 알림만 있음 → `null`
- 같은 Pode 알림 두 개(앞 `holds ['HALL']` 시각 19:00, 뒤 `holds ['J_E']` 19:05) → `["J_E"]`

버튼 상태:
- `pode1` `kind:"POD"`, `fault:"ERROR"`, 알림 `holds ['HALL']` → `commandView(s,"pode1","robot",…).buttons` 첫 kind `confirm_clear`, `disabled === false`, `note === null`
- 같은데 알림 없음 → `disabled === true`, `note === CONFIRM_CLEAR_UNKNOWN`
- 팔(`kind:"ARM"`, `fault:"ERROR"`) → `confirm_clear` 버튼 없음
- `fault:"OUT_OF_SERVICE"` → 기존처럼 다시 투입 버튼 두 개

확인 창 글(`confirmOf("confirm_clear", card)`, card에 `pode`와 `zones`를 실어 보냄):
- zones `["HALL","WORK_DOCK"]` → 첫 줄 `"pode1가 쥔 복도(HALL) · 작업대 도크(WORK_DOCK)을 현장에서 비웠는지 확인하세요. 확인하면 다른 Pode가 이 구역을 지나갑니다."`
- zones `[]` → `"pode1는 쥔 구역이 없습니다. 운행에서 빼고 [다시 투입]을 기다립니다."`

보낼 본문: `sendPayload(s, {command:"confirm_clear", target:"robot", key:"pode1", kind:"confirm_clear", card:{zones:["HALL"]}}, null, 7)` → `{account_id:7, robot_id:"pode1", zone_ids:["HALL"], via:"button", confirm:true}`.

`words.test.js`: `zoneText` 세 경우(둘, 하나, 모르는 코드).

- [ ] **Step 2: 실패 확인**

Run: JS 시험 명령
Expected: FAIL (`isolationZones is not a function` 등)

- [ ] **Step 3: 구현**

- `isolationZones`: `s.alerts`에서 `code === "ROBOT_ISOLATED" && robot_id === robotId`를 `created_at`이 늦은 순(같으면 `alert_id`가 큰 순)으로 골라 첫 알림만 본다. 정규식은 `/holds \[([^\]]*)\]$/`로 잡는다. 안이 비면 `[]`. 아니면 `,`로 나눠 앞뒤 공백과 따옴표 한 쌍(`'` 또는 `"`)을 떼고, 모두 `^[A-Z][A-Z0-9_]*$`이면 목록, 하나라도 아니면 `null`.
- `commandView`: `reinstatable` 다음 가지로, `kind==="POD"`이고 `fault==="ERROR"`인 로봇이면 `[{...button("confirm_clear"), disabled: zones === null}]`를 쓴다. `note`는 `zones === null`일 때만 `CONFIRM_CLEAR_UNKNOWN`이다. `enabled` 계산은 그대로 둔다.
- `app.js` `commandBox`: `b.disabled = !v.enabled || bt.disabled`. `v.note`가 있으면 `h("div","cmd-note",v.note)`를 붙인다. 로봇 카드가 `openConfirm`에 넘기는 `card`에 `{pode: robotId, zones}`를 싣는다(`commandBox`의 `card` 인자, 로봇 카드 호출 896줄 근처).
- `confirmOf("confirm_clear", card)`: 위 두 글 중 하나를 `lines`로 내고 `check: null`.
- `sendPayload`: `confirm_clear`이면 `{account_id, robot_id: d.key, zone_ids: d.card.zones, via:"button", confirm:true}`.

- [ ] **Step 4: 통과 확인**

Run: JS 시험 명령
Expected: 5개 파일 모두 PASS

- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/web/static
git commit -m "feat(admin): 현황 카드 [운행 복귀 확인] — 격리 알림의 쥔 구역으로 (C-15 보완)"
```

---

### Task 3: 알림 본문 · 시각

**Files:**
- Modify: `web/static/common/words.js` (`ALERT_CODE_TEXT` 300-310 근처)
- Modify: `web/static/admin/state.js` (`alertItems` 466-471)
- Modify: `web/static/admin/app.js` (알림 그리기 938-945, `cl-alert-msg` 784), `web/static/admin/admin.css` 또는 쓰는 css 파일(`a-raw` 한 줄)
- Test: `web/static/test/words.test.js`, `admin.test.js`

**Interfaces:**
- Consumes: Task 2의 `zoneText`, `isolationZones`의 구역 읽기 규칙. `alertBodyText`는 `words.js` 안에서 같은 규칙을 쓸 수 있게 `parseHolds(message): string[] | null`을 `words.js`로 옮기고, `isolationZones`가 그것을 부르게 한다.
- Produces:
  - `words.js`: `export function alertBodyText(alert): string`, `export function alertTimeText(iso: string, now: Date): string`, `export function parseHolds(message: string): string[] | null`
  - `alertItems` 항목: `{alertId, title, text: alertBodyText(a), raw: a.message, tone, at: alertTimeText(a.created_at, now)}`. `alertItems(s, now = new Date())`.

- [ ] **Step 1: 실패하는 시험 쓰기**

`words.test.js`:
- ROBOT_ISOLATED `{robot_id:"pode1", message:"ROBOT_ERROR (FORCED ); holds ['HALL']"}` → `"pode1가 멈춰 운행에서 빠졌습니다. 쥔 구역: 복도(HALL). 현장을 확인한 뒤 [운행 복귀 확인]을 누르세요. (시험 강제 입력)"`
- 같은데 `FORCED`가 없고 구역 모양이 깨짐 → `"pode1가 멈춰 운행에서 빠졌습니다. 현장을 확인한 뒤 [운행 복귀 확인]을 누르세요."`
- LATE_COMMAND_RESULT `{robot_id:"pode1"}` → `"pode1에 보낸 관리 명령의 결과가 늦게 왔습니다. 화면에서 이미 처리했으면 닫아도 됩니다."`, `robot_id:null` → `"관리 명령의 결과가 늦게 왔습니다. 화면에서 이미 처리했으면 닫아도 됩니다."`
- 나머지 16개 코드: 각 코드의 결과가 빈 글이 아니고, 메시지 원문과 같지 않으며, 영문 대문자 코드(`/[A-Z]{3,}_[A-Z]/`)를 담지 않음.
- 모르는 코드 `{code:"NEW_THING", robot_id:"pode2"}` → `"pode2 · " + alertCodeText("NEW_THING")` (설계의 대체 꼴 "{로봇} · {제목}"). 로봇이 없으면 `alertCodeText("NEW_THING")`만.
- `alertTimeText("2026-12-16T19:24:12+09:00", new Date("2026-12-16T20:00:00+09:00"))` → `"19:24:12"`, 전날 → `"12-15 19:24"`. 시험은 `TZ=Asia/Seoul`을 가정하지 않도록 `now`를 같은 날 같은 지역 시각으로 만든다(`new Date(2026,11,16,20,0,0)` 꼴). 해석이 안 되는 글은 그대로 돌려준다.

`admin.test.js`: `alertItems(s, now)` 항목이 `text`(본문), `raw`(원문), `at`(짧은 시각)을 갖는지 확인한다.

- [ ] **Step 2: 실패 확인** — JS 시험 명령, FAIL

- [ ] **Step 3: 구현**

- 나머지 16개 코드의 글은 같은 꼴로 쓴다. 꼴은 "{로봇}에 무엇이 일어났는지 + 관리자가 할 일"이고 화면 말만 쓴다. `order_id` · `trip_id` · `product_id`가 있으면 써도 된다. 상품은 번호 대신 이름을 쓰고 싶으면 `alertBodyText(alert, products)`로 둘째 인자를 받는다(없으면 번호).
- `app.js` 알림: `a-text`(본문) 아래 `h("div","a-raw",a.raw)`를 넣고 `title` 속성에 원문 전체를 넣는다. css는 `.a-raw { color: 회색; font-size: 작게; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }`이고 정확한 값은 기존 회색 · 작은 글 변수를 따른다.
- `cl-alert-msg` 닫기 창도 `alertBodyText`를 쓴다.

- [ ] **Step 4: 통과 확인** — JS 시험 명령, PASS

- [ ] **Step 5: 커밋**

```bash
git commit -am "feat(admin): 알림을 화면 말 본문 + 원문 한 줄로, 시각은 짧게 (C-15 보완)"
```

---

### Task 4: `hide_kind` 값 · 화면 이름

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/admin_commands.py:84`
- Modify: `web/static/common/words.js:404`(규칙), `:411`(`FORCE_VALUE_TEXT.hide_kind` 지움)
- Modify: `web/static/test/force_keys_cases.json:6`
- Modify: 시험 화면이 값 이름을 그리는 곳(`FORCE_VALUE_TEXT`를 쓰는 함수, `grep -n FORCE_VALUE_TEXT web/static/admin/*.js`)
- Modify: `docs/설계/인터페이스_명세.md:548`, `docs/superpowers/specs/2026-12-16-sprint7-test-mode-design.md:358` + 그 문서 이력 한 줄
- Test: `test_admin_commands.py:497,509`, `admin.test.js:1378-1420`, `words.test.js:165`

**Interfaces:**
- Produces: `forceValueText(key: string, value: string, products: {kind,name}[]): string`(`words.js`). `hide_kind`는 `products`에서 `kind`로 이름을 찾고, 없으면 코드 그대로 쓴다. `swap_fail`은 지금 표 그대로다.

- [ ] **Step 1: 시험 고치기 · 더하기**

- Python: `("arm_left","CONDITION","hide_kind","choco_ball")` 받음. `"mnms"` 거절(기존 거절 경우와 같은 결과).
- JS: 1378줄 기대값을 `one_of:choco_bar,mentos,choco_ball`로. `forceValueText("hide_kind","choco_ball",[{kind:"choco_ball",name:"M&M's"}]) === "M&M's"`, 상품 없음 → `"choco_ball"`, `forceValueText("swap_fail","TAKE_FULL",[]) === "찬 바구니 빼기"`.

- [ ] **Step 2: 실패 확인** — 두 시험 명령, FAIL

- [ ] **Step 3: 구현** — 값 셋을 고치고, 시험 화면의 값 이름 표시를 `forceValueText(key, v, s.products)`로 바꾼다. 명세 548줄 · 설계 358줄 값을 `choco_ball`로 바꾸고 "실물 Phody는 상품표가 바뀔 때까지 `choco_ball`을 거절(신초희 님 협의)"을 덧붙인다. 명세 v0.23 이력의 "12-16 보탬"에 `hide_kind` 값을 더한다.

- [ ] **Step 4: 통과 확인** — 두 시험 명령, PASS

- [ ] **Step 5: 커밋** (설계 문서 · 명세 → spec-reviewer · decision-scout → `--mark`)

```bash
git commit -am "fix(admin): hide_kind 값을 팀 상품 코드 choco_ball로, 이름은 상품 목록에서 (C-15 보완)"
```

---

### Task 5: 시험 주문 상품을 이름으로

**Files:**
- Modify: `pc/service_bridge/service_bridge/tools/prepare_test_orders.py`
- Modify: `docs/시험_모드_실행_안내.md` 2절, `docs/개발_규칙.md:129`
- Test: `pc/service_bridge/test/test_clone_test_db.py` (139, 207 줄의 `f"{pid}:1"` 경우 포함)

**Interfaces:**
- Produces:
  - `parse_named_items(text: str) -> list[tuple[str, int]]`: `"마이구미:2,참붕어빵:1"` → `[("마이구미",2),("참붕어빵",1)]`. 개수는 1 이상 정수, 빈 이름 · 모양 틀림은 `ValueError`(argparse `p.error`로).
  - `resolve_products(conn, wanted: list[tuple[str,int]]) -> tuple[tuple[OrderLine, ...], list[str], list[str]]`: (주문 줄, 줄별 상품 이름, 모르는 이름 목록). 맞춤은 `kind` 대소문자 무시 같음, 또는 `name`에서 공백을 빼고 대소문자 무시 같음. 숫자만인 글은 맞추지 않는다(모르는 이름).
  - `tools/order.py` `parse_lines`는 건드리지 않는다.

- [ ] **Step 1: 실패하는 시험 쓰기**

- `test_prepare_by_name_t_prefix_and_pause`: `--items mygummy:2,참붕어빵:1` → 주문 생김, 출력 줄 `prepare_test_orders: 주문 T-…-0001 운반 건 T-…-0001-1 (과즙팡 비타민 마이구미 2 · 참붕어빵 1)`(정규식으로 번호 부분만 느슨히), 작업 모드 정지.
- `test_prepare_name_ignores_space_and_case`: `"자유시간mini:1"`과 `"MENTOS:1"` → 맞음.
- `test_prepare_number_is_unknown`: `"3:2"` → 주문 0, stderr에 `모르는 상품: 3. 쓸 수 있는 이름: ` 포함, 정지 기록됨, 반환 1.
- `test_prepare_unknown_name_no_orders_still_pauses`: `"초코:1,mentos:1"` → 주문 0(mentos도 안 넣음), stderr에 `모르는 상품: 초코`, 쓸 수 있는 이름에 `mentos(미니멘토스 레인보우)` 포함, 정지, 반환 1.
- 기존 139 · 207 줄 시험은 `f"{pid}:1"` 대신 그 상품의 `kind`를 쓴다.

- [ ] **Step 2: 실패 확인** — 브리지 시험 명령에 `test_clone_test_db.py`, FAIL

- [ ] **Step 3: 구현** — `main`은 `parse_named_items`로 먼저 모양만 검사한다. 연결 뒤 `resolve_products`를 부른다. 모르는 이름이 있으면 `_pause(conn)`, stderr에 `모르는 상품: {이름들 ", "로}. 쓸 수 있는 이름: {kind(name), …}`(product_id 순), `return 1`. 다 맞으면 `prepare(...)`. 성공 줄 끝에 `({이름 개수 · …})`를 붙인다. `--items` 도움말은 `"상품:개수,… 상품은 코드나 이름. 예 mygummy:2,참붕어빵:1"`이다. 실행 안내 2절과 `개발_규칙.md:129` 예시를 이름으로 바꾼다.

- [ ] **Step 4: 통과 확인** — 브리지 시험 명령 전체, PASS

- [ ] **Step 5: 커밋**

```bash
git commit -am "feat(tools): prepare_test_orders 상품을 코드 · 이름으로 받음 (C-15 보완)"
```

---

### Task 6: 작은 화면 고침 · 실행 안내 · 이력

**Files:**
- Modify: `web/static/admin/state.js:808` (`robotCards`)
- Modify: `web/static/common/words.js:39` (`MODE_TEXT`)
- Modify: `web/static/admin/index.html`, `web/static/customer/index.html` (파비콘), 관리자 머리 css (`white-space: nowrap`)
- Modify: `.gitignore` (`.playwright-mcp/`)
- Modify: `docs/시험_모드_실행_안내.md` 4절 · 7절
- Modify: `docs/superpowers/specs/2026-12-16-sprint7-test-mode-followup-design.md` (판 v0.2, "구현됨" 이력 한 줄)
- Test: `admin.test.js`, `words.test.js`

**Interfaces:**
- Consumes: 없음 (다른 작업과 독립)

- [ ] **Step 1: 실패하는 시험 쓰기**

- `robotCards`: `kind:"ARM"`, `trip_id:null` → `sub === ""`. `kind:"POD"`, `trip_id:null`, `battery:81.4` → `"배터리 81%"`. 운반 건이 있으면 그 번호.
- `MODE_TEXT.NORMAL === "정상 운영"`, `MODE_TEXT.TEST === "시험 모드"`. `CENTRAL_TEXT`의 "실행 중"은 그대로(기존 시험 유지).

- [ ] **Step 2: 실패 확인** — JS 시험 명령, FAIL

- [ ] **Step 3: 구현**

- 위 두 가지를 고친다. 두 `index.html` `<head>`에 `<link rel="icon" href="data:,">`를 넣는다. 관리자 머리(모드 · 중앙 표시 줄)에 `white-space: nowrap`를 넣는다. 좁은 폭 기준은 손으로 정한다(낮은 우선).
- `.gitignore`에 `.playwright-mcp/`를 넣는다.
- 실행 안내 4절에 명령줄 대체를 넣는다. 화면 버튼이 꺼졌을 때(쥔 구역 모름) `ros2 service call /fleet/confirm_clear fleet_interfaces/srv/ConfirmClear "{robot_id: pode1, zone_ids: ['HALL'], note: '현장 확인', request_id: '$(uuidgen)'}"`를 쓰고, 이것이 "늦게 온 결과" 알림 하나를 남긴다(닫으면 됨)고 적는다.
- 실행 안내 7절(시험 끝 확인)에 "격리된 Pode가 없음(현황 카드에 [운행 복귀 확인] · [다시 투입]이 없음)" 줄을 더한다.
- 보완 설계 문서 머리 판을 v0.2로 올리고 이력 한 줄 "12-16 구현 계획대로 반영"을 단다.

- [ ] **Step 4: 통과 확인** — JS 시험 명령, PASS

- [ ] **Step 5: 커밋** (설계 문서 → spec-reviewer · decision-scout → `--mark`)

```bash
git commit -am "fix(admin): 팔 카드 배터리 줄 빼기 · 정상 운영 표기 · 파비콘, 실행 안내 보완 (C-15 보완)"
```

---

### Task 7: 전체 확인 · 실물 화면 확인

**Files:** 없음 (확인만)

- [ ] **Step 1:** `python tools/ci/check_contract.py` → 심각 0
- [ ] **Step 2:** 브리지 시험 명령 전체 · JS 시험 명령 → 모두 PASS
- [ ] **Step 3:** `cd ~/iponic_ws && colcon build --packages-select service_bridge` → 성공. 띄워 둔 `iponic-real` 세션의 브리지를 다시 시작한다.
- [ ] **Step 4:** 가짜 fleet로 확인한다. 시험 모드로 전환하고 시험 화면에서 pode1에 `STATE ERROR`를 넣는다. 그러면 알림 본문에 "쥔 구역: …"이 보이고, 현황 카드에 [운행 복귀 확인]이 켜져야 한다. 버튼을 누르고 창 글을 확인한 뒤 보내면 결과 ACCEPTED → APPLIED이고 카드가 [다시 투입]으로 바뀐다. 다시 투입한다. 그 다음 `prepare_test_orders --items mygummy:2,참붕어빵:1`의 출력 줄을 확인하고, 시험 모드를 끝낸다.
- [ ] **Step 5:** Playwright로 관리자 화면 한 장을 찍어 확인한다. 저장은 `.playwright-mcp/`에 하고, 확인 뒤 지운다.
- [ ] **Step 6:** 결과를 사용자에게 알린다. push · PR은 사용자 확인 뒤.
