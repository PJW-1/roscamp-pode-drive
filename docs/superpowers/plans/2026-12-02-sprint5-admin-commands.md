# 스프린트 5 #5 관리 명령 API · 브리지 → fleet 호출 · 관리자 버튼 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 관리자가 HELD 카드의 [일부 출고 강제 처리] · 팔 카드의 [장애 처리 완료]를 누르면 `admin_action` 행이 먼저 커밋되고(202), 브리지가 그 행을 보고 fleet `/fleet/force_partial` · `/fleet/fault_resolved`를 IR-40 한도로 부르며, 결과(거절 · 보내지 못함 · 결과 모름 · fleet이 받음)가 관리자 화면에 보인다. 주문 코어가 `force_partial`을 처리하고, 관리자 화면에 열린 알림 목록과 보류 사유가 보인다.

**Architecture:** 웹(`web/app.py`)은 새 core 모듈 `core/admin_commands.py`로 판단 · 접수만 하고 브리지 노드를 깨운다(`wake_commands`). 새 `ros/command_sender.py`가 `Dispatcher`와 같은 틀(1초 타이머 + guard condition, 상태는 `_tick` 안에서만)로 DB outbox(`admin_action.result='SENT'`)를 읽어 보내고, 응답 · 무응답 · 보내지 못함을 core 함수로 쓴다. `final_result`와 `command_result` 사건은 `core/commands.py`에서 뽑아낸 `write_final` 한 곳이 쓴다. 주문 코어 `orchestrator.on_trip_command`가 `force_partial`을 받아 #4와 같은 출고 흐름으로 끝낸다. 알림 · 보류 사유는 DB 트리거 `fn_notify_change`가 사건에 싣고 브리지는 관리자 WS에만 보낸다.

**Tech Stack:** Python 3.12, ROS 2 Jazzy(rclpy, colcon), FastAPI · pydantic, pytest, PostgreSQL 16 + psycopg 3(`psycopg_pool`), 브라우저 ES 모듈 + headless chromium 시험.

**Spec:** `docs/superpowers/specs/2026-12-02-sprint5-admin-commands-design.md` (이하 "설계"). 실행자는 계획과 설계를 함께 읽는다. 둘이 어긋나면 설계가 원본이고, 아래 "판정"은 설계가 정하지 않았거나 코드와 맞지 않는 곳에 대한 이 계획의 결정이다.

## Global Constraints

- 문서 · 주석 · 커밋 메시지는 한국어. 코드 이름은 기존 파일의 영어 이름 규칙을 따른다. 커밋 메시지 머리는 `feat(service_bridge): ... (로드맵 #5)` 꼴, 끝은 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 브랜치 `feat/sprint5-order-manage`에서 작업. 푸시 · PR · 브랜치 생성은 하지 않는다.
- `design/db/secrets/`, `~/.pgpass`는 열지도 출력하지도 않는다. 에이전트는 docker 명령을 돌리지 않는다(`design/db/tools/gen_sql.sh` 포함). `tools/net/net_ds.sh`의 로컬 변경은 커밋하지 않는다.
- 시험 실행:
  - 브리지: `export IPONIC_DB_DSN=service=ifp_test IFP_PG_DSN=service=ifp_test_admin` 뒤 `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q`
  - DB: 같은 환경 변수로 `~/venv/iponic/bin/python -m pytest design/db/tests -q`
  - `conftest.py`가 틀 DB `sb_tmpl`을 지우고 다시 만든다. **브리지 시험을 두 개 동시에 돌리지 않는다**(다른 작업 폴더 · 다른 에이전트 포함).
  - 원래 있던 실패 `test_dispatch.py::test_fifth_failure_rests_and_alerts`는 이 계획과 무관하다. 아래 "Expected: PASS"는 이 하나를 빼고 읽는다.
  - ROS가 드는 시험(fleet_manager, 브리지 노드 시험) 전에: `(cd "$IPONIC_WS" && colcon build --packages-up-to fleet_manager) && source "$IPONIC_WS/install/setup.bash"`(설치본은 복사본이라 fleet_core를 고치면 다시 빌드), 이어서 `FLEET_DOMAIN_ID=<n> FLEET_LOCAL=1 source tools/net/net_ds.sh`.
  - fleet 코어: `cd pc/fleet_core && python3 -m pytest -q`
  - 화면: `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` → `결과: 통과 N · 실패 0`
- 재고: 원장 `stock_ledger` INSERT만 재고를 바꾼다. 원장에 `ON CONFLICT` 금지, `product`에 `FOR UPDATE` 금지. 강제 처리로 생긴 PARTIAL은 fleet `ReportTrip` → `apply_report` → `ship_stock`으로 이미 빠지므로 #5 코드에서 `ship_stock`을 따로 부르지 않는다(설계 4.8).
- 팀원 파일 `pc/fleet_core/fleet_core/arm/`(박정욱 님)과 `pc/fleet_manager/fleet_manager/fleet_manager_node.py`(S4는 #7)는 고치지 않는다. `sim/`(박정욱 님 영역)은 건드리지 않는다.
- 인터페이스를 바꾸면 `contract.yaml` · 명세 · (필요하면) 통신 규칙을 같은 커밋에서. 이 계획은 ROS 인터페이스(`contract.yaml`, `.srv`)를 바꾸지 않는다. HTTP · WS는 `docs/설계/인터페이스_명세.md` 3.1에 있으므로 그 줄은 **코드를 바꾸는 태스크의 커밋**에 넣는다(Task 3 · 4 · 6).
- 설계 검토 사항에서 "열림" · "제안"인 것은 짐작해 구현하지 않는다(Q-04 열림 → Task 5 판정 참고).
- `order_db.sql`은 원래 `dbml2sql`로 만들지만 docker를 못 쓰므로, 칸 설명은 `order_db.dbml` 노트와 `order_db.sql` `COMMENT ON`을 같은 글로 손으로 고친다(커밋 `803e85c`와 같은 방식).
- Task 6은 SQL 함수를 바꾼다. 개발 DB는 compose를 다시 띄워 새로 만들어야 반영된다(사용자 몫, 커밋 메시지에 적음). 시험 DB는 conftest가 새로 만든다.

## Review Focus

1. **같은 `Idempotency-Key`가 동시에 두 번**(두 번 클릭 · 스크립트 재전송이 겹침): 행 하나, 두 답 모두 같은 `request_id`, 깨우기는 한 번. 시험: Task 1 `test_same_key_at_once_makes_one_row`, Task 3 `test_admin_command_replay_same_answer_wakes_once`.
2. **창(15 s) 도중 브리지 재시작**: 창 안의 행은 같은 `request_id`로 이어 보내고, 창이 지난 행은 ⑦ `UNCONFIRMED` + 알림. 재시작 전 행을 새 프로세스가 한 번도 못 보내고 창이 끝나면 ⑤(거절)가 아니라 ⑦(결과 모름). 시험: Task 4 `test_restart_sweeps_old_rows_and_continues_fresh_ones`, `test_inherited_row_without_service_is_unconfirmed_not_rejected`.
3. **결과 모름 뒤에 온 fleet 응답 · `ReportCommand`**: 늦은 거절은 `UNCONFIRMED` → `REJECTED` 한 번(알림은 열린 채), 늦은 받음은 `result`만, 늦은 `ReportCommand` 끝 상태는 한 번 반영. 시험: Task 2 `test_late_rejection_after_unconfirmed_corrects_once`, `test_unconfirmed_then_report_command_accepted_changes_once`.
4. **명령이 가는 동안 운반 건이 HELD를 벗어남**(다른 관리자가 먼저 처리 · fleet이 다시 묶음): 주문 코어는 `ORDER_STATE`로 거절하고, 화면은 버튼을 숨기되 기다리던 결과 글은 남긴다. 시험: Task 5 `test_a_second_force_partial_after_the_first_is_refused`, Task 7 `admin: HELD를 벗어난 운반 건도 기다리던 결과 글은 남음`.
5. **고객 쪽으로 새는 것**: 고객 WS는 `alert_raised` · `alert_resolved` · `trip_changed`를 받지 않고, 고객 스냅샷에 `alerts` · `hold_reason`이 없다. 시험: Task 6 `test_admin_gets_alert_events_customer_does_not`, `test_customer_snapshot_has_no_alerts_or_hold_reason`.

---

## PR 묶음 (2026-12-02 사용자 결정)

이 계획은 PR 둘로 나눠 낸다. 그 앞의 PR-1은 이 계획 밖이다.

- **PR-1 (이 브랜치 `feat/sprint5-order-manage`)**: 로드맵 #4 + #6(이미 이 브랜치에 있음) + DB 없는 브리지 대역(로드맵 구현 가이드 6장 결정, `pc/service_bridge/service_bridge/tools/board_trips_stub.py`를 키움) + 주문 코어 `on_force_ship`을 `ARM_FAULT` 보류에 한해(v2.4 규칙. `ROBOT_FAULT` 보류를 받는 일은 D-20에 따라 #15에 남음). 목표: `arm_fault`를 포함한 기존 가짜 시나리오가 통과함. 그 뒤 사용자가 GitHub에서 `dev`로 PR을 연다.
- **PR-2 (#5-1 관리 명령)**: 이 계획의 Task 1 · 2 · 3 · 4 · 5 · 7과 문서 Task 9a. 로드맵 #7(스크립트)은 #5의 POST · GET API만 쓰며, 설계 · 계획은 따로 나중에 쓴다.
- **PR-3 (#5-2 알림 목록 · 보류 사유)**: Task 6 · 8과 문서 Task 9b. PR-2 위에 쌓는다 — Task 8이 Task 7과 같은 화면 파일을 고치고, Task 6의 `test_unconfirmed_command_alert_reaches_admin_ws`가 Task 2를 필요로 한다.
- **브랜치**: PR-2는 PR-1의 추가분이 끝난 이 브랜치에서 새 브랜치 `feat/sprint5-admin-commands`를 따서 이어 간다. PR-1이 병합되면 `dev`를 그 브랜치에 병합한다(rebase 아님, merge).

---

## File Structure

| 파일 | 할 일 | 태스크 |
|---|---|---|
| `pc/service_bridge/service_bridge/core/admin_commands.py` (새) | 명령 표, 접수 · 읽기, 보내기 결과 쓰기 ②~⑦ | 1 · 2 |
| `pc/service_bridge/service_bridge/core/commands.py` | `write_final` 뽑아내기 | 2 |
| `pc/service_bridge/service_bridge/core/intake.py` | `account_role` | 1 |
| `pc/service_bridge/service_bridge/web/app.py` | POST · GET 경로, `current_account` 역할, `wake_commands`, alert TODO 풀기 | 3 · 6 |
| `pc/service_bridge/service_bridge/ros/command_sender.py` (새) | outbox 보내기 타이머 | 4 |
| `pc/service_bridge/service_bridge/ros/bridge_node.py`, `ros/convert.py`, `main.py` | 보내기 켜기 · 요청 변환 · 깨우기 연결 | 4 |
| `pc/service_bridge/service_bridge/core/snapshot.py`, `core/events.py` | `alerts` · `hold_reason`, 알림 사건 나누기 | 6 |
| `design/db/order_db_extra.sql`, `order_db.dbml`, `order_db.sql` | `fn_notify_change` · `fn_ws_event_notify`, 칸 설명 | 2 · 6 |
| `pc/fleet_core/fleet_core/common/commands.py`, `orders/orchestrator.py` | `FORCED_PARTIAL` · `TRIP_RECEIVED`, `on_trip_command` | 5 |
| `pc/service_bridge/service_bridge/web/static/{admin,common,customer,test}/*` | 버튼 · 확인 창 · 결과 · 알림 목록 · 보류 사유 · 장면 · 시험 | 7 · 8 |
| 시험: `test/test_admin_commands.py`(새), `test/test_command_sender.py`(새), `test_web.py`, `test_snapshot_events.py`, `design/db/tests/test_notify.py`, `pc/fleet_core/test/test_orders_force_partial.py`(새), `test_trip_command.py`, `test_report_trip_cmd.py` | | 1 ~ 8 |
| 문서 (Task 9a · 9b) | 설계 8장 중 Task 3 · 4 · 6에 넣지 않은 것 | 9a(PR-2) · 9b(PR-3) |

**순서와 독립:** Task 1 → 2 → 3 → 4(브리지 명령 쪽, 차례). Task 5(fleet)와 Task 6(DB · WS)은 1 ~ 4와 서로 독립이라 아무 때나 해도 된다(단 브리지 시험은 동시에 돌리지 않음). Task 7은 Task 3의 응답 모양 뒤, Task 8은 Task 6의 칸 모양과 Task 7 뒤(같은 화면 파일을 고침). Task 9는 마지막. PR로는 Task 1 ~ 5 · 7 · 9a가 PR-2, Task 6 · 8 · 9b가 PR-3(PR-2 뒤에 쌓음, 위 "PR 묶음"). 그래서 Task 6은 PR-3에서 하지만 시험 `test_unconfirmed_command_alert_reaches_admin_ws`가 Task 2를 쓰므로 Task 2 뒤여야 한다.

---

### Task 1: core — 관리 명령 접수 · 읽기 (S1 앞부분)

**Files:**
- Create: `pc/service_bridge/service_bridge/core/admin_commands.py`
- Modify: `pc/service_bridge/service_bridge/core/intake.py` (`account_exists` 옆에 `account_role`)
- Test: Create `pc/service_bridge/test/test_admin_commands.py`

**Interfaces:**
- Consumes: `core.types.PlaceError`(오류 값 그대로 씀), DB `admin_action`(`request_id` UNIQUE, 제약 이름 `admin_action_request_id_key`).
- Produces (다음 태스크가 기댐):

```python
# core/intake.py
def account_role(conn: psycopg.Connection, account_id: int) -> str | None: ...

# core/admin_commands.py
@dataclass(frozen=True)
class CommandSpec:
    srv: str            # "TripCommand" · "RobotCommand" (fleet_interfaces/srv 이름)
    target_field: str   # "trip_id" · "robot_id"
    action: str         # admin_action.action

COMMANDS: dict[str, CommandSpec] = {
    "force_partial": CommandSpec("TripCommand", "trip_id", "FORCE_PARTIAL"),
    "fault_resolved": CommandSpec("RobotCommand", "robot_id", "FAULT_RESOLVED"),
}
ARMS = frozenset({"arm_left", "arm_right", "arm_ship"})   # contract placeholders.arm
ADMIN_ROLES = frozenset({"ADMIN", "DEV"})

@dataclass(frozen=True)
class AdminCommandIn:
    command: str
    request_id: str          # = Idempotency-Key
    account_id: int
    target: str              # trip_id 또는 robot_id
    via: str = "button"      # button · script
    confirm: dict | None = None

@dataclass(frozen=True)
class AdminCommandView:
    request_id: str
    command: str
    target: str
    result: str              # SENT · ACCEPTED · REJECTED
    reason: str              # result_detail, 없으면 ""
    final_result: str | None
    trip_status: str | None = None
    replayed: bool = False   # 같은 키로 다시 온 요청(아무것도 쓰지 않음)
    def body(self) -> dict: ...      # POST 답 6칸: request_id, command, target, result, reason, final_result
    def get_body(self) -> dict: ...  # body() + trip_status

def check_key(key: str | None) -> PlaceError | None: ...    # 없음 · UUID 아님 → 400 BAD_REQUEST
def place_command(conn, req: AdminCommandIn) -> AdminCommandView | PlaceError: ...
def read_command(conn, request_id: str) -> AdminCommandView | None: ...
```

- `place_command`는 트랜잭션을 스스로 연다(`place_order`와 같음). 잠금 · 시간 초과 예외는 그대로 올린다(웹이 503으로 바꿈). 역할 확인은 하지 않는다(웹 `current_account` 몫, 설계 4.1).
- 판단 순서: ① 같은 키 행이 있으면 (`action` · `account_id` · 대상)이 같으면 그 행을 `replayed=True`로, 다르면 `PlaceError(409, "IDEMPOTENCY_CONFLICT", ...)`(`via` · `confirm`은 비교하지 않음). ② `TripCommand`: `trip` 행 없으면 `PlaceError(404, "UNKNOWN_TRIP", ...)`; 있으면 `order_id`, `robot_id`(= `trip.robot_id`)도 쓴다. ③ `RobotCommand`: 대상이 `ARMS` 밖이면 `PlaceError(404, "UNKNOWN_ROBOT", ...)`. ④ `INSERT ... (account_id, action, order_id, trip_id, robot_id, request_id, result, payload) VALUES (..., 'SENT', {"via", "confirm"})`를 SAVEPOINT 안에서. `UniqueViolation`(`admin_action_request_id_key`)이면 새 트랜잭션에서 ①로 다시 답한다(`intake._KeyRace`와 같은 틀).
- 운반 건 상태(HELD인지)는 보지 않는다(설계 4.1, IR-60).
- `read_command`: `admin_action.action`을 `COMMANDS`의 거꾸로 표로 `command`에, 대상은 `TripCommand`면 `trip_id`, 아니면 `robot_id`. `trip_status`는 `trip_id`가 있을 때 `trip.status`.

**판정:** `ARMS`는 contract `placeholders.arm` 세 이름(`arm_ship` 포함)으로 둔다. fleet의 `fault_resolved` 대상은 `arm_left` · `arm_right`뿐(`fleet_manager_node.py:302`, contract `arm_fault_resolved` instances)이라 `arm_ship`은 fleet이 `UNKNOWN_TARGET`으로 거절한다 — 판단은 fleet 몫(IR-60)이고 웹은 "팔 이름인가"만 거른다(설계 4.1 표). core는 ROS 없이 돌아야 하므로 contract를 읽지 않고, 시험으로 contract와 같음을 지킨다.

- [ ] **Step 1: 시험 쓰기** — `test_admin_commands.py`. 틀: `seeded`(`accounts["admin"]`), 운반 건은 `intake.place_order`로 만든 뒤 `UPDATE trip SET status='HELD', robot_id='pode2'`. 키는 `str(uuid.uuid4())`.

```python
def test_check_key():
    assert check_key(None).status == 400 and check_key("").code == "BAD_REQUEST"
    assert check_key("abc").code == "BAD_REQUEST"
    assert check_key(str(uuid.uuid4())) is None

def test_place_writes_one_sent_row(conn, seeded, held):
    v = place_command(conn, AdminCommandIn("force_partial", K1, admin, held.trip_id))
    assert v.body() == {"request_id": K1, "command": "force_partial", "target": held.trip_id,
                        "result": "SENT", "reason": "", "final_result": None}
    assert v.replayed is False
    # admin_action: (account_id, action, trip_id, order_id, robot_id, result, final_result, payload)
    # == (admin, "FORCE_PARTIAL", trip, order, "pode2", "SENT", None, {"via": "button", "confirm": None})
    # ws_event command_result 0건

def test_script_via_and_confirm_are_kept(...):
    # via="script", confirm={"checked": True} → payload == {"via": "script", "confirm": {"checked": True}}

def test_same_key_same_body_replays_without_writing(...):
    # 두 번째 답 == 첫 답(.body()), replayed True, admin_action 1행

@pytest.mark.parametrize("change", ["target", "account", "command"])
def test_same_key_other_body_is_409(...):
    # 다른 운반 건 / 다른 ADMIN 계정 / fault_resolved("arm_left") → PlaceError 409 IDEMPOTENCY_CONFLICT, 1행

def test_unknown_trip_is_404(...):          # "T-없음" → 404 UNKNOWN_TRIP, 0행
def test_fault_resolved_needs_an_arm(...):
    # "pode1" → 404 UNKNOWN_ROBOT, 0행
    # "arm_left" → 행 action FAULT_RESOLVED, robot_id "arm_left", trip_id · order_id NULL

def test_same_key_at_once_makes_one_row(pool, conn, seeded, held):
    # 스레드 둘이 각자 pool.connection()으로 같은 키 place_command를 Barrier 뒤 동시에
    # → 두 답 모두 AdminCommandView, request_id 같음, replayed가 [False, True](순서 무관), admin_action 1행

def test_read_command_adds_trip_status(...):
    # place 뒤 read_command(K1).get_body() == {...6칸..., "trip_status": "HELD"}
    # read_command(str(uuid4())) is None; fault_resolved 행의 trip_status None

def test_commands_and_arms_match_contract():
    # yaml.safe_load(REPO / "interfaces/fleet_interfaces/contract.yaml")
    # placeholders["arm"]의 집합 == ARMS
    # COMMANDS 키마다 services에 같은 key가 있고 type == f"fleet_interfaces/srv/{spec.srv}"

def test_account_role(conn, seeded):
    # admin → "ADMIN", tester → "USER", 999999 → None
```

- [ ] **Step 2: 실패 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_admin_commands.py -q` / Expected: ImportError(모듈 없음)로 FAIL.
- [ ] **Step 3: 구현** — 위 Interfaces 그대로.
- [ ] **Step 4: 통과 확인** — Run: 브리지 시험 전체 / Expected: PASS.
- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/core/admin_commands.py pc/service_bridge/service_bridge/core/intake.py pc/service_bridge/test/test_admin_commands.py
git commit -m "feat(service_bridge): 관리 명령 접수 · 읽기 판단 core, 명령 표 force_partial · fault_resolved (로드맵 #5, D-05b · SB-17)"
```

---

### Task 2: core — 보내기 결과 쓰기 ②~⑦과 결과 모름 알림 (S1 뒷부분)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/commands.py:54-67` (`_apply`의 쓰기 부분을 `write_final`로)
- Modify: `pc/service_bridge/service_bridge/core/admin_commands.py`
- Modify: `design/db/order_db.dbml:123,148,149,152`, `design/db/order_db.sql:293,311,313,319` (칸 설명만, 표 정의 그대로)
- Test: `pc/service_bridge/test/test_admin_commands.py`, `pc/service_bridge/test/test_commands.py`(그대로 통과해야 함)

**Interfaces:**
- Produces:

```python
# core/commands.py — _apply는 이 함수를 부르도록 바꾸고 동작은 그대로
def write_final(conn: psycopg.Connection, action_id: int, rep: CommandIn) -> None:
    """final_result · result_detail(reason이 빈 값이면 그대로) 쓰기 + ws_event command_result 한 줄.
    data = {request_id, command, target, result, reason, detail}. 판정은 부른 쪽이 한다."""

# core/admin_commands.py
SEND_WINDOW_SEC = 15.0   # 보내기 창 (Q-09 임시 값, 설계 4.3)
DETAIL_NO_ANSWER = "fleet 응답 없음 5번"
DETAIL_NOT_SENT = "fleet 서비스 없음, 보내지 않음"
DETAIL_RESTART = "브리지 재시작"

@dataclass(frozen=True)
class SendItem:
    request_id: str
    command: str
    target: str
    expired: bool        # created_at <= now() - window

def pending_sends(conn, window_s: float) -> list[SendItem]: ...
def record_reply(conn, request_id: str, accepted: bool, reason: str, detail: str) -> None: ...  # ② ③
def record_unconfirmed(conn, request_id: str, detail: str) -> bool: ...   # ④ ⑦, 썼으면 True
def record_not_sent(conn, request_id: str) -> bool: ...                   # ⑤, 썼으면 True
```

- 모든 함수는 자기 트랜잭션(`with conn.transaction()`)을 열고, 쓰기 전에 `SELECT ... FROM admin_action WHERE request_id = %s FOR UPDATE`(설계 4.2, `commands._apply`와 같은 순서).
- `pending_sends`: `result='SENT' AND final_result IS NULL AND action = ANY(<COMMANDS의 action>)`, `ORDER BY created_at, action_id`, `expired`는 DB `now()` 기준. 창이 지난 행도 돌려준다(보내는 쪽이 ④ · ⑤ · ⑦을 가린다, Task 4).
- `record_reply`: `accepted` → `result='SENT'`일 때만 `result='ACCEPTED'`, `final_result`는 건드리지 않음(②, ⑥이 먼저 와도 맞음). 거절 → `result='REJECTED'`, `result_detail=reason`; `final_result`가 NULL 또는 `UNCONFIRMED`일 때만 `write_final(REJECTED, reason, detail)`(③).
- `record_unconfirmed`: `final_result IS NULL`일 때만 `write_final(UNCONFIRMED, reason="", detail=detail)` + 같은 트랜잭션에서 `alert`: `level='WARN'`, `code='COMMAND_UNCONFIRMED'`, `source='service_bridge'`, `event_id=request_id`, 그 행의 `order_id` · `trip_id` · `robot_id`, `message=f"관리 명령 결과 모름: {command} {target}"`, `detail={"request_id", "command", "target", "why": detail}`, `ON CONFLICT (event_id) DO NOTHING`.
- `record_not_sent`: `final_result IS NULL`일 때만 `write_final(REJECTED, reason="", detail=DETAIL_NOT_SENT)`. 알림 없음.
- 사건의 `command`는 명령 표 키(`force_partial`), `target`은 trip_id 또는 robot_id.
- 칸 설명(dbml 노트 = sql COMMENT 같은 글): `alert.code` 웹 코드 목록에 `COMMAND_UNCONFIRMED`; `admin_action.request_id` "관리 명령은 `Idempotency-Key`(UUID) 그대로"; `payload` "관리 명령은 `{via, confirm}`"; `final_result` "fleet 거절 · 결과 모름 · 보내지 못함은 브리지가 씀(설계 4.2 ③④⑤⑦)".

- [ ] **Step 1: 시험 쓰기** — Task 1의 틀에 `row = place_command(...)`, `events(conn)` = `command_result` 사건 `data` 목록, `unconfirmed(conn)` = `COMMAND_UNCONFIRMED` 알림 줄.

```python
def test_accepted_reply_changes_only_result(...):
    record_reply(conn, K, True, "", "")
    # (result, final_result) == ("ACCEPTED", None), events == []

def test_rejected_reply_writes_final_and_one_event_no_alert(pool, conn, ...):
    record_reply(conn, K, False, "NOT_IMPLEMENTED", "주문 쪽 미구현")
    # (result, result_detail, final_result) == ("REJECTED", "NOT_IMPLEMENTED", "REJECTED")
    # events == [{"request_id": K, "command": "force_partial", "target": trip,
    #             "result": "REJECTED", "reason": "NOT_IMPLEMENTED", "detail": "주문 쪽 미구현"}]
    # 알림 0건. 이어서 apply_command(pool, CommandIn(K, "force_partial", trip, "REJECTED",
    #   "NOT_IMPLEMENTED", ""), D()) == CommandOut(True, "DUPLICATE"), events 1건 그대로

def test_report_command_first_then_accepted_reply_keeps_final(...):
    # apply_command ACCEPTED → APPLIED, 그 뒤 record_reply(True) → (ACCEPTED, ACCEPTED), events 1건

def test_unconfirmed_once_with_one_alert(...):
    assert record_unconfirmed(conn, K, DETAIL_NO_ANSWER) is True
    assert record_unconfirmed(conn, K, DETAIL_RESTART) is False
    # final UNCONFIRMED, events 1건(reason "", detail "fleet 응답 없음 5번")
    # 알림 1건: event_id K, level WARN, source service_bridge, trip_id trip, robot_id "pode2",
    #           status OPEN, detail->>'why' == "fleet 응답 없음 5번"

def test_late_rejection_after_unconfirmed_corrects_once(...):
    record_unconfirmed(conn, K, DETAIL_NO_ANSWER)
    record_reply(conn, K, False, "ORDER_STATE", "")
    record_reply(conn, K, False, "ORDER_STATE", "")
    # final REJECTED, events 2건(UNCONFIRMED, REJECTED), 알림 1건 status OPEN 그대로

def test_late_acceptance_after_unconfirmed_keeps_unconfirmed(...):
    # record_unconfirmed 뒤 record_reply(True) → (ACCEPTED, UNCONFIRMED)

def test_unconfirmed_then_report_command_accepted_changes_once(pool, conn, ...):
    # record_unconfirmed 뒤 apply_command ACCEPTED → APPLIED, final ACCEPTED;
    # 다시 apply_command REJECTED → LATE(FINAL_ALREADY) (기존 규칙), final 그대로

def test_not_sent_writes_rejected_without_alert(...):
    assert record_not_sent(conn, K) is True
    # final REJECTED, events[-1] reason "" · detail "fleet 서비스 없음, 보내지 않음", 알림 0건
    # 이미 final이 있으면 record_not_sent · record_unconfirmed 모두 False, 아무것도 안 바뀜

def test_pending_sends_marks_expired_rows(...):
    # 행 A(지금), 행 B(UPDATE created_at = now() - interval '20 seconds'), 행 C(ACCEPTED)
    # pending_sends(conn, 15.0) == [SendItem(B, "force_partial", tripB, True), SendItem(A, ..., False)]
```

- [ ] **Step 2: 실패 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_admin_commands.py pc/service_bridge/test/test_commands.py -q` / Expected: 새 시험 FAIL(이름 없음), `test_commands.py`는 PASS.
- [ ] **Step 3: 구현** — `write_final`을 뽑고 `_apply`가 부르게(동작 그대로). 나머지는 위 Interfaces.
- [ ] **Step 4: 통과 확인** — Run: 브리지 시험 전체 / Expected: PASS(`test_commands.py` 포함).
- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/core/commands.py pc/service_bridge/service_bridge/core/admin_commands.py pc/service_bridge/test/test_admin_commands.py design/db/order_db.dbml design/db/order_db.sql
git commit -m "feat(service_bridge): 관리 명령 보내기 결과 쓰기(②~⑦)와 결과 모름 알림 COMMAND_UNCONFIRMED (로드맵 #5, IR-62 · Q4)"
```

---

### Task 3: 웹 — `POST · GET /api/admin/commands` (S2)

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/app.py` (`current_account` `:55-58`, `create_app` `:108-111`, 경로는 `/api/orders` 다음 · 정적 마운트 `:313` 앞)
- Modify: `docs/설계/인터페이스_명세.md` 3.1 표(`:102` 줄 고치기 + GET 줄), 8장 변경 이력(v0.5 줄)
- Test: `pc/service_bridge/test/test_web.py` (`_make_client` `:34-40`에 명령 깨우기 가짜)

**Interfaces:**
- Consumes: Task 1의 `check_key` · `COMMANDS` · `ADMIN_ROLES` · `place_command` · `read_command` · `AdminCommandIn`, `intake.account_role`.
- Produces:

```python
def current_account(conn, account_id: int | None, roles: frozenset[str] | None = None) -> int:
    # 없음 → 404 UNKNOWN_ACCOUNT, roles가 있고 역할이 밖이면 403 NOT_ADMIN ("관리자 계정이 아님")

def create_app(pool, dsn, mode, wake_dispatch, wake_commands: Callable[[], None] = lambda: None) -> FastAPI

class _CommandBody(BaseModel):   # ConfigDict(strict=True, extra="forbid")
    account_id: int
    trip_id: str | None = None
    robot_id: str | None = None
    via: Literal["button", "script"] = "button"
    confirm: dict | None = None

@app.post("/api/admin/commands/{command}", status_code=202)   # 답: view.body()
@app.get("/api/admin/commands/{request_id}")                  # 답: view.get_body(), 없으면 404 UNKNOWN_REQUEST
```

- POST 순서: `check_key`(400) → `command not in COMMANDS` → 404 `UNKNOWN_COMMAND` → 대상 칸(`getattr(body, spec.target_field)`)이 비면 400 `BAD_REQUEST` → `current_account(..., ADMIN_ROLES)` → `place_command` → `PlaceError`면 그대로. `BUSY_ERRORS`는 503 `BUSY` + `Retry-After: 1`. `replayed`가 아니면 `wake_commands()`. `mode == "TEST"`여도 받는다(D-05e).
- 웹은 ROS를 부르지 않는다(깨우기만).

**판정:** GET의 404 코드는 설계에 이름이 없어 `UNKNOWN_REQUEST`로 둔다 — 다른 404(`UNKNOWN_TRIP` 등)와 같은 짓기.

- [ ] **Step 1: 시험 쓰기** — `_make_client`가 `create_app(pool, pool.conninfo, mode, wake, wake_commands=wake_cmd)`, `c.wake_cmd = wake_cmd`. 도움 함수 `_held(client, conn, seeded)`(주문 접수 뒤 `UPDATE trip SET status='HELD', robot_id='pode2'`, trip_id 반환), `_cmd(client, seeded, command="force_partial", key=None, **body)`(기본 본문 `{"account_id": seeded["accounts"]["admin"], ...}`).

```python
def test_admin_command_202(client, conn, seeded):
    # r.status_code == 202, r.json() == {"request_id": key, "command": "force_partial", "target": trip,
    #   "result": "SENT", "reason": "", "final_result": None}
    # client.wake_cmd.count == 1, 주문 접수 깨우기(client.wake.count)는 접수 때 1에서 그대로

def test_admin_command_replay_same_answer_wakes_once(...):
    # 같은 키 두 번 → 같은 json, wake_cmd.count == 1, admin_action 1행

@pytest.mark.parametrize("case, status, code", [
    ("no_key", 400, "BAD_REQUEST"), ("not_uuid", 400, "BAD_REQUEST"),
    ("no_trip_id", 400, "BAD_REQUEST"), ("extra_field", 400, "BAD_REQUEST"),
    ("unknown_command", 404, "UNKNOWN_COMMAND"),          # /api/admin/commands/resume_arm
    ("unknown_account", 404, "UNKNOWN_ACCOUNT"), ("user_account", 403, "NOT_ADMIN"),
    ("unknown_trip", 404, "UNKNOWN_TRIP"), ("pode_for_fault_resolved", 404, "UNKNOWN_ROBOT"),
    ("same_key_other_trip", 409, "IDEMPOTENCY_CONFLICT"),
])
def test_admin_command_errors(client, conn, seeded, case, status, code):
    # 답 코드 · code, 실패한 요청은 admin_action을 늘리지 않고 wake_cmd를 부르지 않음

def test_admin_command_in_test_mode_is_accepted(client_test_mode, conn, seeded):   # 202

def test_admin_command_busy_is_503(client, conn, seeded, monkeypatch):
    # app_mod.place_command가 LockNotAvailable을 냄 → 503 BUSY, Retry-After "1", wake_cmd 0

def test_get_admin_command(client, conn, seeded):
    # POST 뒤 GET /api/admin/commands/{key} → 200, POST 답 + "trip_status": "HELD"
    # GET 모르는 uuid → 404 UNKNOWN_REQUEST
```

- [ ] **Step 2: 실패 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_web.py -q -k admin_command` / Expected: FAIL(404 경로 없음 또는 405).
- [ ] **Step 3: 구현** — 위대로. 명세 3.1: `POST /api/admin/commands/{command}` 줄에 본문 칸(`account_id`, 대상 `trip_id` · `robot_id`, `via`, `confirm`), 답 6칸, 오류 표(설계 4.1 표 그대로), "`Idempotency-Key`(UUID)가 `request_id`", "시험 모드도 받음"; 새 줄 `GET /api/admin/commands/{request_id}`(답 + `trip_status`, 없으면 404). 8장에 `2026-12-02 | v0.5 | 3.1 관리 명령 API 본문 · 오류 · GET (로드맵 #5). contract 변경 없음` 줄(Task 4 · 6이 같은 줄에 덧붙임). 머리 버전을 v0.5로.
- [ ] **Step 4: 통과 확인** — Run: 브리지 시험 전체 / Expected: PASS.
- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/web/app.py pc/service_bridge/test/test_web.py docs/설계/인터페이스_명세.md
git commit -m "feat(service_bridge): POST · GET /api/admin/commands, 관리자 역할 확인 (로드맵 #5, IR-50 · D-05e)"
```

---

### Task 4: 브리지 → fleet 보내기 (`command_sender`, S3)

**Files:**
- Create: `pc/service_bridge/service_bridge/ros/command_sender.py`
- Modify: `pc/service_bridge/service_bridge/ros/convert.py` (요청 변환), `ros/bridge_node.py` (`__init__` `:38-48`, `_probe_db` `:127-135`, `wake_dispatch` 옆), `main.py` (`build` `:357-358`)
- Modify: `docs/설계/인터페이스_명세.md` 3.1 `command_result` 줄(`:128`), 8장 v0.5 줄에 덧붙임
- Test: Create `pc/service_bridge/test/test_command_sender.py` (`test_dispatcher_node.py`의 `ros` · `spin` · `_until` · `_bridge` 틀을 복사, `DOMAIN = 57`)

**Interfaces:**
- Consumes: Task 2의 `pending_sends` · `record_reply` · `record_unconfirmed` · `record_not_sent` · `SEND_WINDOW_SEC` · `DETAIL_*`, Task 1의 `COMMANDS`, `core.dispatch.retry_delay`(1초 ±20%), Task 3의 `create_app(..., wake_commands=)`.
- Produces:

```python
# ros/convert.py
def command_request(srv: str, request_id: str, target: str):
    # "TripCommand" → TripCommand.Request(request_id=, trip_id=target, mark_missing=[])
    # "RobotCommand" → RobotCommand.Request(request_id=, robot_id=target)

# ros/command_sender.py
TICK_SEC = 1.0; REPLY_TIMEOUT_SEC = 2.0; MAX_TRIES = 5; MAX_IN_FLIGHT = 4; DB_TIMEOUT_SEC = 0.2
class CommandSender:
    def __init__(self, node: Node, pool: ConnectionPool, contract, window_s: float = SEND_WINDOW_SEC): ...
    def start(self) -> None: ...   # 명령마다 클라이언트 하나(contract.name(command)), guard, 타이머, 첫 확인 바로
    def wake(self) -> None: ...    # 어느 스레드에서 불러도 됨

# ros/bridge_node.py
BridgeNode.__init__(self, pool, on_robots=None, on_central=None, command_window_s: float = SEND_WINDOW_SEC, **kwargs)
BridgeNode.wake_commands(self) -> None
# main.build: create_app(web_pool, dsn, node.mode, node.wake_dispatch, wake_commands=node.wake_commands)
```

- 모양은 `Dispatcher`를 따른다: 자기 `MutuallyExclusiveCallbackGroup`, 클라이언트 · guard · 타이머 모두 그 그룹, done 콜백은 `guard.trigger()`만, 상태는 `_tick` 안에서만, 예외는 잡아 경고(throttle 5 s). `_probe_db`에서 `Dispatcher.start()` 바로 뒤에 만들고 `start()`.
- 행 기록(메모리): `request_id → (item, tries, due, inherited, future, client, sent_at)`. `inherited`는 켜진 뒤 **첫 번째로 성공한** `pending_sends` 읽기에서 본 행이면 True.
- `_tick` 알고리즘(시그니처 · 시험이 다 정하지 못하는 부분):
  1. 기다리는 요청마다: `future.done()`이면 `record_reply(accepted, reason, detail)` 뒤 기록에서 뺌. 아니고 `REPLY_TIMEOUT_SEC`를 넘겼으면 `client.remove_pending_request(future)`, `future=None`, `due = now + retry_delay(0)`.
  2. `pending_sends(conn, window_s)`(짧은 트랜잭션, 커밋 뒤 호출). 목록에 없는 기록 중 기다리는 요청이 없는 것은 뺀다(⑥ 등으로 끝남).
  3. 기다리는 요청이 없는 행 마무리: `tries >= MAX_TRIES` → `record_unconfirmed(DETAIL_NO_ANSWER)`(④). `expired`면: `tries > 0` → ④, `tries == 0`이고 `inherited`가 아님 → `record_not_sent`(⑤), 그 밖(물려받음 · 기록 없음) → `record_unconfirmed(DETAIL_RESTART)`(⑦). 마무리한 행은 기록에서 뺌.
  4. 보내기: `created_at` 순으로, 기다리는 요청이 없고 `now >= due`이며 동시 요청 수 `< MAX_IN_FLIGHT`인 행. `service_is_ready()`가 거짓이면 세지 않고 건너뜀. 참이면 `tries += 1`, `call_async(command_request(...))`. 다시 보낼 때도 같은 `request_id`.
- 시간 초과는 1초 확인 주기로 재므로 5번이 15 s 창 안에 다 안 들어갈 수 있다. 그때도 `tries > 0`이라 ④ `UNCONFIRMED`로 같은 결과다(설계 4.3 "5번을 다 썼거나 창이 지나면 ④ 또는 ⑤").
- 명세 3.1 `command_result` 줄에 "fleet 거절 · 결과 모름 · 보내지 못함 세 경우는 브리지가 씀(`reason` 비고 `detail`에 까닭, 결과 모름은 `alert` `COMMAND_UNCONFIRMED`도 엶)".

- [ ] **Step 1: 시험 쓰기** — `FakeFleet`: 노드에 `TripCommand` 서버 `/fleet/force_partial`, `RobotCommand` 서버 `/fleet/fault_resolved`; `answer(i, req) -> (accepted, reason, detail)`, `delay`, `serve`; 받은 `(서비스, request_id, 대상)`을 `received`에. 행은 Task 1 `place_command`로 넣는다.

```python
def test_accepted_reply_is_recorded(spin, pool, conn, seeded):
    # FakeFleet 받음 → until (result, final_result) == ("ACCEPTED", None); received == [("force_partial", K, trip)]

def test_rejected_reply_writes_final(...):
    # answer (False, "NOT_IMPLEMENTED", "주문 쪽 미구현") → final REJECTED, result_detail NOT_IMPLEMENTED,
    # command_result 1건, 1.5 s 뒤에도 received 1건

def test_wake_sends_without_waiting_timer(...):
    # 클라이언트가 붙은 뒤 1.2 s 쉬고 place → bridge.wake_commands() → 0.5 s 안에 received

def test_silent_fleet_gets_five_tries_then_unconfirmed(...):
    # delay=3.0, _bridge(pool, command_window_s=30.0) → until final UNCONFIRMED (25 s)
    # received == [("force_partial", K, trip)] * 5, COMMAND_UNCONFIRMED 1건, 2 s 뒤 received 그대로 5

def test_no_service_is_not_counted_then_rejected(...):
    # FakeFleet(serve=False)를 켠 채, 브리지가 켜지고 1.5 s 뒤(첫 읽기가 끝난 뒤) place, command_window_s=2.0
    # → final REJECTED, 사건 detail "fleet 서비스 없음, 보내지 않음", 알림 0건

def test_inherited_row_without_service_is_unconfirmed_not_rejected(...):
    # place 먼저(브리지 켜기 전), 서버 없음, command_window_s=2.0 → final UNCONFIRMED, 알림 1건(why 브리지 재시작)

def test_restart_sweeps_old_rows_and_continues_fresh_ones(...):
    # 행 A place 뒤 created_at = now() - 20 s, 행 B 새로; FakeFleet 받음; 그 뒤 브리지 켬
    # → A: final UNCONFIRMED + 알림 1건(why "브리지 재시작"), B: result ACCEPTED, received의 request_id == [B]

def test_fault_resolved_goes_to_its_own_service(...):
    # arm_left 행 → received == [("fault_resolved", K, "arm_left")], result ACCEPTED

def test_report_command_first_stops_resending(...):
    # delay=3.0, 첫 요청이 간 뒤 apply_command(ACCEPTED) → 그 뒤 새 요청이 더 가지 않음(received 1건), final ACCEPTED
```

- [ ] **Step 2: 실패 확인** — Run: (빌드 · `FLEET_DOMAIN_ID=57 FLEET_LOCAL=1 source tools/net/net_ds.sh` 뒤) `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_command_sender.py -q` / Expected: FAIL(`wake_commands` 없음, 받은 요청 없음).
- [ ] **Step 3: 구현** — 위대로. 시작 로그 문구(`bridge_node.py:135`)에 "관리 명령 보내기"를 더한다.
- [ ] **Step 4: 통과 확인** — Run: 브리지 시험 전체(`test_bridge_node.py` · `test_dispatcher_node.py` · `test_web_loop.py` 포함) / Expected: PASS. 풀 4개를 넘기는 대기가 보이면(`PoolTimeout` 경고) 결과를 사용자에게 알린다(설계 4.3 "늘릴지는 시험으로 본다", 이 태스크에서 풀 크기는 바꾸지 않음).
- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/ros/command_sender.py pc/service_bridge/service_bridge/ros/convert.py pc/service_bridge/service_bridge/ros/bridge_node.py pc/service_bridge/service_bridge/main.py pc/service_bridge/test/test_command_sender.py docs/설계/인터페이스_명세.md
git commit -m "feat(service_bridge): 관리 명령 보내기 타이머 command_sender (같은 request_id, 2초 · 5번 · 창 15초) (로드맵 #5, IR-40 · IR-41)"
```

---

### Task 5: 주문 코어 `on_trip_command("force_partial")` (S6)

**Files:**
- Modify: `pc/fleet_core/fleet_core/common/commands.py` (상수 `:6-23` 근처, `TRIP_STATUSES` `:156` 옆)
- Modify: `pc/fleet_core/fleet_core/orders/orchestrator.py` (`_Bound` `:76-94`, `_blocked` `:145` · `ArmStationBlocked` 처리 `:266-272`, 교환 끝 상태 `:387`, `on_force_ship` 뒤 새 `on_trip_command`, `_report_final` `:562-580`)
- Test: Create `pc/fleet_core/test/test_orders_force_partial.py` (`from test_orders_fill_ship import make, filling`), Modify `pc/fleet_core/test/test_trip_command.py:6-10`, `test_report_trip_cmd.py`

**Interfaces:**
- Consumes: 기존 `manager.on_trip_command`(`manager.py:329-341`, `getattr`로 찾음, 바꾸지 않음), `_finish_fill` · `_report_final` · `_report_trip` · `_match_calls`, `ArmDropCmd(robot, isolated=False, order_id="", bound=0)`.
- Produces:

```python
# common/commands.py
FORCED_PARTIAL = "FORCED_PARTIAL"   # 강제 일부 출고 끝 사유 (D-05f-4)
TRIP_RECEIVED = "RECEIVED"          # HELD 0개 되돌림 (Q-03). TRIP_STATUSES에는 넣지 않음

# orders/orchestrator.py
_Bound.forced: bool = False          # 맨 뒤, 기본값
ARM_STATE_UNKNOWN = "state unknown"  # arm/jobs.py _block_of의 막힘 글 조각 (읽기만)
def on_trip_command(self, command, trip_id, mark_missing) -> tuple[bool, str, str]: ...
```

- `_blocked`를 `set`에서 `dict[str, str]`(스테이션 → 막힘 글)로: `ArmStationBlocked`는 `reason`이 있으면 `self._blocked[id] = reason`, 비면 `pop`. `self._work in self._blocked` 검사는 그대로.
- `on_trip_command` 규칙(설계 4.7, D-05f-1 · 2 · 5, 7장 Q7):
  - `command != "force_partial"` → `(False, FORCE_NOT_IMPLEMENTED, "주문 쪽 미구현")`.
  - 운반 건을 묶은 로봇 `r`을 찾는다(`rec.order.order_id == trip_id`). 없고 주문판에도 없으면 `(False, FORCE_UNKNOWN_ORDER, ...)`(`"NOT_FOUND"`), 주문판에만 있으면 `(False, FORCE_NOT_HELD, ...)`(`"ORDER_STATE"`).
  - **HELD(`rec.held == HOLD_ARM_FAULT`)**: `rec.held = ""`, `_holds.pop`. 담은 수(`b.placed`, ArmFault 때 진행분이 이미 더해짐) 합이 ≥ 1이면 `b.forced = True` 뒤 `_finish_fill(r)`(팔 초기화 → 출고대 → TRANSPORTING 보고). 0이면 `ArmResetCmd(r)`, `ReportTripCmd(trip_id, "", TRIP_RECEIVED, {}, {})`, `ReleaseCmd(r)`, `rec.order = None`, `rec.stage = ""`, `_match_calls()`(주문판의 그 건이 다시 대기로).
  - **담는 중 · 팔 상태 모름**(`rec.held == ""`, `rec.stage == FILLING`, `rec.asked == ASK_FILL`, `ARM_STATE_UNKNOWN in self._blocked.get(self._work, "")`): 먼저 `ArmDropCmd(r, order_id=trip_id, bound=rec.bound)`, `rec.asked = ""`, 진행분을 `b.placed`에 더하고 `b.progress = {}`(D-05f-2 `placed_total`). 합 ≥ 1이면 `b.forced = True`, 0이면 `b.aborted = True`. 둘 다 `_finish_fill(r)`(0개는 `CANCELED` + `end_reason=OPERATOR_ABORT`, 기존 길).
  - 그 밖(팔 상태가 보이는 담는 중, 담기 일시 중지, 운반 중 · 교환 중, Pode 장애 등) → `(False, FORCE_NOT_HELD, <까닭>)`.
  - 받으면 `(True, "", "")`. 응답은 곧바로, 팔 · Pode 동작을 기다리지 않는다(IR-60).
- 교환 끝 상태: `PARTIAL if b.missing or b.aborted or b.forced else SHIPPED`. `_report_final`: `end_reason = OPERATOR_ABORT if b.aborted else FORCED_PARTIAL if b.forced else ""`.

**결정 (2026-12-02 사용자):** `force_partial` 처리기는 `HELD(FLEET_RESTART)`를 받지 않는다(설계 4.7 · 7장 Q9). 다시 켜진 fleet은 그 건의 담은 수 · 로봇을 모른다(central 주문판 항목은 `OrderRecord(order_id, items)`뿐이고 HELD 표시는 central 안에만 있음, `central/board.py:41-61`). 그래서 이 계획의 처리기는 주문 코어가 아는 HELD(`ARM_FAULT`)만 받고, 모르는 건은 위 규칙대로 `NOT_FOUND` · `ORDER_STATE`로 거절한다(화면에는 "거절: ..."). 실제 처리는 로드맵 #16 "fleet 재시작 복구"에서 한다: fleet이 켜질 때(Hello 뒤) 브리지의 `list_board_trips`(`ListOpenTrips`)로 HELD(`FLEET_RESTART` · `ARM_FAULT`) 건을 읽어 다시 묶지 않고 보류로 되살린다. Q-04는 열림으로 두고 #16에서 푼다.

- [ ] **Step 1: 시험 쓰기**

```python
def test_force_partial_on_an_arm_fault_hold_ships_as_forced_partial():
    o = filling(OrderRecord("T-1", {"A": 2}))
    o.on_arm_report(ArmFillProgress("r1", {"A": 1})); o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    goal = o._robots["r1"].outbound_goal
    assert o.take_output() == [ArmResetCmd("r1"), DispatchCmd(goal, "OUTBOUND", "r1"),
                               ReportTripCmd("T-1", "r1", "TRANSPORTING", {"A": 1}, {"A": 1})]
    assert "T-1" not in o._holds and o._robots["r1"].held == ""
    o.on_dispatch_result(goal, True, "r1"); o.step("r1"); o.take_output()
    o.on_arm_report(ArmSwapResult("r1", True, True))
    assert ReportOrderCmd("T-1", "r1", "PARTIAL", {"A": 1}, {"A": 1}, "",
                          end_reason="FORCED_PARTIAL") in o.take_output()

def test_force_partial_with_everything_placed_is_still_partial():
    # {"A": 1}, 진행 {"A": 1} 뒤 ArmFault → 끝 보고 PARTIAL, missing {}, end_reason FORCED_PARTIAL

def test_force_partial_on_a_hold_with_nothing_placed_returns_to_received():
    o = filling(); o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom")); o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    out = o.take_output()
    assert out[:3] == [ArmResetCmd("r1"), ReportTripCmd("T-1", "", "RECEIVED", {}, {}), ReleaseCmd("r1")]
    assert isinstance(out[3], DispatchCmd) and out[3].station_id == "WORK"   # 다시 대기
    assert o.order_of("r1") == "" and "T-1" not in o._holds and "T-1" not in o._final
    assert not any(isinstance(c, ReportOrderCmd) for c in out)

def test_force_partial_while_filling_with_the_arm_unknown_ships_what_progress_said():
    o = filling(OrderRecord("T-1", {"A": 2})); o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.on_arm_report(ArmStationBlocked("WORK", "arm_left state unknown")); o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    goal = o._robots["r1"].outbound_goal
    assert o.take_output() == [ArmDropCmd("r1", order_id="T-1", bound=1), ArmResetCmd("r1"),
                               DispatchCmd(goal, "OUTBOUND", "r1"),
                               ReportTripCmd("T-1", "r1", "TRANSPORTING", {"A": 1}, {"A": 1})]
    o.on_arm_report(ArmFillResult("r1", True, {"A": 2}))   # 버린 목표의 늦은 결과
    assert o.take_output() == [] and o._robots["r1"].order.placed == {"A": 1}

def test_force_partial_while_filling_with_the_arm_unknown_and_nothing_placed_cancels():
    # 진행 없음 → [ArmDropCmd(...), ArmResetCmd("r1"),
    #   ReportOrderCmd("T-1", "r1", "CANCELED", {}, {"A": 1}, "nothing could be placed, missing {'A': 1}",
    #                  end_reason="OPERATOR_ABORT"), ReleaseCmd("r1")]

@pytest.mark.parametrize("block", ["", "arm_left ERROR"])
def test_force_partial_while_filling_with_the_arm_seen_is_refused(block):
    # 막힘 없음 / ERROR 막힘 → (False, "ORDER_STATE", ...), take_output() == []

def test_force_partial_on_a_transporting_order_is_refused():
    # 다 담고 출고대로 가는 중(basket FULL) → ORDER_STATE, 출력 없음

def test_force_partial_on_unknown_or_waiting_orders():
    # 주문판에 없는 "T-9" → NOT_FOUND; 주문판에만 있고 묶이지 않은 T-1 → ORDER_STATE

def test_a_second_force_partial_after_the_first_is_refused():
    # HELD 처리 받은 뒤 같은 건 다시 → (False, "ORDER_STATE", ...), 출력 없음

def test_other_trip_commands_are_not_implemented():
    # make().on_trip_command("resume_fill", "T-1", {"A": 1}) == (False, "NOT_IMPLEMENTED", "주문 쪽 미구현")
```

`test_trip_command.py:6-10`은 `hasattr(core.orchestrator, "on_trip_command")`가 참이고 `resume_fill`이 여전히 `(False, "NOT_IMPLEMENTED", "주문 쪽 미구현")`인지로 고친다. `test_report_trip_cmd.py`에 `assert TRIP_RECEIVED == "RECEIVED" and TRIP_RECEIVED not in TRIP_STATUSES`를 더하고 `:116` 주석을 "RECEIVED는 central 주문판과 fleet HELD 되돌림(Q-03)"으로.

- [ ] **Step 2: 실패 확인** — Run: `cd pc/fleet_core && python3 -m pytest -q test/test_orders_force_partial.py test/test_trip_command.py` / Expected: FAIL(`on_trip_command` 없음).
- [ ] **Step 3: 구현** — 위 Interfaces · 규칙.
- [ ] **Step 4: 통과 확인** — Run: `cd pc/fleet_core && python3 -m pytest -q`, 이어서 빌드 뒤 `FLEET_DOMAIN_ID=66 FLEET_LOCAL=1 source tools/net/net_ds.sh && cd pc/fleet_manager && python3 -m pytest -q` / Expected: PASS(fleet_core xfailed 수는 이전과 같음).
- [ ] **Step 5: 커밋**

```bash
git add pc/fleet_core/fleet_core/common/commands.py pc/fleet_core/fleet_core/orders/orchestrator.py pc/fleet_core/test/test_orders_force_partial.py pc/fleet_core/test/test_trip_command.py pc/fleet_core/test/test_report_trip_cmd.py
git commit -m "feat(fleet_core): 주문 코어 force_partial 처리기 (HELD · 팔 상태 모름 담기, FORCED_PARTIAL · 0개 되돌림) (로드맵 #5, D-05f-1 · 2 · 5)"
```

---

### Task 6: DB 트리거 · WS · 스냅샷 — 알림 사건과 보류 사유 (S9)

**Files:**
- Modify: `design/db/order_db_extra.sql:386-400` (`fn_ws_event_notify`, 위 주석), `:405-448` (`fn_notify_change`)
- Modify: `design/db/order_db.dbml:201`, `design/db/order_db.sql:367` (`ws_event.type` 설명에 `alert_raised` · `alert_resolved`)
- Modify: `pc/service_bridge/service_bridge/core/snapshot.py` (`TRIP_JSON_SQL` `:242-248`, `admin_snapshot` `:297-311`), `core/events.py` (`route` `:205-214`), `web/app.py:159-162` (`TODO(Q-07)` 지움)
- Modify: `docs/설계/인터페이스_명세.md` 3.1 `data` 표, 8장 v0.5 줄에 덧붙임
- Test: `design/db/tests/test_notify.py` (`:56-69`, `:101-105` 바꿈), `pc/service_bridge/test/test_snapshot_events.py` (`:45-46` 바꿈, `:118`), `pc/service_bridge/test/test_web.py`

**Interfaces (설계 4.10 표 그대로):**
- `alert_raised`(alert INSERT): `data = {alert_id, level, code, message, order_id, trip_id, robot_id, product_id, detail, created_at}`. `alert_id`는 JSON 수(bigint).
- `alert_resolved`(UPDATE로 `status`가 `RESOLVED`가 될 때만): `{alert_id, code, resolved_at}`. 다른 갱신에는 사건 없음.
- `trip_changed`: 기존 칸 + `hold_reason` = `CASE WHEN t.status = 'HELD' THEN (SELECT h.reason FROM status_history h WHERE h.trip_id = t.trip_id ORDER BY h.history_id DESC LIMIT 1) END`.
- `fn_ws_event_notify`의 `id`: `alert_raised` · `alert_resolved`면 `data ->> 'alert_id'`.
- `snapshot.py`: `TRIP_JSON_SQL`에 같은 `hold_reason` 식, `ALERT_JSON_SQL`(트리거와 같은 식), `ALERT_LIMIT = 100`, `def alerts(conn) -> list[dict]`(`status='OPEN'`, `ORDER BY created_at DESC, alert_id DESC LIMIT ALERT_LIMIT`), `admin_snapshot`에 `"alerts"`. `customer_snapshot`은 그대로.
- `events.route`: `alert_raised` · `alert_resolved` → `[Outgoing("admin", None, envelope(...))]`. 고객 쪽 길(`order_changed`의 고객 말)은 지금도 `hold_reason`을 싣지 않으므로 그대로 두고 시험으로 지킨다.

**판정:** 설계 4.10은 트리거 · 스냅샷 칸을 따로 적지만, 스냅샷 줄이 사건 `data`와 같은 모양이어야 한다는 기존 시험(`test_admin_snapshot_shape`)을 따라 알림도 SQL 식 하나를 양쪽에 쓴다(시각 글 모양을 맞추려고).

- [ ] **Step 1: 시험 쓰기**

```python
# design/db/tests/test_notify.py
def test_alert_insert_is_alert_raised(conn, conn_factory):
    # insert alert (level WARN, code X, source web, message m, trip_id 'T-x', detail {"k": 1})
    # NOTIFY == [{"t": "alert_raised", "id": str(aid)}] (seq 빼고)
    # ws_event data 키 집합 == {alert_id, level, code, message, order_id, trip_id, robot_id, product_id, detail, created_at}
    # data["alert_id"] == aid, data["detail"] == {"k": 1}

def test_alert_resolved_only_when_status_becomes_resolved(conn, conn_factory):
    # update detail → 사건 없음; update status RESOLVED, resolved_at now()
    # → [("alert_resolved", {"alert_id": aid, "code": "X", "resolved_at": <not None>})]

def test_close_notifies_without_seq(conn, conn_factory):   # 기존 stock_close 부분 그대로 옮김

def test_trip_changed_carries_hold_reason_only_while_held(conn, conn_factory):
    # 한 트랜잭션: trip HELD + status_history(to_status HELD, reason ARM_FAULT, actor SYSTEM) → hold_reason "ARM_FAULT"
    # 다음 트랜잭션: trip ASSIGNED + 이력(reason NULL) → hold_reason None; RECEIVED로 만든 처음 사건도 None

# pc/service_bridge/test/test_snapshot_events.py
def test_route_alert_events_admin_only():
    # route("alert_raised", 4, d, "T") == [Outgoing("admin", None, {...})], alert_resolved도 같음, customer 없음

def test_admin_snapshot_alerts_open_recent_first(conn, seeded):
    # 알림 셋, 하나 RESOLVED → snap["alerts"]의 alert_id == [셋째, 첫째](최근 순, 닫힌 것 없음)
    # 각 줄 == 그 알림의 ws_event alert_raised data

def test_admin_snapshot_trip_hold_reason(conn, seeded):
    # HELD(FLEET_RESTART) 만든 뒤 snap trip["hold_reason"] == "FLEET_RESTART" == 마지막 trip_changed data

def test_customer_snapshot_has_no_alerts_or_hold_reason(conn, seeded):
    # 알림 하나 · HELD 운반 건 있는 상태에서 set(customer_snapshot(...)) == {"orders", "stock", "limits", "notice"}
    # "hold_reason" not in json.dumps(snap)
# test_admin_snapshot_shape: set(snap)에 "alerts" 더함

# pc/service_bridge/test/test_web.py
def test_admin_gets_alert_events_customer_does_not(client, conn, seeded):
    # 관리자 WS · 고객 WS(tester) 연결, 고객 주문 하나
    # alert INSERT → 관리자 recv_until("alert_raised").data["code"]; UPDATE RESOLVED → recv_until("alert_resolved")
    # 그 운반 건 HELD(ARM_FAULT) → 관리자 trip_changed data["hold_reason"] == "ARM_FAULT"
    # 고객 drain(0.7) 안에 alert_raised · alert_resolved · trip_changed 없음, 받은 order_changed data 키 == {"order_id", "status_text"}

def test_unconfirmed_command_alert_reaches_admin_ws(client, conn, seeded):
    # Task 2 record_unconfirmed → 관리자 WS에 command_result(UNCONFIRMED)와 alert_raised(code COMMAND_UNCONFIRMED) 둘 다
    # (명령 쪽과 만나는 유일한 곳, 설계 5장. Task 2가 아직이면 이 시험만 Task 2 뒤로 미룬다)
```

- [ ] **Step 2: 실패 확인** — Run: DB 시험 명령과 `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_snapshot_events.py pc/service_bridge/test/test_web.py -q` / Expected: 새 시험 FAIL(사건 종류 `alert`, `hold_reason` 없음).
- [ ] **Step 3: 구현** — 위대로. 명세 3.1 `data` 표에 `alert_raised` · `alert_resolved` 줄, `trip_changed` 줄에 `hold_reason`(HELD일 때만, 고객 WS에는 없음), 표 아래 "관리자 스냅샷: `alerts`(열린 알림, 최근 순, `alert_raised`와 같은 모양) · 운반 건 `hold_reason`". 8장 v0.5 줄에 덧붙임.
- [ ] **Step 4: 통과 확인** — Run: DB 시험 전체, 브리지 시험 전체 / Expected: PASS.
- [ ] **Step 5: 커밋**

```bash
git add design/db/order_db_extra.sql design/db/order_db.dbml design/db/order_db.sql design/db/tests/test_notify.py pc/service_bridge/service_bridge/core/snapshot.py pc/service_bridge/service_bridge/core/events.py pc/service_bridge/service_bridge/web/app.py pc/service_bridge/test/test_snapshot_events.py pc/service_bridge/test/test_web.py docs/설계/인터페이스_명세.md
git commit -m "feat(db): 알림 사건 alert_raised · alert_resolved, trip_changed hold_reason, 관리자 스냅샷 alerts (로드맵 #5, Q-07 · L-02)"
```
커밋 본문에 "SQL 함수가 바뀌었으므로 개발 DB는 compose를 다시 띄워 새로 만들어야 반영된다"를 적는다.

---

### Task 7: 관리자 화면 — 명령 버튼 · 확인 창 · 결과 (S5 + S7)

**Files:**
- Modify: `static/common/source.js` (`makeUuid`를 `customer/state.js:115-124`에서 옮김), `static/customer/state.js` (`import { makeUuid } from "../common/source.js"; export { makeUuid };` — `:127`이 안에서도 쓰므로 다시 내보내기만으로는 안 됨)
- Modify: `static/common/live.js` (`postCommand` · `getCommand`), `static/common/demo.js` (같은 두 함수, 장면에 맡김), `static/common/demo_scenes.js` (장면 `held`)
- Modify: `static/common/words.js`, `static/admin/state.js`, `static/admin/app.js`, `static/admin/index.html`(확인 창 `<dialog>`), `static/admin/style.css`
- Test: `static/test/admin.test.js`, `static/test/words.test.js`, `static/test/demo.test.js`
- (`static/` = `pc/service_bridge/service_bridge/web/static/`. 새 파일 없음 → `setup.py` 그대로)

**Interfaces:**
- Consumes: Task 3 응답 `{request_id, command, target, result, reason, final_result}`(+ GET `trip_status`), WS `command_result`.
- Produces:

```js
// common/live.js · demo.js (Source에 더함)
async postCommand(command, body, key)   // → {status, body}; 망 오류는 {status: 0, body: null}
async getCommand(requestId)             // → {status, body}

// common/words.js
export const COMMAND_TEXT = { sending: "보내는 중…", waiting: "보내는 중…", accepted: "fleet이 받음 · 결과 기다림",
  done: "처리됨", unknown: "결과 모름 (확인 필요)" };
export const REJECT_REASON_TEXT = { ORDER_STATE: "상태가 맞지 않음", NOT_FOUND: "운반 건 없음",
  NOT_IMPLEMENTED: "처리 없음", UNKNOWN_TARGET: "대상이 아님", NOT_READY: "준비 안 됨" };
export function commandRejectText(reason)   // "" → "fleet 연결 안 됨"; 표에 있으면 "상태가 맞지 않음(ORDER_STATE)"; 없으면 reason
export function commandText(entry)          // rejected → "거절: " + commandRejectText(reason); error → "보내지 못함: <code>"; 그 밖 COMMAND_TEXT
export const COMMAND_LABEL = { force_partial: "일부 출고 강제 처리", fault_resolved: "장애 처리 완료" };
export const CONFIRM_TEXT = {
  force_partial: { lines: ["담은 것만 실은 채 출고합니다. 담은 것이 없으면 접수됨으로 되돌립니다.", "되돌릴 수 없습니다.",
                           "처리 뒤 양팔 앱을 다시 켜기 전에는 [복구]를 누르지 마세요. (L-01)"],
                   check: "팔이 멈췄고 작업 구역이 비었음을 확인했습니다" },
  fault_resolved: { lines: ["팔 장애를 처리했다고 fleet에 알립니다.", "되돌릴 수 없습니다."],
                    check: "팔 주변이 비었고 장애 원인을 치웠음을 확인했습니다" } };

// admin/state.js
export const COMMAND_WAIT_MS = 30000;
export const ARMS = ["arm_left", "arm_right", "arm_ship"];
// initialState()에 commands: {} — key(trip_id · robot_id) → {requestId, command, phase, reason}
// phase: sending · waiting · accepted · done · rejected · unknown · error
export function startCommand(s, key, command, requestId)
export function applyCommandReply(s, key, status, body)   // 202 → waiting, 그 밖 → error(reason = body.code || status)
export function applyCommandCheck(s, key, view)           // 30 s 뒤 GET: final 있으면 아래 규칙, result ACCEPTED → accepted, SENT → unknown
// applyMessage("command_result"): request_id가 같은 항목만. ACCEPTED → done, REJECTED → rejected(reason),
//   UNCONFIRMED · TIMEOUT → unknown
export function commandView(s, key, kind, status)   // kind "trip" · "robot"; → {show, enabled, label, command, text}
// show: trip은 status === "HELD", robot은 ARMS에 있고 fsm_state === "ERROR". enabled: phase가 sending · waiting이 아님.
// text: 항목이 있으면 commandText, 없으면 null (show가 false여도 text는 그대로)
```

- `app.js`: 계정은 `params.account`(데모면 1). 없으면 버튼 대신 "주소에 ?account=번호를 붙여 주세요". 운반 건 카드(HELD) · 팔 카드(ERROR)에 버튼과 결과 글. 버튼 → 확인 창을 열 때 `makeUuid(globalThis.crypto)`로 키 하나; 확인 칸을 체크해야 [보내기]가 켜짐; [보내기]를 다시 눌러도 같은 키; 창을 닫았다 열면 새 키. 보내면 `startCommand` → `postCommand(command, {account_id, trip_id | robot_id, via: "button"}, key)` → `applyCommandReply`. 202면 `COMMAND_WAIT_MS` 뒤 아직 `waiting`이면 `getCommand` → `applyCommandCheck`. 확인 창 머리 줄: `운반 건 <trip_id> · <robot_id> · <상태 말>`(팔이면 팔 이름).
- 장면 `held`(관리자만): HELD 운반 건 둘(`hold_reason` `ARM_FAULT` · `ROBOT_FAULT`), 팔 `arm_left` `ERROR` 로봇 카드. `force_partial`: ARM_FAULT 건은 202 뒤 1.5 s 간격 `trip_changed` TRANSPORTING → PARTIAL, `getCommand`는 `result ACCEPTED`; ROBOT_FAULT 건은 1 s 뒤 `command_result` `REJECTED` / `ORDER_STATE`. `fault_resolved`는 2 s 뒤 `command_result` `UNCONFIRMED`.

- [ ] **Step 1: 시험 쓰기** (`admin.test.js`; `held`는 HELD 운반 건 하나 있는 스냅샷)

```js
test("admin: 버튼은 HELD 운반 건에만", ...)            // commandView(s,"T-1","trip","HELD").show true, "FILLING" false
test("admin: 기다리는 동안 버튼 꺼짐", ...)            // startCommand → enabled false, text "보내는 중…"; 202 → 그대로 false
test("admin: command_result 반영 · 다른 번호 무시", ...) // 다른 request_id → 그대로; 같은 번호 ACCEPTED → "처리됨", enabled true
test("admin: 거절 사유 말", ...)  // REJECTED ORDER_STATE → "거절: 상태가 맞지 않음(ORDER_STATE)"; reason "" → "거절: fleet 연결 안 됨"
test("admin: UNCONFIRMED는 결과 모름", ...)             // → "결과 모름 (확인 필요)"
test("admin: 30초 확인", ...)  // applyCommandCheck {result:"ACCEPTED", final_result:null} → "fleet이 받음 · 결과 기다림";
                                // {result:"SENT", final_result:null} → "결과 모름 (확인 필요)"; {final_result:"REJECTED", reason:"NOT_FOUND"} → "거절: 운반 건 없음(NOT_FOUND)"
test("admin: 202가 아니면 보내지 못함", ...)            // 503 {code:"BUSY"} → "보내지 못함: BUSY", enabled true
test("admin: HELD를 벗어난 운반 건도 기다리던 결과 글은 남음", ...) // waiting 중 trip_changed FILLING → show false, text "보내는 중…"
test("admin: 팔 ERROR 카드에만 장애 처리 완료", ...)     // arm_left ERROR show; pode1 ERROR · arm_left IDLE show false
```
`words.test.js`에 `commandRejectText` 세 경우, `demo.test.js`에 장면 `held`의 `postCommand`가 `{status: 202, body.request_id === key}`를 주고 ROBOT_FAULT 건에 `command_result` `REJECTED`가 오는지(가짜 시계, 기존 시험 방식). `customer.test.js`의 `makeUuid` 시험은 그대로 통과해야 한다.

- [ ] **Step 2: 실패 확인** — Run: `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` / Expected: `실패:` 줄이 있음(불러오기 오류 또는 새 시험 실패).
- [ ] **Step 3: 구현** — 위대로. 상태 계산은 `state.js` 순수 함수에만 두고 `app.js`는 그리기 · 시간 · 출처 호출만.
- [ ] **Step 4: 통과 확인** — Run: 같은 명령 / Expected: `결과: 통과 N · 실패 0`. 이어서 브리지 시험 중 `test_web.py::test_static_screens_served`가 PASS.
- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/web/static
git commit -m "feat(service_bridge): 관리자 화면 [일부 출고 강제 처리] · [장애 처리 완료] 버튼 · 확인 창 · 결과 표시 (로드맵 #5, D-05b · Q3)"
```

---

### Task 8: 관리자 화면 — 알림 목록 · 보류 사유 (S10)

**Files:**
- Modify: `static/common/words.js`, `static/admin/state.js` (`initialState` · `applyMessage` · `columns` `:56-79`), `static/admin/app.js`, `static/admin/index.html:25-29` (알림 칸), `static/admin/style.css`, `static/common/demo_scenes.js` (`held` · `many`에 알림 · `hold_reason`)
- Test: `static/test/admin.test.js`, `static/test/words.test.js`

**Interfaces:**
- Consumes: Task 6 칸 모양(`alerts`, `alert_raised` · `alert_resolved`, `trip_changed.hold_reason`), Task 7 `commandView`.
- Produces:

```js
// common/words.js
export const HOLD_REASON_TEXT = { ARM_FAULT: "팔 장애", ROBOT_FAULT: "Pode 장애", FLEET_RESTART: "관제 재시작" };
export function holdReasonText(reason)   // "보류 · 팔 장애"; null · 표에 없음 → "보류"
export const ALERT_CODE_TEXT = { COMMAND_UNCONFIRMED: "관리 명령 결과 모름", NEGATIVE_STOCK: "재고 부족 출고",
  STOCK_SHIP_FAILED: "출고 재고 빼기 실패", LATE_REPORT: "늦은 보고", LATE_COMMAND_RESULT: "늦은 명령 결과",
  DISPATCH_STALLED: "운반 건 넘기기 멈춤", LOW_STOCK: "재고 부족 주문 거절" };
export function alertCodeText(code)      // 표에 없으면 code

// admin/state.js
// initialState()에 alerts: [] ; snapshot → d.alerts || []
// alert_raised → 같은 alert_id가 없을 때만 더함; alert_resolved → 그 alert_id를 뺌
export function alertItems(s)   // [{alertId, title: alertCodeText(code), text: message, tone, at: created_at}]
                                // created_at 내림차순, 같으면 alert_id 내림차순. tone: ERROR → "bad", WARN → "warn", INFO → "ok"
// columns(): 운반 건 카드에 holdText = status === "HELD" ? holdReasonText(t.hold_reason) : null
```

- `index.html` 알림 칸: `<p class="none">이번 주 없음</p>`을 `<div id="alerts"></div>`로, 비면 "열린 알림 없음". 보기만(닫기 없음). 카드 제목 옆에 `holdText`.

- [ ] **Step 1: 시험 쓰기**

```js
test("admin: 스냅샷 알림 최근 순", ...)     // alerts 셋(created_at 다름) → alertItems 순서 · title "재고 부족 출고"
test("admin: alert_raised 위에 더함 · 같은 번호 무시", ...)
test("admin: alert_resolved로 뺌", ...)
test("admin: 보류 사유 말", ...)  // HELD hold_reason ARM_FAULT → holdText "보류 · 팔 장애"; "X" · null → "보류"; FILLING → null
test("admin: 결과 모름은 카드와 알림 목록 둘 다, 거절은 카드만", ...)
  // command_result UNCONFIRMED + alert_raised COMMAND_UNCONFIRMED → commandView text "결과 모름 (확인 필요)", alertItems 1건
  // 다른 건 REJECTED만 → 카드 "거절: ...", alertItems 그대로
```
`words.test.js`에 `holdReasonText` · `alertCodeText` 기본 값.

- [ ] **Step 2: 실패 확인** — Run: `run_headless.sh` / Expected: 새 시험 실패.
- [ ] **Step 3: 구현** — 위대로. 장면 `held`의 `fault_resolved` `UNCONFIRMED`에 `alert_raised`(`COMMAND_UNCONFIRMED`)를 함께 내고, 스냅샷에 `NEGATIVE_STOCK` 알림 하나. `many`의 HELD 운반 건에 `hold_reason: "ARM_FAULT"`.
- [ ] **Step 4: 통과 확인** — Run: `run_headless.sh` / Expected: `결과: 통과 N · 실패 0`.
- [ ] **Step 5: 커밋**

```bash
git add pc/service_bridge/service_bridge/web/static
git commit -m "feat(service_bridge): 관리자 화면 열린 알림 목록(보기만) · 보류 사유 표시 (로드맵 #5, L-02 · Q5)"
```

---

### Task 9a: 문서 (PR-2)

명세 3.1은 Task 3 · 4에서 이미 고쳤다. PR-2에 들어가는 남은 것:

**Files:**
- Modify: `reports/스프린트_5회차/주문-운영-로드맵.md` — 순서 #4 · #6 → #5 → #7(3장 #5 · #7 행), B ③ 경로 `/api/admin/commands/{command}`, ⑥에 "fleet `ReportCommand` 송신은 #7(`TODO(TT-27)`), 그때까지 화면은 fleet이 받음까지", 4장 #5 행에 이 설계의 답, 7장 #7 행에 S4가 `fleet_manager_node.py`를 건드림, 8장 L-01 "강제 처리 뒤에도 생길 수 있음(확인 창 문구로만 알림)", 변경 이력. (L-02는 9b)
- Modify: `docs/superpowers/specs/2026-12-02-sprint5-operator-abort-ship-stock-design.md` 2장 — "강제 출고 계열의 재고 빼기는 #5가 이 설계의 함수를 다시 쓴다" → "#5는 `ReportTrip` 경로로 같은 함수를 지나므로 따로 부르지 않는다".
- Modify: `docs/설계/서비스_브리지_기술_조사.md` 7.2 SB-17, `docs/설계/백엔드_검토_목록.md` SB-17 줄 — "제안" → "결정(2026-12-02, Q6)": fleet `RequestCache` 256건 · 600 s + `admin_action.request_id` UNIQUE + 보내기 창 15 s, fleet 재시작 때 캐시가 사라지는 한계.
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md` 4.9 — `request_id` = `Idempotency-Key`, `payload`의 `via` · `confirm`, 브리지가 쓰는 `final_result`(③④⑤⑦), 알림 코드 `COMMAND_UNCONFIRMED`. (`ws_event.type`의 `alert_raised` · `alert_resolved`는 9b)
- Modify: `docs/설계/통신_규칙.md` IR-61 — D-05f-1 예외(팔 상태 모름일 때 로봇의 마지막 판단 없이 `force_partial`을 받음, 안전 확인 입력만)를 IR-93 절차대로 적음.
- Modify: `pc/service_bridge/README.md` — 관리 명령 경로(POST · GET, `Idempotency-Key`), 보내기 타이머(창 15 s, 같은 `request_id`), 관리자 화면 `?account=<id>`(ADMIN · DEV).
- Test: 없음.

- [ ] **Step 1: 고치기** — 위 목록. 각 문서의 변경 이력 표에 2026-12-02 줄.
- [ ] **Step 2: 확인** — Run: `grep -n "COMMAND_UNCONFIRMED\|SB-17\|/api/admin/commands" docs/설계/*.md docs/superpowers/specs/2026-11-18-order-db-design.md reports/스프린트_5회차/주문-운영-로드맵.md pc/service_bridge/README.md` / Expected: 각 파일에 새 문구가 보이고, 링크한 파일이 모두 있음.
- [ ] **Step 3: 커밋**

```bash
git add reports/스프린트_5회차/주문-운영-로드맵.md docs/superpowers/specs/2026-12-02-sprint5-operator-abort-ship-stock-design.md docs/설계/서비스_브리지_기술_조사.md docs/설계/백엔드_검토_목록.md docs/superpowers/specs/2026-11-18-order-db-design.md docs/설계/통신_규칙.md pc/service_bridge/README.md
git commit -m "docs: 관리 명령 API · 보내기 반영, SB-17 결정, IR-61 예외, 로드맵 순서 #4 · #6 → #5 → #7"
```

### Task 9b: 문서 (PR-3)

PR-2 뒤에 쌓은 PR-3에 들어가는 문서.

참고: 치움으로 ARM_FAULT 보류가 ROBOT_FAULT 보류로 바뀌어도 브리지는 같은 상태 보고라 사유를 고치지 않음 — 보류 사유 표시(PR-3)에서 다룸.

**Files:**
- Modify: `docs/설계/설계_검토_사항.md` Q-07 — 남은 것 중 alert 칸(`alert_raised` · `alert_resolved`)을 결정(2026-12-02)으로, `customer_notice` `kind`는 남김. 변경 이력 줄.
- Modify: `reports/스프린트_5회차/주문-운영-로드맵.md` — 8장 L-02 "#5로 풀림", 변경 이력.
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md` 4.9 — `ws_event.type`에 `alert_raised` · `alert_resolved`.
- Modify: `pc/service_bridge/README.md` — 알림 사건, 데모 장면 `held`.
- 기능 목록(Google 시트) 수정 요청은 아래 "끝난 뒤"에 따라 사용자에게 넘김.
- Test: 없음.

- [ ] **Step 1: 고치기** — 위 목록.
- [ ] **Step 2: 확인** — Run: `grep -n "alert_raised\|alert_resolved" docs/설계/*.md docs/superpowers/specs/2026-11-18-order-db-design.md pc/service_bridge/README.md` / Expected: 각 파일에 새 문구가 보임.
- [ ] **Step 3: 커밋**

```bash
git add docs/설계/설계_검토_사항.md reports/스프린트_5회차/주문-운영-로드맵.md docs/superpowers/specs/2026-11-18-order-db-design.md pc/service_bridge/README.md
git commit -m "docs: 알림 사건(alert_raised · alert_resolved) 반영, Q-07 alert 칸, L-02 풀림"
```

---

## 끝난 뒤 (사용자에게 넘길 것, 실행자가 하지 않음)

- 개발 DB는 Task 6의 SQL 함수 변경 때문에 compose를 다시 띄워 새로 만들어야 한다.
- 끝에서 끝 손 확인(설계 6장 "끝에서 끝"): 브리지 `mode:=NORMAL` + 따로 만든 시험 DB, `pc/central` · fleet + 가짜 로봇(`fake_central:=false`), 가짜 작업대 `arm_fail`로 HELD(`ARM_FAULT`). 관리자 화면 `/admin/?account=<admin id>`. 기대: Task 5 전에는 "거절: 처리 없음(NOT_IMPLEMENTED)", 뒤에는 HELD → 버튼 → PARTIAL(재고 빠짐) · HELD 0개 → 접수됨, 카드는 "fleet이 받음 · 결과 기다림"(30 s 뒤)까지이고 `admin_action.result=ACCEPTED` · `final_result` 비어 있음. fleet 서비스를 멈춰 두면 카드 "결과 모름 (확인 필요)" + 알림 목록 `COMMAND_UNCONFIRMED`. 가짜 시나리오 판정(`use_fake:=true scenario:=...`)은 sim에 `/bridge/hello` · `report_trip` 대역이 없어 TT-27(2026-11-26) 뒤로 원래 판정되지 않는다(2026-12-02 조사). 대역이 생기기 전에는 시나리오 대신 위 손 확인으로 본다.
- 기능 목록(Google 시트) 수정 요청: 관리자 알림 목록(SCR-08 · 10 범위)이 이번에 보기만 들어감.
- 박정욱 님께 메모: 주문 코어가 `ArmStationBlocked.reason`의 `"state unknown"` 글 조각을 읽음(`arm/jobs.py` `_block_of` 문구를 바꾸면 알려 달라). #7에서 `fleet_manager_node.py` `TODO(TT-27)`를 고칠 예정.
