# 스프린트 5 #7 개발자 강제 종료 스크립트 · fleet ReportCommand 송신 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 앱이 죽어 담는 중에 멈춘 운반 건을 개발자가 스크립트로 일부 출고 강제 처리하고, fleet이 관리 명령 결과(`ReportCommand`)를 브리지에 보내 "처리됨"까지 보이게 한다.

**Architecture:** 스크립트는 표준 라이브러리만 쓰고 브리지 관리 API(`POST` · `GET /api/admin/commands/…`, `GET /api/snapshot?view=admin`)만 부른다. fleet은 기존 보고 큐(`report_queue.py`)에 종류 `COMMAND`를 더하고, 노드는 클라이언트 하나와 답 처리 한 갈래만 더한다. 브리지 · 웹 · DB는 바꾸지 않는다.

**Tech Stack:** Python 3.12 (`urllib.request` · `json` · `uuid` · `http.server` 시험), ROS 2 Jazzy rclpy, pytest

**Spec:** `docs/superpowers/specs/2026-12-03-sprint5-abort-script-design.md` (승인 2026-12-03). 함께: `docs/superpowers/specs/2026-12-02-sprint5-admin-commands-design.md` 4.1 · 4.4 · 4.6 · 7장 Q2

## Global Constraints

- 작업 폴더 `/home/ane/dev_ws/roscamp-repo-2-pr2`, 브랜치 `feat/sprint5-admin-commands`. push하지 않는다.
- 주석 · 문서 · 커밋 메시지는 한국어. 커밋 끝줄 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 고치지 않는 파일: `pc/fleet_core/fleet_core/arm/` 아래, `sim/` 아래, `bringup/iponic_bringup/launch/pc.launch.py`, `tools/net/net_ds.sh`, `interfaces/`(contract · srv 그대로).
- 박정욱 님 파일 `pc/fleet_manager/fleet_manager/fleet_manager_node.py` · `adapters.py`는 Task 1의 협의 문서에 적은 줄만 고친다(설계 5장).
- 스크립트는 파이썬 표준 라이브러리만 import한다(`service_bridge` 패키지 · ROS · psycopg 포함 금지). `python3 <경로>`와 `python -m service_bridge.tools.abort_trip` 둘 다로 실행된다.
- 스크립트가 보내는 명령은 `force_partial` 하나, `via`는 `"script"`.
- 확인 문장(그대로): `팔이 멈추고 작업 구역이 빈 것을 눈으로 확인한 뒤에만 계속하세요. (그만두려면 Enter)`, 질문 `어느 단계에서 멈춘 것으로 추측되나요?`, 설명 `사유나 본 것을 적어 주세요 (5글자 이상): `
- `confirm.statement` 값(그대로): `팔 멈춤 · 작업 구역 빔 확인`
- 설명 규칙: `len(text.strip()) >= 5`. 빈 입력이면 보내지 않고 끝(코드 1). 모자라면 다시 묻고, 세 번 모자라면 보내지 않고 끝(코드 1).
- 종료 코드: 0 처리됨(`final_result=ACCEPTED`), 1 거절 · 보내지 않음 · 입력 오류, 2 사용법 오류, 3 결과 모름.
- 접속: `--url` → `IPONIC_WEB_URL` → `http://localhost:8000`. 계정: `--account` → `IPONIC_ADMIN_ACCOUNT`, 없으면 코드 2.
- 시간 값: POST 다시 보내기 1 s 간격 최대 5번(같은 `Idempotency-Key`), 결과 읽기 1 s 간격 최대 45 s, HTTP 한 번의 한도 3 s.
- ROS 시험 환경: `source /opt/ros/jazzy/setup.bash && source install/setup.bash && FLEET_DOMAIN_ID=<75~79> FLEET_LOCAL=1 source /home/ane/dev_ws/roscamp-repo-2/tools/net/net_ds.sh`. Python을 바꾸면 `colcon build --packages-up-to fleet_manager service_bridge`로 다시 빌드(install은 복사본).
- 브리지 DB 시험: `IPONIC_DB_DSN=service=ifp_test IFP_PG_DSN=service=ifp_test_admin ~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q -p no:cacheprovider`. 한 번에 하나만 돌린다. `~/.pgpass` · `design/db/secrets/`는 읽지 않는다. docker를 쓰지 않는다. 모든 대기에 시간 한도.

## Review Focus

1. 망이 POST 중간에 끊기거나 503이 온다 → 같은 키로만 다시 보내 두 번 실행되지 않는다 (Task 4 `test_network_error_resends_with_same_key`).
2. fleet이 결과를 만들 때 브리지가 아직 Hello를 받지 않았다(브리지 재시작 중) → 결과는 버려지지 않고 epoch 뒤에 나간다 (Task 2 `test_command_waits_for_epoch`).
3. 같은 `request_id`의 `UNCONFIRMED`를 보내는 중에 끝 상태가 들어오고, 그 뒤 `UNCONFIRMED` 답이 온다 → 끝 상태가 지워지지 않고 다음에 나간다 (Task 2 `test_final_after_unconfirmed_is_not_lost`).
4. 설명에 공백만, 4글자, 한글 5글자를 넣는다 → 공백만 · 4글자는 다시 묻고, 한글 5글자는 통과 (Task 4 `test_note_length_rule`).
5. 브리지 웹이 꺼져 있거나 목록이 비었다 → 아무것도 보내지 않고 사람 말로 알리며 코드 1 (Task 4 `test_snapshot_unreachable_sends_nothing`, `test_no_candidates`).

---

### Task 1: 박정욱 님 협의 문서 (사람용 · AI용)

**Files:**
- Create: `reports/스프린트_5회차/협의_fleet_ReportCommand_송신_2026-12-03_사람용.md`
- Create: `reports/스프린트_5회차/협의_fleet_ReportCommand_송신_2026-12-03_AI용.md`

**Interfaces:**
- Produces: Task 3이 고칠 줄의 목록(이 문서에 적은 것만 고침).

- [ ] **Step 1: 두 문서를 쓴다.** 형식은 같은 폴더의 `검토의견_fleet_주행관제_2026-12-02_사람용.md` · `_AI용.md`를 따른다. 서문에 브랜치(`feat/sprint5-admin-commands`, PR-2에 #7 포함, `dev` 병합 전 확인 요청)와 설계 문서 경로. 내용:
  - 왜: `TODO(TT-27)`를 채움(#5 설계 Q2, IR-60). 화면 · 스크립트가 "처리됨"을 알게 됨.
  - 바꾸는 곳(설계 4.4): `_report_clients`에 `COMMAND` 클라이언트, `_REQUEST[COMMAND]`, `_report_answered`의 `COMMAND` 갈래, `report_command()`의 `TODO`를 `self._reports.add_command(...)`로(`deque` · 로그 유지), `adapters.report_command_request` 함수 하나. 줄 수 10 안팎.
  - 큐 규칙: `ReportTrip`과 같음(Hello 뒤, 포기 없이 다시, 동시 한도에는 세지 않음과 그 까닭), 빈 `request_id`는 보내지 않음.
  - 시험: Task 2 · 3의 시험 이름. 되돌리는 법: 이 커밋 하나를 되돌리면 `deque`만 남는 지금 동작.
  - AI용에는 파일:줄과 함수 이름, 시험 명령을 그대로 적는다. 사람용은 표와 짧은 문장.
- [ ] **Step 2: 줄 번호를 대조한다.** `grep -n "TODO(TT-27)\|_report_clients = {\|^_REQUEST = {\|def _report_answered" pc/fleet_manager/fleet_manager/fleet_manager_node.py`의 줄과 문서의 줄이 같은지.
- [ ] **Step 3: Commit** `docs(reports): fleet ReportCommand 송신 협의 문서 (로드맵 #7, 박정욱 님)`

### Task 2: 보고 큐 `COMMAND` 종류

**Files:**
- Modify: `pc/fleet_manager/fleet_manager/report_queue.py`
- Test: `pc/fleet_manager/test/test_report_queue.py`

**Interfaces:**
- Produces:
  - `COMMAND = "command"` (모듈 상수, `HELLO` · `TRIP` · `ORDER` 옆)
  - `@dataclass(frozen=True) class CommandReport: request_id: str; command: str; target: str; result: str; reason: str; detail: str; stamp: float`
  - `ReportQueue.add_command(report: CommandReport) -> None` — 칸 키 `(COMMAND, report.request_id)`. 빈 `request_id`면 아무것도 하지 않음.
  - `due()`가 내는 `Send(key, COMMAND, payload=CommandReport)`. payload는 넣은 객체 그대로(번호 · stamp를 새로 만들지 않음).
  - `answer(key, now, accepted)`: `COMMAND`의 `accepted=False` · `None`은 실패(다시 보냄), `True`면 칸 처리 끝. 돌려주는 값 `None`.

- [ ] **Step 1: 실패하는 시험을 쓴다** (`ready_queue()` · `new_queue()` 틀을 그대로 씀. `READY`에 `COMMAND: True` 더함)

```python
def cmd(rid="r-1", result="ACCEPTED"):
    return CommandReport(rid, "force_partial", "T-1", result, "", "", 12.5)

def test_command_waits_for_epoch():
    q = new_queue(); q.add_command(cmd())
    [h] = q.due(0.0, READY); assert h.kind == HELLO
    q.answer(h.key, 0.0, True, 7)
    [s] = q.due(0.1, READY)
    assert s.kind == COMMAND and s.payload == cmd()

def test_command_is_resent_after_false_or_no_answer_and_dropped_after_true():
    # false(브리지 DB 오류) → 1 s 뒤 다시, 같은 payload. None도 같음. true → 더 내지 않음

def test_final_after_unconfirmed_is_not_lost():
    # UNCONFIRMED 보내는 중 → ACCEPTED add → UNCONFIRMED 답 true → 다음 due가 ACCEPTED를 냄 → 그 답 true → 빈 큐

def test_waiting_unconfirmed_is_replaced_by_final():
    # 둘 다 보내기 전이면 ACCEPTED만 한 번 나감

def test_command_is_not_counted_in_the_in_flight_limit():
    # max_in_flight=1, ReportTrip 하나가 답을 기다리는 중에도 COMMAND는 나가고, COMMAND가 기다리는 중에도 다른 운반 건 ReportTrip 하나는 나감

def test_command_does_not_bump_report_n():
    # COMMAND 뒤에 보낸 ReportTrip의 n == 1

def test_empty_request_id_is_not_queued():
    # q.add_command(cmd(rid="")) 뒤 due는 hello 뒤에도 COMMAND를 내지 않음
```

- [ ] **Step 2: 실패 확인** — `cd pc/fleet_manager && python3 -m pytest test/test_report_queue.py -q -p no:cacheprovider` / Expected: `ImportError: cannot import name 'COMMAND'`.
- [ ] **Step 3: 구현.** `due()`의 `in_flight` 계산과 상한 검사는 `kind in (TRIP, ORDER)`일 때만. `_payload(COMMAND, cmd, now)`는 `cmd`를 그대로 돌려줌. 모듈 머리말 docstring의 흐름에 `ReportCommand` 한 줄을 더함.
- [ ] **Step 4: 통과 확인** — 같은 명령 / Expected: 기존 24개 + 새 7개 모두 PASS.
- [ ] **Step 5: Commit** `feat(fleet_manager): 보고 큐에 관리 명령 결과(ReportCommand) 종류를 더함 (로드맵 #7)`

### Task 3: fleet 노드 · adapters 연결

**Files:**
- Modify: `pc/fleet_manager/fleet_manager/adapters.py` (import 줄 `fleet_interfaces.srv`, `report_trip_accepted` 아래에 함수 하나)
- Modify: `pc/fleet_manager/fleet_manager/fleet_manager_node.py` (`report_queue` import, `_REQUEST`, `_report_clients`, `_report_answered`, `report_command`)
- Test: `pc/fleet_manager/test/test_report_flush.py`, `pc/fleet_manager/test/test_order_report_adapters.py`

**Interfaces:**
- Consumes: Task 2의 `COMMAND`, `CommandReport`, `ReportQueue.add_command`.
- Produces: `adapters.report_command_request(report: CommandReport) -> ReportCommand.Request` — 칸 `request_id · command · target · result · reason · detail`, `stamp=to_time(report.stamp)`. `adapters.report_command_accepted(response) -> bool`.
- 노드: `report_command(request_id, command, target, result, reason="", detail="")`는 지금처럼 `deque`에 넣고 로그를 남긴 뒤 `self._reports.add_command(CommandReport(..., stamp=self._now()))`.

- [ ] **Step 1: 실패하는 시험을 쓴다**
  - `test_order_report_adapters.py`: `test_report_command_request_fields` — `CommandReport("r-1","force_partial","T-1","ACCEPTED","","2 placed",12.5)` → 요청 칸이 같고 `stamp.sec == 12`, `stamp.nanosec == 500_000_000`.
  - `test_report_flush.py`: `report_node()`의 `_report_clients`에 `COMMAND: _ReportClient()`를 더하고 `command_reports=deque()`를 넣는다.
    - `test_command_result_goes_to_the_bridge_after_hello`: `FleetManagerNode.report_command(node, "r-1", "force_partial", "T-1", "ACCEPTED")` → hello 전 COMMAND 0건 → `hello(node)` 뒤 `_flush_reports` → `[req] = node._report_clients[COMMAND].requests`, `(req.request_id, req.result) == ("r-1", "ACCEPTED")`.
    - `test_command_result_is_sent_again_after_a_false_answer`: 답 `ReportCommand.Response(accepted=False)` → `node.now = 1.1` → 다시 한 번 나감(같은 `request_id`).
    - `test_command_result_without_request_id_is_kept_locally_only`: `request_id=""` → `command_reports`에는 있고 COMMAND 요청은 0건.
- [ ] **Step 2: 실패 확인** — `cd pc/fleet_manager && python3 -m pytest test/test_report_flush.py test/test_order_report_adapters.py -q -p no:cacheprovider` (ROS 환경) / Expected: FAIL(`AttributeError: report_command_request` 등).
- [ ] **Step 3: 구현.** Task 1 문서에 적은 줄만. `_report_answered`는 `send.kind == COMMAND`면 `accepted = adapters.report_command_accepted(response)`, `reason = ""`로 가르고, `ORDER` 전용 처리(`NOT_READY` 로그, `refused` 사건)는 건너뛴다. `TODO(TT-27)` 줄은 지운다.
- [ ] **Step 4: 다시 빌드하고 통과 확인** — `colcon build --packages-up-to fleet_manager` 뒤 같은 명령 PASS, 이어서 `python3 -m pytest -q -p no:cacheprovider` (fleet_manager 전체) / Expected: 313 + 새 4개 PASS(`test_node_admin.py` 포함).
- [ ] **Step 5: Commit** `feat(fleet_manager): 관리 명령 결과를 브리지에 ReportCommand로 보냄, TODO(TT-27) (로드맵 #7)`

### Task 4: 스크립트 `abort_trip.py`

**Files:**
- Create: `pc/service_bridge/service_bridge/tools/abort_trip.py`
- Create: `pc/service_bridge/test/test_abort_trip.py`
- Modify: `pc/service_bridge/README.md` (도구 표에 한 줄, "관리 명령 (로드맵 #5)" 절에 `### 개발자 강제 종료 스크립트 (로드맵 #7)` 소절)

**Interfaces:**
- Produces (모두 `abort_trip.py`, 시험이 직접 부름):
  - `STAGES: tuple[tuple[str, str], ...]` = 설계 4.3 표 순서 그대로: `("CAPTURE","인식(캡처 · 물체 찾기)")`, `("PLAN","접근 계획(IK · 경로)")`, `("FINE","미세조정")`, `("EXECUTE","집기 실행(접근 · 하강 · 집기)")`, `("TO_BASKET","바구니로 이동")`, `("PLACE","바구니에 놓기")`, `("RETURN","복귀(놓은 뒤 · 실패 뒤)")`, `("UNKNOWN","모름")`
  - `ARMS = ("arm_left", "arm_right")`, `FAULT_WORDS = {"NONE":"정상","ERROR":"오류","COMM_LOST":"통신 끊김","OUT_OF_SERVICE":"운행 제외","RECOVERING":"복구 중"}`
  - `@dataclass class Candidate: trip_id: str; status: str; pode: str; arm: str; arm_fault: str; placed: int; ordered: int` (`arm` · `arm_fault`는 모르면 `""`)
  - `http_json(method: str, url: str, body: dict | None = None, headers: dict | None = None, timeout: float = 3.0) -> tuple[int, dict | None]` — 망 오류 · 시간 초과는 `(0, None)`, HTTP 오류는 `(status, 본문 JSON 또는 None)`.
  - `candidates(snapshot: dict) -> list[Candidate]` — `trips` 중 상태 `FILLING` · `HELD`이거나 팔 줄 `trip_id`와 이어진 것. 팔은 `robots`에서 `robot_id in ARMS`이고 `trip_id`가 같은 줄. 담음 · 주문 수는 `items`의 `qty_placed` · `qty_ordered` 합.
  - `valid_note(text: str) -> bool` — `len(text.strip()) >= 5`.
  - `ask_confirm(c: Candidate, input_fn, out) -> dict | None` — 설계 4.2 예시 그대로의 화면, 돌려주는 값은 `confirm` dict(`method="interactive"`, `stage`, `note`(strip한 값), `arm`, `statement`) 또는 그만둠 `None`.
  - `send(base: str, account: int, trip_id: str, confirm: dict, key: str, sleep=time.sleep) -> tuple[int, dict | None]` — 202 · 4xx면 바로, 0 · 503이면 같은 `key`로 1 s 간격 최대 5번.
  - `wait_result(base: str, request_id: str, limit_s: float = 45.0, step_s: float = 1.0, sleep=time.sleep, clock=time.monotonic) -> tuple[int, str]` — (종료 코드, 보여 줄 한 줄).
  - `main(argv: list[str] | None = None, input_fn=input, out=sys.stdout, sleep=time.sleep, clock=time.monotonic) -> int`. 인자: `--url`, `--account`, `--trip`, `--stage`, `--note`, `--status REQUEST_ID`, `--wait`(초, 기본 45).
  - 줄 메시지(그대로): 결과 모름일 때 `다시 확인: python3 <스크립트 경로> --status <request_id>` 를 덧붙임. 팔이 정상일 때 `앱이 살아 있으면 앱의 개발자 강제 종료를 쓰세요. fleet이 거절할 수 있습니다.`, 팔을 모를 때(담는 중) `팔을 알 수 없습니다(fleet 상태가 브리지에 오지 않을 수 있음). 현장의 두 팔을 모두 확인하세요.`
  - 비대화식: `--trip`와 `--stage`가 함께 있으면 묻지 않는다. 이때 `--note`가 `valid_note`를 지나야 하고(아니면 코드 1, POST 없음), `confirm.method="flag"`. `--stage`는 대소문자 상관없이 `STAGES`의 값.

- [ ] **Step 1: 실패하는 시험을 쓴다.** 가짜 웹은 `http.server.ThreadingHTTPServer`를 `127.0.0.1:0`에 띄우는 fixture(`fake_web`). 스냅샷 · POST 답 · GET 답을 시험마다 정하고, 받은 요청(경로 · 헤더 · 본문)을 적는다. `sleep`은 아무것도 안 하는 함수, `clock`은 부를 때마다 1 s씩 느는 가짜.
  - `test_candidates_join_arm_and_trip` — FILLING 건이 `arm_left`(`COMM_LOST`)와 이어지고, HELD 건은 `arm=""`, `RECEIVED` 건은 빠짐. 담음 2 / 주문 5.
  - `test_empty_input_sends_nothing` — 고르기 뒤 단계 질문에 `""` → 코드 1, POST 0건.
  - `test_note_length_rule` — 설명 `"    "`, `"IK실패"`(4글자) 뒤 `"계획 실패함"`(5글자) → POST 1건, `confirm.note == "계획 실패함"`. 세 번 모두 모자라면 코드 1, POST 0건.
  - `test_confirm_fields_and_via` — POST 경로 `/api/admin/commands/force_partial`, 헤더 `Idempotency-Key`가 UUID, 본문 `via == "script"`, `confirm == {"method":"interactive","stage":"PLAN","note":…,"arm":"arm_left","statement":"팔 멈춤 · 작업 구역 빔 확인"}`.
  - `test_network_error_resends_with_same_key` — 처음 두 번 503, 세 번째 202 → POST 3건, 키 셋이 모두 같음.
  - `test_4xx_is_not_resent` — 404 `UNKNOWN_TRIP` → POST 1건, 코드 1, 출력에 `UNKNOWN_TRIP`.
  - `test_wait_stops_on_final_result` — GET이 `result="SENT"` 두 번 뒤 `final_result="ACCEPTED"`, `trip_status="PARTIAL"` → 코드 0, 출력에 `PARTIAL`.
  - `test_wait_limit_gives_unknown_and_status_hint` — `--wait 3`, GET이 늘 `result="ACCEPTED"`, `final_result=""` → 코드 3, 출력에 `--status`.
  - `test_rejected_and_unconfirmed_codes` — `REJECTED` → 1, `UNCONFIRMED` → 3.
  - `test_trip_not_in_list_sends_nothing` — `--trip T-없음` → 코드 1, POST 0건.
  - `test_flag_mode` — `--trip … --stage plan --note "계획 실패함"` → 입력 함수가 불리지 않고 `confirm.method == "flag"`. `--note "짧음"` → 코드 1, POST 0건.
  - `test_unknown_arm_warning_still_sends` — 팔과 이어지지 않은 FILLING → 출력에 경고 문장, POST 1건, `confirm.arm == ""`.
  - `test_status_mode_only_gets` — `--status <uuid>` → POST 0건, GET 1건 이상.
  - `test_snapshot_unreachable_sends_nothing` — 웹 없음(닫힌 포트) → 코드 1, 출력에 주소.
  - `test_no_candidates` — 후보 0건 → 코드 1, 안내 한 줄.
  - `test_account_missing_is_usage_error` — `--account` · 환경 변수 없음 → 코드 2.
  - `test_runs_without_service_bridge_imports` — `subprocess.run([sys.executable, "-I", <파일 경로>, "--help"], timeout=10)`가 코드 0(`-I`로 패키지 경로 없이).
- [ ] **Step 2: 실패 확인** — `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_abort_trip.py -q -p no:cacheprovider` / Expected: `ModuleNotFoundError` 또는 import 실패.
- [ ] **Step 3: 구현.** 위 Interfaces대로. 화면 글은 설계 4.2 예시 그대로. 목록이 하나면 번호를 묻되 기본값 1을 보여 준다.
- [ ] **Step 4: 통과 확인** — 같은 명령 / Expected: 새 시험 모두 PASS. 이어서 브리지 전체(Global Constraints 명령) / Expected: 327 + 새 시험 PASS.
- [ ] **Step 5: README.** 도구 표에 `| 개발자 강제 종료 (로드맵 #7) | python3 pc/service_bridge/service_bridge/tools/abort_trip.py --account <관리자 계정> [--url http://<브리지 PC>:8000] |`. 소절에: 실행 위치별 주소 예(브리지 PC는 기본값, fleet PC는 `--url`), 단계 표(설계 4.3), 종료 코드, 확인은 스크립트에만 있다는 한계, 기록 보는 SQL(설계 4.3).
- [ ] **Step 6: Commit** `feat(service_bridge): 개발자 강제 종료 스크립트 abort_trip (로드맵 #7, D-05f · D-05f-3)`

### Task 5: 문서와 끝까지 확인

**Files:**
- Modify: `reports/스프린트_5회차/주문-운영-로드맵.md` (버전 줄 v1.14, 3장 #7 행 상태, 4장 #7 행의 답, B 흐름표 ⑥ 칸의 "fleet 송신은 #7" 문구, 변경 이력 v1.14)
- Modify: `docs/설계/통신_규칙.md` (IR-40 표에 `ReportCommand`는 `ReportTrip` 값을 따른다는 줄, 변경 이력)
- Modify: `pc/service_bridge/README.md` "관리 명령 (로드맵 #5)" 절의 "#7(`TODO(TT-27)`)이라 … `ACCEPTED`까지만 보인다" 문장을 지금 동작으로
- Modify: `pc/fleet_manager/fleet_manager/report_queue.py`의 `TODO(Q-09)` 주석에 ReportCommand도 같다고 한 마디(동작 변경 없음)

- [ ] **Step 1: 문서를 고친다.** 4장 #7 답: 안전 확인 = 단계 고르기(8개) + 사유 5글자 이상(2026-12-03 사용자 결정, 설계 6장 1번), 접속 정보 = `--url` · `IPONIC_WEB_URL` · `--account` · `IPONIC_ADMIN_ACCOUNT`. 단계 목록은 신초희 님 확인 대기라고 적는다.
- [ ] **Step 2: 전체 시험** — fleet_core · fleet_manager · central · 브리지 · DB · 화면(`bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh`) / Expected: 모두 통과(기준: fleet_core 1910 · 7 xfail, fleet_manager 313 + Task 3, central 30, 브리지 327 + Task 4, DB 127, 화면 91/0).
- [ ] **Step 3: 가짜 시나리오** — `tools/sim/run_scenarios.sh -d 81 <결과 폴더>` / Expected: 11/11 PASS(대역이 `ReportCommand`에 답함).
- [ ] **Step 4: 끝까지 확인(손 절차, 설계 7장).** 가짜 로봇 + 브리지(`mode:=TEST`, 시험 DB `service=ifp_test`)를 띄우고 주문 하나를 넣는다. 담는 중에 `fake_workcell` 프로세스를 멈추고(PID로 `kill`), fleet이 팔 상태 모름으로 막을 때까지 기다린 뒤(시간 한도 60 s) 스크립트를 비대화식으로 실행한다. 기대: 코드 0, `admin_action.final_result = 'ACCEPTED'`, 운반 건 `PARTIAL`(담은 것 ≥ 1) 또는 `CANCELLED`(0개). 띄우기가 이 환경에서 안 되면 하지 않고, 절차와 막힌 까닭을 보고서에 적어 사용자가 손으로 하게 한다.
- [ ] **Step 5: Commit** `docs: 로드맵 v1.14 · 통신 규칙 · README에 #7 반영 (ReportCommand 송신, 강제 종료 스크립트)`
