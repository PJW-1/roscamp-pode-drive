# PR-1 보완: DB 없는 브리지 대역 · 강제 출고(팔 고장 보류) · 로봇 치움 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 기존 가짜 시나리오 11개(`real_*` 제외)가 모두 통과한 상태로 PR-1(로드맵 #4 · #6)을 `dev`에 올린다.

**Architecture:** 2026-12-02 확인: 임시 대역(`/bridge/hello` · `/bridge/report_trip`에 늘 받음으로 답함)을 띄우면 11개 중 8개 통과. 실패 3개 중 `arm_fault`는 주문 코어 `on_force_ship`이 `NOT_IMPLEMENTED`라서, `auto_isolation` · `operator_recovery`는 운영자가 Pode를 들어낼 때(`confirm_clear`) 불리는 `on_robot_removed`가 비어 있어 팔 고장 보류 건이 대기로 돌아가지 않아서다. 그래서 (1) 로드맵 구현 가이드 6장 결정대로 `board_trips_stub.py`를 DB 없는 브리지 대역으로 키우고, (2) 주문 코어 두 입력을 의사코드 v2.4 규칙 그대로 채운다.

**Tech Stack:** Python 3.12, ROS 2 Jazzy(rclpy), pytest.

**Spec:** 별도 설계 문서 없음. 근거 문서가 곧 사양이다:
- 대역: `reports/스프린트_5회차/주문-운영-로드맵.md` 구현 가이드 6장 "DB 없는 브리지 대역 (권장, 주문·운영 관제 담당이 #4 첫 커밋으로 구현)"
- 주문 코어: `pc/fleet_core/fleet_core/orders/pseudocode.md` 5장 "로봇 치움 `on_robot_removed`" · "강제 출고 `on_force_ship`" (설계 v2.4)
- 결정: 로드맵 D-20(Pode 장애 보류도 받는 `force_ship`은 #15. 이 계획은 v2.4대로 `ROBOT_FAULT`를 거절), D1 PR 묶음(로드맵 3장 "PR 묶음")

## Global Constraints

- 문서 · 주석 · 커밋 메시지는 한국어. 커밋 끝: `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. 브랜치 `feat/sprint5-order-manage`. 푸시 · PR 하지 않음.
- 인터페이스(`interfaces/`, `contract.yaml`, `.msg/.srv`)는 바꾸지 않는다.
- 팀원 파일은 고치지 않는다: `pc/fleet_core/fleet_core/arm/`, `pc/fleet_manager/fleet_manager/fleet_manager_node.py`, `bringup/iponic_bringup/launch/pc.launch.py`, `sim/`. 대역은 시나리오 실행 옆에 따로 띄운다(launch를 고치지 않음).
- `on_force_ship`은 팔 고장 보류(`ARM_FAULT`)만 받는다. `ROBOT_FAULT` 보류는 `FORCE_ROBOT_FAULT`로 거절(v2.4). 주문 코어 입력 이름 · 시그니처는 바꾸지 않는다(`manager.py`와 맞물림).
- `on_robot_isolated` · `on_robot_reinstated`는 이 계획 밖(#15).
- 비밀번호 파일(`~/.pgpass`, `design/db/secrets/`)을 열지 않는다. docker 명령 금지. `tools/net/net_ds.sh` 로컬 변경 커밋 금지.
- 브리지 `pytest`는 다른 작업 폴더(`/home/ane/dev_ws/roscamp-repo-2-pr2`)의 브리지 시험과 동시에 돌리지 않는다(`sb_tmpl` 공유). 이 계획의 대역 시험은 DB를 쓰지 않게 만든다(Task 1).
- 시험: fleet 코어 `cd pc/fleet_core && python3 -m pytest -q`. ROS 시험은 `colcon build --packages-up-to fleet_manager fake_robots iponic_bringup service_bridge` 뒤 `source install/setup.bash` + `FLEET_DOMAIN_ID=<n> FLEET_LOCAL=1 source tools/net/net_ds.sh`.

## Review Focus

1. **대역이 진짜 브리지와 같은 도메인에 뜸:** 진짜 브리지의 epoch · 보고를 가로채면 안 된다. 머리 주의 문구에 "진짜 브리지와 같은 도메인 금지"를 남기고, 대역은 시작 로그에 "브리지 대역(DB 없음)"을 찍는다. 시험: Task 1 `test_stub_logs_that_it_is_a_stand_in`.
2. **fleet이 다시 켜져 `Hello`가 다시 옴:** 같은 `boot_id`면 같은 epoch, 새 `boot_id`면 하나 큰 epoch(진짜 브리지와 같은 뜻). 시험: Task 1 `test_hello_same_boot_same_epoch_new_boot_next_epoch`.
3. **강제 출고가 담는 중 팔 답을 기다리는 동안 옴**(`asked`가 있음): v2.4는 held인 로봇만 받으므로 ArmFault 뒤라 `asked`가 비어 있다. held가 아니면 `NOT_HELD`. 시험: Task 2 `test_force_ship_refuses_a_robot_that_is_not_held`.
4. **치움 뒤 같은 주문에 늦은 팔 결과:** `ArmDropCmd`로 버린 작업의 결과는 무시돼야 한다(기존 `ArmLost` · `ArmLate` 길). 시험: Task 2 `test_removed_robot_late_fill_result_is_ignored`.
5. **강제 출고가 두 번 옴:** 두 번째는 보류 목록에 없으므로 `NOT_HELD`, 출력 없음. 시험: Task 2 `test_second_force_ship_is_refused`.

---

### Task 1: DB 없는 브리지 대역 (`board_trips_stub.py`)

**Files:**
- Modify: `pc/service_bridge/service_bridge/tools/board_trips_stub.py`
- Modify (필요하면): `pc/service_bridge/service_bridge/core/board_trips.py` → `BoardTrip`을 `psycopg`를 부르지 않는 곳으로(예: `core/types.py`) 옮기고 기존 import는 그대로 되게. `ros/convert.py`가 `psycopg`를 부르면 대역은 `convert`를 쓰지 않고 `OpenTrip`을 직접 만든다.
- Modify: `pc/service_bridge/README.md` (대역 줄), `docs/개발_규칙.md:132-138` (대역 설명 한 줄)
- Test: Create `pc/service_bridge/test/test_board_trips_stub.py` — **DB를 쓰지 않는다.** `conftest.py`가 모듈을 읽을 때 `IFP_PG_DSN`이 없으면 끝내므로, 이 시험은 `IFP_PG_DSN`이 있는 환경에서 돌리되 DB 틀 fixture(`pool` · `conn` · `seeded`)를 쓰지 않는다.

**Interfaces:**
- Produces: `python -m service_bridge.tools.board_trips_stub [--trips FILE.json]` 하나로 `/system/mode`(TEST) 발행, `/bridge/list_board_trips`, `/bridge/hello`, `/bridge/report_trip`, `/bridge/report_command`(contract 이름은 `contract.name(...)`로 찾음)에 답한다.
- `Hello`: `accepted=True`, epoch는 메모리. 처음 `boot_id` → 1, 같은 `boot_id` → 같은 값, 새 `boot_id` → 하나 큼.
- `ReportTrip`: `accepted=True`, `result="APPLIED"`. 받은 보고를 한 줄 로그(`trip_id status reason placed missing`).
- `ReportCommand`: `accepted=True`(응답 칸은 srv 그대로).

- [ ] **Step 1: 시험 쓰기** — rclpy 노드에서 대역 노드를 같은 프로세스에 띄우고 클라이언트로 부른다(`pc/service_bridge/test/test_dispatcher_node.py`의 `ros` · `spin` 틀을 따라 하고 `DOMAIN`은 비어 있는 번호).
  - `test_hello_same_boot_same_epoch_new_boot_next_epoch`: ("fleet","b1") → 1, ("fleet","b1") → 1, ("fleet","b2") → 2, 모두 accepted.
  - `test_report_trip_is_always_applied`: 아무 trip_id · 상태 → `(accepted, result) == (True, "APPLIED")`.
  - `test_report_command_is_accepted`.
  - `test_list_board_trips_still_answers`: `--trips` 파일 두 건 → 두 건, 없으면 빈 목록(기존 동작).
  - `test_stub_logs_that_it_is_a_stand_in`: 시작 로그에 "브리지 대역(DB 없음)".
  - `test_stub_does_not_import_psycopg`: `subprocess.run([sys.executable, "-c", "import sys; import service_bridge.tools.board_trips_stub; assert 'psycopg' not in sys.modules"])` 종료 코드 0.
- [ ] **Step 2: 실패 확인** — Run: `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_board_trips_stub.py -q` (ROS 환경 · `IFP_PG_DSN` 있음) / Expected: 새 시험 FAIL.
- [ ] **Step 3: 구현** — 위 Interfaces. 머리 주석을 새 용도로: "브리지 없이 central · fleet · 가짜 시나리오를 돌릴 때 쓰는 DB 없는 대역. 진짜 브리지와 같은 도메인에서 띄우지 말 것(epoch · 보고를 가로챔)". venv 없이(시스템 `python3`) 돌아야 한다.
- [ ] **Step 4: 통과 확인** — 같은 명령 PASS, 그리고 `python3 -c "import service_bridge.tools.board_trips_stub"`(시스템 Python, `source install/setup.bash` 뒤)가 오류 없음. `pc/central/test`도 PASS(`board_trips_stub`과 같은 방식 시험).
- [ ] **Step 5: 커밋** — `feat(service_bridge): board_trips_stub을 DB 없는 브리지 대역으로 (Hello · ReportTrip · ReportCommand, 로드맵 6장 · L-04)`

---

### Task 2: 주문 코어 `on_force_ship`(팔 고장 보류) · `on_robot_removed`

**Files:**
- Modify: `pc/fleet_core/fleet_core/orders/orchestrator.py` (`on_force_ship` · `on_robot_removed` 몸통, 머리 주석 "2차 범위" 문장에서 두 함수를 뺌)
- Modify: `pc/fleet_core/fleet_core/orders/pseudocode.md` 13 ~ 16줄(1차 · 2차 범위 설명, "`force_ship` 항목이 contract에 없다"는 옛 문장 → contract 0.9부터 `TripCommand`로 있음, 이번에 팔 고장 보류만 구현, Pode 장애 보류는 #15 D-20). 5장 규칙은 바꾸지 않는다.
- Test: Create `pc/fleet_core/test/test_orders_force_ship_removed.py` (`from test_orders_fill_ship import make, filling` 등 기존 틀)

**Interfaces:**
- Consumes: 기존 `_finish_fill(robot)`, `_report_final`, `_match_calls`, 보류 목록 `self._holds`(주문 id → (로봇, 사유)), `rec.held` · `rec.asked` · `rec.stage` · `rec.bound` · `rec.isolated`, `ArmDropCmd(robot, isolated, order_id, bound)`, `ArmResetCmd`, `EventOut`, `ReportOrderCmd(..., hold_reason=)`.
- Produces: `on_force_ship(order_id) -> tuple[bool, str]`, `on_robot_removed(robot) -> None` — 규칙은 `pseudocode.md` 5장 그대로:
  - `on_force_ship`: 보류 목록에 없으면 주문판이나 로봇에 있으면 `FORCE_NOT_HELD`, 없으면 `FORCE_UNKNOWN_ORDER`. 사유 `ROBOT_FAULT` → `FORCE_ROBOT_FAULT`. 로봇 격리 · held 아님 · 그 주문이 로봇에 없음 · stage가 `FILLING` · `SWAPPING`이 아님 → `FORCE_NOT_HELD`. 받으면 보류 목록에서 빼고 held를 지운 뒤 `FILLING`이면 4단계 마무리(`_finish_fill`: 담은 것 있으면 출고, 없으면 CANCELED 뒤 놓음), `SWAPPING`이면 `ArmResetCmd(robot)`(다음 `step`에서 교환 다시). `(True, "")`.
  - `on_robot_removed`: 의사코드 5장 1 ~ 4번 그대로(격리 표시 지움, `asked`면 `ArmDropCmd(robot, False, 주문 id, bound)` · asked 비움, 담은 것 있으면 HELD(`ROBOT_FAULT`, "robot cleared") 보고 · 주문 비움, 없으면 `EventOut(INFO, ORDER_REQUEUED, ...)` · 주문 놓음, held · stage · outbound 기록 지우고 호출 다시 맞춤, basket 그대로).
  - 끝 보고 PARTIAL의 `end_reason`은 비운다(강제 출고 사유 `FORCED_SHIP`은 브리지 사유 표에 있으나 ReportOrder 끝 사유로 싣는 일은 이 계획 밖 — 지금 길 그대로).

- [ ] **Step 1: 시험 쓰기** (값은 의사코드 그대로)
  - `test_force_ship_on_an_arm_fault_hold_while_filling_ships_what_was_placed`: `{"A": 2}`, 진행 `{"A": 1}` 뒤 `ArmFault(fill)` → `on_force_ship("T-1") == (True, "")`, 출력에 `ArmResetCmd` · OUTBOUND `DispatchCmd` · `ReportTripCmd(TRANSPORTING)`; 교환 뒤 `ReportOrderCmd(..., "PARTIAL", {"A": 1}, {"A": 1}, ...)`.
  - `test_force_ship_with_nothing_placed_cancels_and_releases`: 진행 없음 → CANCELED 보고("nothing could be placed, ...") · `ReleaseCmd`.
  - `test_force_ship_on_a_swap_hold_resets_the_arm_and_swaps_again`: 교환 중 `ArmFault(swap)` → `[ArmResetCmd]`, 다음 `step`에서 `ArmSwapCmd`.
  - `test_force_ship_refuses_robot_fault_hold`: `on_robot_removed`로 만든 `ROBOT_FAULT` 보류 → `(False, "NOT_READY")`.
  - `test_force_ship_refuses_a_robot_that_is_not_held` · `test_second_force_ship_is_refused` · `test_force_ship_unknown_order`(→ `NOT_FOUND`) · 주문판에만 있는 주문(→ `ORDER_STATE`).
  - `test_removed_robot_with_placed_items_reports_robot_fault_hold`: 담는 중(`asked` 있음) 치움 → `ArmDropCmd("r1", False, "T-1", bound)`, HELD 보고 `hold_reason="ROBOT_FAULT"`, detail "robot cleared", 주문은 다시 배정되지 않음.
  - `test_removed_robot_with_nothing_placed_requeues_the_order`: → `EventOut(INFO, ORDER_REQUEUED, ...)`, 주문이 대기로 돌아가 새 WORK 호출이 열림.
  - `test_removed_held_robot_clears_the_hold`: 팔 고장 보류 뒤 치움 → held 지움, 담은 것 따라 위 두 경우.
  - `test_removed_robot_late_fill_result_is_ignored`: 치움 뒤 그 묶음의 `ArmFillResult` → 출력 없음, 다른 로봇에 다시 묶인 같은 주문의 담은 수 그대로.
- [ ] **Step 2: 실패 확인** — `cd pc/fleet_core && python3 -m pytest -q test/test_orders_force_ship_removed.py` / Expected: FAIL.
- [ ] **Step 3: 구현** — 위 규칙. 기존 시험 중 `on_force_ship`이 `NOT_IMPLEMENTED`임을 확인하던 것이 있으면 새 규칙으로 고친다(`grep -rn "NOT_IMPLEMENTED\|on_force_ship\|on_robot_removed" pc/fleet_core/test pc/fleet_manager/test`).
- [ ] **Step 4: 통과 확인** — fleet 코어 전체 PASS(xfailed 수가 줄었으면 그 xfail이 이 구현을 기다리던 것인지 확인하고 표시를 지움), 빌드 뒤 `pc/fleet_manager` PASS.
- [ ] **Step 5: 커밋** — `feat(fleet_core): 주문 코어 강제 출고(팔 고장 보류)와 로봇 치움 (의사코드 v2.4, PR-1 시나리오)`

---

### Task 3: 시나리오 11개 확인과 문서

**Files:**
- Create: `tools/sim/run_scenarios.sh` — 시나리오마다 대역 + `ros2 launch iponic_bringup pc.launch.py use_fake:=true scenario:=<이름> result_dir:=<dir>`를 띄우고 판정 줄(`scenario PASS|FAIL ...`)을 모아 찍는다. 인자: 결과 폴더, 시작 도메인 번호, 동시 실행 수(기본 3), 시나리오 이름들(없으면 `sim/fake_robots/scenarios/*.yaml` 중 `real_*` 뺀 전부). 실행마다 `timeout`(launch 420 s, 대역 450 s), 끝나면 대역 프로세스 그룹을 끔. (위치가 이미 다른 도구 폴더 규칙이 있으면 그것을 따름: `ls tools/`)
- Modify: `reports/스프린트_5회차/주문-운영-로드맵.md` — 8장 L-04를 "해결(2026-12-02, PR-1): DB 없는 대역 + `tools/sim/run_scenarios.sh`로 11개 통과"로, 3장 #5 행의 `FLEET_RESTART` 문구를 D2(#16)에 맞춤, 3장 "PR 묶음"의 PR-1 줄에 `on_robot_removed` 포함, 변경 이력 v1.11.
- Modify: `pc/service_bridge/README.md` 또는 `docs/개발_규칙.md` — 가짜 시나리오 돌리는 법 한 줄(`tools/sim/run_scenarios.sh`).
- Test: 스크립트 실행 자체.

- [ ] **Step 1:** 빌드(Global Constraints) 뒤 `tools/sim/run_scenarios.sh <결과 폴더> 81 3` 실행(세션 scratchpad 아래 결과 폴더).
- [ ] **Step 2: 확인** — Expected: 11줄 모두 `scenario PASS`. 실패가 있으면 그 시나리오의 `launch.log` · `result/events.csv`로 원인을 적고 멈춘다(DONE_WITH_CONCERNS). 시나리오 기대값(`sim/` yaml)은 고치지 않는다.
- [ ] **Step 3:** 문서 고치기(위).
- [ ] **Step 4: 커밋** — `test(sim): 가짜 시나리오 11개를 브리지 대역과 함께 돌리는 스크립트, L-04 해결 (PR-1)`. 실행 결과 11줄을 커밋 본문에 붙인다.
