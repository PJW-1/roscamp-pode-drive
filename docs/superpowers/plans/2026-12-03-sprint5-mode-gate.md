# 로드맵 #10 모드 게이트 (주문·운영 관제 담당 몫) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 시험 모드 동기화(D-14 · D-19 (1))에서 주문·운영 관제 담당 몫을 끝낸다. 몫은 브리지 대역의 모드 선택, central의 모드 대기 표시 · 주석 정리, TEST 동기화 확인 기록, IR-72 · IR-73 등 문서 정리다.

**Architecture:** 새 노드나 인터페이스는 만들지 않는다. 가짜 `/system/mode` 발행기는 이미 있는 DB 없는 브리지 대역(`board_trips_stub`)으로 하고, `--mode`로 TEST · NORMAL을 고르게 한다. central은 모드를 비교 · 거절하지 않고(IR-73), 기다리는 동안 무엇이 없는지 로그에 적는다.

**Tech Stack:** ROS 2 Jazzy(rclpy), pytest, colcon.

**Spec:** 별도 설계 문서는 없다. 결정 원본은 다음과 같다.
- [로드맵](../../../reports/스프린트_5회차/주문-운영-로드맵.md) D 절 D-14 · D-15 · D-19 (1), 구현 가이드 3장 #10 행, 6장 "DB 없는 브리지 대역", 7장 #10 행
- [설계 검토 사항](../../설계/설계_검토_사항.md) Q-24 결정

아래 "설계 판단"은 이 계획에서 정한 것이다. 2026-12-03 사용자가 모두 확정했다.

## 설계 판단 (2026-12-03 사용자 확정)

1. **가짜 `/system/mode` 발행기 = `board_trips_stub`.** `sim/`(팀원 파일)에 새 발행기를 두지 않는다. 대역은 이미 TEST를 LATCHED로 한 번 내고 있다(PR-1). `--mode TEST|NORMAL`(기본 TEST)만 더한다. NORMAL은 #11(6회차) 시험 "정상 모드에서 `NOT_TEST_MODE`"를 브리지 · DB 없이 하려고 둔다. 기본값이 그대로라 `tools/sim/run_scenarios.sh`는 바뀌지 않는다.
2. **모드 대기 칸은 새로 만들지 않는다.** central은 이미 `/system/mode`를 받기 전 `CONNECTING`에 머물고, 이 상태가 `/central/state` → 관리자 화면 `work_state.central`로 보인다. 로그만 바꾼다. 5초마다 남기는 "브리지를 찾는 중 (…)" 괄호 안에 빠진 것(목록 서비스 · system mode)만 적는다. fleet의 모드 대기 · 표시는 6회차 팀원 몫이다(7장).
3. **팔 `ROBOT_MODE_MISMATCH`는 할 일 없음.** PR #28(`b3ce4fd`)에서 양팔 작업대 막기와 사건이 이미 들어왔다(`arm/jobs.py` `on_arm_mode_blocked` · `_block_of`).
4. **출고 팔(`arm_ship`) 모드가 다를 때 (Q-24 ③에서 "#10 설계에서 정한다"고 남긴 것):** 지금 코드는 출고대를 막지 않는다. `_update_stations`가 담기(`FILL`) 작업대만 본다. 5회차에는 그대로 두고, 다음 주 "시험 모드 장애 입력" 협의(출고 암 담당 포함)에 질문으로 넣는다. 고칠 곳이 `arm/jobs.py`(팀원 파일)이기 때문이다.
5. **브랜치:** `feat/sprint5-run-mode`(#9)에서 딴 `feat/sprint5-mode-gate`이고, 작업 폴더는 `/home/ane/dev_ws/roscamp-repo-2-mode-gate`다. 구현 가이드 3장의 선행이 9이고, 같은 문서 줄(IR-70 옆, 개발 규칙 138행)을 #9가 고쳤기 때문이다. #9가 `dev`에 병합되면 `dev`를 병합한다(rebase 아님).

## Global Constraints

- 문서와 로그 문구는 한국어로 쓴다. 기존 로그 머리 "브리지를 찾는 중 ("는 그대로 둔다.
- 인터페이스(contract · `.msg` · `.srv`)를 바꾸지 않는다.
- 팀원 파일은 고치지 않는다: `pc/fleet_core/fleet_core/arm/`, `manager.py`, `common/commands.py`, `fleet_manager_node.py`, `adapters.py`, `mode_sync.py`, `pc.launch.py`, `sim/`.
- 대역의 기본 동작(TEST 발행, `--run-mode RUN`)을 바꾸지 않는다.
- 커밋 꼬리: `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. 문서를 건드린 커밋은 pre-commit 훅 절차(decision-scout · spec-reviewer → `--mark`)를 따른다.
- `tools/net/net_ds.sh`의 로컬 변경은 커밋하지 않는다. docker는 돌리지 않는다.
- 빌드: `colcon build --packages-up-to central service_bridge fleet_manager`(install은 복사본이라 Python을 고친 뒤 다시 빌드).
- 브리지 시험: `IPONIC_DB_DSN=service=ifp_test IFP_PG_DSN=service=ifp_test_admin ~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q`. 한 번에 하나만 돌린다.

## Review Focus

1. `--mode`를 주지 않은 대역은 지금처럼 TEST를 낸다. `run_scenarios.sh` 11개 시나리오의 기대가 그대로다.
2. 대역이 늦게 뜬 구독자(central · fleet이 나중에 켜짐)에게도 모드가 닿는다. LATCHED QoS를 그대로 쓴다.
3. 잘못된 `--mode` 값(`STOP`, 소문자 `test`)은 argparse가 거절하고 노드를 띄우지 않는다.
4. central 대기 로그는 목록 서비스만 없을 때, 모드만 없을 때, 둘 다 없을 때 각각 빠진 것만 적는다.
5. central 단계 판단(`ready_to_sync`)은 바뀌지 않는다. 로그 문구만 바뀐다.

---

### Task 1: 브리지 대역 `--mode`

**Files:**
- Modify: `pc/service_bridge/service_bridge/tools/board_trips_stub.py` (머리 주석 1 ~ 9행, `BoardTripsStub.__init__` 69 ~ 102행, `main`)
- Test: `pc/service_bridge/test/test_board_trips_stub.py`

**Interfaces:**
- Produces: `BoardTripsStub(trips, run_mode="RUN", mode="TEST", **kwargs)`. `mode`는 `SystemMode.MODE_TEST` · `MODE_NORMAL` 값 그대로 발행한다. CLI는 `--mode {TEST,NORMAL}`(기본 `TEST`)이다. 켤 때 로그의 "mode TEST 발행"이 "mode {mode} 발행"이 된다.

- [ ] **Step 1: 실패하는 시험을 쓴다.** 기존 `stub_env` · `run_mode_env` 모양(도메인 고정)을 따른다.
  - `test_stub_publishes_given_mode`: `BoardTripsStub([], mode="NORMAL")`을 띄운다. contract `system_mode` QoS로 늦게 구독해도 받은 `msg.mode == "NORMAL"`이다.
  - `test_stub_default_mode_is_test`: 인자 없이 띄우면 `msg.mode == "TEST"`이다.
  - `test_stub_cli_rejects_unknown_mode`: `main(["x", "--mode", "STOP"])`과 `"test"`는 `SystemExit`(코드 2)이다. 기존 `test_stub_cli_rejects_stop`과 같은 방식으로 쓴다.
- [ ] **Step 2: 실패를 확인한다.** `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_board_trips_stub.py -q`를 돌린다. 새 시험 3개가 실패해야 한다.
- [ ] **Step 3: 구현한다.** Interfaces대로 한다. 머리 주석의 "하는 일: /system/mode(TEST) 한 번 발행"은 "/system/mode 한 번 발행(기본 TEST, --mode NORMAL)"으로 바꾼다. 주의 문구 "/system/mode를 TEST로 덮어쓴다"는 "--mode 값으로 덮어쓴다"로 바꾼다.
- [ ] **Step 4: 통과를 확인한다.** 같은 명령으로 대역 시험 전체를 통과시킨 뒤, Global Constraints의 브리지 시험 전체를 돌린다.
- [ ] **Step 5: 커밋한다.** 메시지: `feat(bridge): 브리지 대역 --mode TEST|NORMAL (로드맵 #10, D-14 ② 가짜 발행기)`

### Task 2: central 모드 대기 로그 · `TODO(Q-24)` 정리

**Files:**
- Modify: `pc/central/central/lifecycle.py` (모듈 함수 하나 추가)
- Modify: `pc/central/central/central_node.py:134-150` (`_on_system_mode` 주석, `_sync_step` 대기 로그)
- Test: `pc/central/test/test_lifecycle.py`

**Interfaces:**
- Produces: `lifecycle.waiting_note(service_ready: bool, mode_seen: bool) -> str`
  - (False, False) → `"목록 서비스 · system mode 대기"`
  - (False, True) → `"목록 서비스 대기"`
  - (True, False) → `"system mode 대기"`
  - (True, True) → `""`

- [ ] **Step 1: 실패하는 시험을 쓴다.** `test_lifecycle.py`에 `test_waiting_note_names_what_is_missing`을 쓰고, 위 네 경우를 단언한다.
- [ ] **Step 2: 실패를 확인한다.** `python3 -m pytest pc/central/test/test_lifecycle.py -q`가 `ImportError`나 실패를 내야 한다.
- [ ] **Step 3: 구현한다.**
  - `_sync_step`의 로그를 `f"브리지를 찾는 중 ({waiting_note(ready, self._mode_seen)})"`로 바꾼다. `ready`는 그 차례에 이미 읽은 `self._list_client.service_is_ready()` 값이다.
  - `_on_system_mode`의 `TODO(Q-24)` 줄은 다음 주석으로 바꾼다: `# IR-73 (Q-24 ①): 모드 원본은 브리지. central은 받기만 하고(받기 전에는 CONNECTING) 비교 · 거절하지 않는다`
  - `grep -rn "TODO(Q-24)" pc` 결과가 비어야 한다.
- [ ] **Step 4: 통과를 확인한다.** `python3 -m pytest pc/central/test -q`를 돌린다. 이어서 빌드한 뒤 `ros2 run central central`을 브리지 없이 6초 띄운다(`timeout 8`, 비어 있는 도메인). 로그에 `브리지를 찾는 중 (목록 서비스 · system mode 대기)`가 한 줄 이상 나와야 한다.
- [ ] **Step 5: 커밋한다.** 메시지: `feat(central): 모드 대기 로그에 빠진 것을 적고 TODO(Q-24)를 IR-73 주석으로 (로드맵 #10)`

### Task 3: TEST · NORMAL 동기화 확인 (D-19 (1), 기록만)

코드는 바꾸지 않는다. 컨트롤러가 직접 돌리고, 결과를 Task 4 문서에 적는다.

- [ ] **Step 1:** 빌드한 뒤 비어 있는 도메인(예: 87)에서 다음을 띄운다.
  - `timeout 120 python3 -m service_bridge.tools.board_trips_stub --mode TEST`
  - `timeout 120 ros2 launch iponic_bringup pc.launch.py use_fake:=true scenario:=basic_orders`
  - 환경: `FLEET_DOMAIN_ID=87 FLEET_LOCAL=1 source tools/net/net_ds.sh`와 `source install/setup.bash`
- [ ] **Step 2:** 30초 뒤 다음을 읽는다. 모든 Pode와 `arm_left` · `arm_right` · `arm_ship`의 `mode`가 `TEST`면 통과다.
  - `timeout 10 ros2 topic echo --once /fleet/robots`
  - `timeout 10 ros2 topic echo --once /arm_left/state`(`arm_right`, `arm_ship`도 같게)
  - 어떤 로봇이 `UNKNOWN`이나 빈 값이면 실패다. 기록하고 멈춘다. 팀원 쪽 문제일 수 있으니 고치지 않는다.
- [ ] **Step 3:** 둘을 모두 끈 뒤(PID로 `kill`, `pgrep -f` 대기 금지), `--mode NORMAL`로 Step 1 · 2를 다시 한다. 모두 `NORMAL`이어야 한다.
- [ ] **Step 4:** 결과(날짜, 도메인, 로봇별 모드, 커밋)를 원장에 적는다. 남은 프로세스가 없는지 `bash ~/.claude/hooks/bg-check.sh --print`로 본다.

### Task 4: 문서

**Files (각 문서 변경 이력에 2026-12-03 한 줄):**
- `docs/설계/통신_규칙.md` → v1.10
  - IR-72: "가짜 발행기는 `board_trips_stub`(`--mode TEST|NORMAL`, 기본 TEST)"를 더한다. "`MODE_MISMATCH` 거절 늘 켬"의 가짜 로봇 쪽(`mode_gate` 기본 true, 가짜 Pode)은 6회차 팀원 몫(로드맵 7장 #10)이고, 그 전까지 가짜 로봇은 모드 전 목표를 거절하지 않는다고 적는다.
  - IR-73: "팔 작업대 막기는 로드맵 #10"을 "PR #28에서 구현(양팔). 출고 팔은 처리 없음, 설계 판단 4"로 바꾼다. "fleet의 모드 대기는 로드맵 #10"은 "로드맵 #10 팀원 몫(6회차)"으로 바꾼다. central은 대기 중 빠진 것을 로그에 적는다고 덧붙인다.
- `docs/설계/인터페이스_명세.md` 5장 운영 모드 줄(623행) → v0.7. IR-73과 같은 상태로 맞춘다. contract 변경은 없다.
- `docs/설계/설계_검토_사항.md` Q-24 "고칠 곳 · 구현"(236행) → v1.10
  - 다음 셋에 "구현됨" 표시를 한다: central 주석 · 대기 로그(#10), 양팔 작업대 막기(PR #28), 가짜 발행기 = `board_trips_stub`.
  - 남은 것은 `pode_fsm` · 가짜 로봇 IR-72 거절과 fleet 모드 대기(6회차)다.
  - 결정 ③의 출고 팔 문장 끝에 "5회차는 처리 없음, 다음 주 장애 입력 협의 질문"을 붙인다.
- `docs/설계/백엔드_검토_목록.md` → v0.16
  - 103행의 "브리지 · central은 모드가 다르면 로그만 남긴다"를 Q-24 결정 문구로 바꾼다.
  - 272행 Q-24 행 상태에 "#10 주문·운영 관제 몫 구현됨(2026-12-03), 팀원 몫 6회차"를 넣는다.
- `docs/개발_규칙.md` 138행, `pc/service_bridge/README.md` 26행, `docs/1차_연동_실행_안내.html` 344행: 대역 명령에 `[--mode TEST|NORMAL]`을 넣고, "TEST를 냄(기본)"을 한 마디 적는다.
- `reports/스프린트_5회차/주문-운영-로드맵.md` → v1.16
  - 3장 #10 행에 상태 "주문·운영 관제 몫 구현됨"을 적는다.
  - 3장에 진행 줄 한 줄을 더한다.
  - 7장 #10 행의 5회차 칸에 "구현됨"과 PR #28로 들어온 것을 적는다.
  - D-19 (1)에 Task 3 결과를 적는다.
  - 6장의 "#10 설계에서 정합니다"를 "대역으로 정함(2026-12-03)"으로 바꾼다.
  - #16을 차주로 미룬다(2026-12-03 사용자 결정). 까닭은 셋이다: 정할 것이 많고 대부분 박정욱 님 답이 필요함, #15와 겹치는 결정이 많음, 이번 주는 L-05 해결 전 절차로 피할 수 있음. 차주에 #15와 같이 "개발 요청" 형식의 문서 하나로 묶는다. 다 쓴 `협의_fleet_재시작복구_2026-12-03`(사람용 · AI용)은 보내지 않고, 그 문서의 재료로 쓴다.
    - 3장 진행 순서 줄(510행)을 "#9 마무리 → #10 → #12 → #13 → #14"로 바꾸고 #16은 "차주, #15와 함께"로 적는다.
    - 3장 #16 행(504행)의 선행 칸을 "차주 개발 요청(#15와 함께)"으로 바꾼다.
    - 3장 #16 줄(515행)을 위 결정과 까닭으로 바꾼다.
    - 7장 #16 행(609행)에 "차주로 미룸(2026-12-03)"을 적는다.
    - 8장 L-05의 "풀림: #16"을 "풀림: #16(차주)"로 바꾸고, 시연 중 fleet만 따로 다시 켜지 않는다는 줄을 해결 전 절차에 더한다.
  - 5회차 범위를 핵심만으로 줄인다(2026-12-03 사용자 결정, 까닭: 시험 모드 개발이 6회차로 감).
    - 핵심 기준: 주문 → 담기 → 출고가 끝까지 돎, 운영자가 서비스 시작 · 정지와 팔 장애 보류 끝내기를 화면에서 함, 재고 · 주문 기록이 틀어지지 않거나 틀어질 곳을 한계로 적음.
    - 5회차: #9 마무리, #10, PR-3(#5-2 알림 목록 · 보류 사유), #12 설계 확정만, #14는 구현한 것에 맞추는 개정과 drawio만, 마무리 시험(병합한 `dev`에서 `tools/sim/run_scenarios.sh` 11개).
    - 6회차: #11, #12 구현, #13, #14 나머지(W-nn 주석 등), #15, #16.
    - 3장 진행 순서 줄(510행)과 조건부 줄(517행 "#11 · #12 · #13: 남은 시간에 따라")을 위 결정으로 바꾼다. 3장 #12 · #13 행에 "6회차(#12는 설계 확정만 5회차)"를 적는다.
    - 3장에 "6회차로 넘기는 것" 목록 한 곳을 만든다(#11 · #12 구현 · #13 · #14 나머지 · #15 · #16, 각 한 줄 까닭).
    - 8장 한계 목록에 더한다: 마감(#12)은 6회차라 5회차에는 재고 마감을 쓰지 않음, 출고 팔 모드 불일치 때 출고대를 막지 않음(설계 판단 4).
- `메모_시험모드_장애입력_협의_초안_2026-12-03.md`(메인 작업 폴더, 커밋하지 않음): 출고 암 질문에 "모드가 다를 때 출고대 막기"를 더한다.

- [ ] **Step 1:** 위 문서를 고친다. `grep -rn "팔 작업대 막기는 로드맵 #10\|팔 작업대 배차 막기는 .*#10" docs` 결과가 비어야 한다.
- [ ] **Step 2:** 스테이지한 뒤 리뷰어 · decision-scout · spec-reviewer(명세 · 통신 규칙을 건드림)를 돌린다. 지적을 반영하고 `bash /home/ane/dev_ws/roscamp-repo-2/.claude/hooks/precommit-review.sh --mark` 뒤 커밋한다.
- [ ] **Step 3: 커밋한다.** 메시지: `docs: 로드맵 #10 모드 게이트 주문·운영 관제 몫 반영 (IR-72 · IR-73 v1.10, Q-24, 명세 v0.7, 로드맵 v1.16 · #16 차주로)`

## 이번에 하지 않는 것 (6회차, 팀원)

- fleet 모드 대기 · 표시(`mode_sync.py`): 지금은 모드를 받기 전에도 배정한다.
- 가짜 로봇 `MODE_MISMATCH` 거절 늘 켬(`fake_workcell_node.py` `mode_gate` 기본 true, 가짜 Pode)과 `pode_fsm` IR-72 거절
- 출고 팔 모드가 다를 때의 출고대 처리(설계 판단 4)
