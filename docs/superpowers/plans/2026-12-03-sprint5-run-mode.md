# 스프린트 5 #9 서비스 시작 · 정지 (`run_mode` RUN · PAUSE) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 관리자가 [작업 시작] · [서비스 정지]로 `run_mode`를 `RUN` ↔ `PAUSE`로 바꾸고, 그 값이 DB에 남아 central · 브리지가 다시 켜져도 돌아오며, 정지 중에는 주문을 받지 않고 고객 화면에 "운영 준비 중입니다."를 띄운다.

**Architecture:** central은 `PAUSE`로 켜지고 `/central/set_run_mode` 서버를 연다. 목록과 작업 모드를 둘 다 받아야 `RUNNING`이 된다((가-2)). 값의 원본은 DB 한 줄짜리 표 `run_state`이고, 브리지의 `RunModeSender`가 DB 값과 central이 받은 값을 1초마다 맞춘다(목표 값, `request_id` 없음). 웹은 전용 API `POST /api/admin/run_mode`로 DB만 쓰고 보내기를 깨운다. 작업은 두 묶음이다. Task 1 ~ 4는 지금(`dev` `0fe72a9` 위), Task 6 ~ 11은 PR-2 병합 뒤이고, 그 사이에 관문 Task 5가 있다.

**Tech Stack:** ROS 2 Jazzy rclpy, Python 3.12, psycopg 3 · psycopg_pool, FastAPI, PostgreSQL 16(DBML), 화면은 바닐라 JS(headless chromium 시험), bash

**Spec:** `docs/superpowers/specs/2026-12-03-sprint5-run-mode-design.md` (커밋 `1547eb0`, 6장 모두 2026-12-03 사용자 결정. 이하 "설계"). 실행자는 계획과 설계를 함께 읽는다. 어긋나면 설계가 원본이고, 이 계획의 "판정"은 설계가 정하지 않은 곳에 대한 결정이다. 로드맵: `reports/스프린트_5회차/주문-운영-로드맵.md` #9 (D-10 ~ D-12, D-10a, D-11 · D-11a)

## 사전 조사 내용

아래 항목은 설계 6장에서 모두 정했다(2026-12-03 사용자 결정: 1 (가-2), 2 (A) `run_state`, 3 (나) 전용 API, 4 마감 관련은 #12, 5 설계자 제안 수용, 6 정지 중 주문은 받지 않고 안내 문구. 그래서 "정지 중에도 주문 접수는 받습니다"는 6번 결정으로 바뀌었다).

### 확인 사항

결정 기록과 지금 코드를 대조한 결과입니다(2026-12-03, 읽기만 함).

#### 먼저 알 것
- **#9가 고칠 파일이 PR-2와 많이 겹칩니다.** `web/app.py`, `main.py`, `bridge_node.py`, 관리자 화면이 겹칩니다.
  - central 쪽(`SetRunMode` 서버, `test_central_restart.sh` S5)은 사용자 파일이라 겹치지 않습니다. 이 부분은 따로 먼저 시작할 수 있습니다.
- **로컬 `dev` 기록이 오래됐었습니다.** 조사 때 로컬 `dev`는 `3ab5834`(PR #28 병합 전)였습니다. 브랜치를 따기 전에 `git fetch`로 최신을 받습니다. (2026-12-03 사용자가 `dev`를 pull함)

#### 결정 뒤에 생긴 어긋남
1. **문서끼리 다릅니다.** 주문 DB 설계 4.9는 "작업 모드 현재 값은 DB에 두지 않는다"고 적었는데, D-11은 DB에 둡니다. `SetRunMode.srv` 주석과 명세 사이에도 `STOP` 허용 여부가 다릅니다.
2. **관리 명령 API(PR-2)와 맞지 않습니다.** PR-2의 API는 fleet에 보내는 명령 흐름입니다. `SetRunMode`는 central에 보내고 결과 보고(`ReportCommand`)도 없습니다. PR-2 설계가 이 판단에 단 근거 번호(F-15)도 잘못 달렸습니다.

#### 사용자가 정할 것 (중요한 순서)
1. **central이 켜질 때 처음 모드를 받는 길.** 문서의 권장안은 (가)입니다.
   - (가) central은 `PAUSE`로 켜지고, 브리지가 RUNNING을 볼 때마다 `SetRunMode`를 다시 보냅니다. 인터페이스를 바꾸지 않습니다.
   - (나) `ListOpenTrips` 답에 칸을 더합니다. contract가 바뀝니다.
2. **`run_mode`를 DB 어디에 둘지.** 문서에 권장안이 없습니다.
   - 새 표 한 줄
   - `app_setting`을 넓힘
   - 표를 바꾸지 않고, `admin_action`의 마지막 정지 · 재개 기록으로 읽음
3. **[작업 시작 · 정지] 버튼을 PR-2 관리 명령 API에 넣을지, 전용 API를 따로 둘지.**
4. **5회차 끝 날짜 · 시연일.** #12(마감)를 이번 회차에 할지가 정해지면, #9의 마감 관련 부분(마감 중 [작업 시작]을 막을지 등)의 범위도 정해집니다.

#### 확인만 하면 되는 것 (이미 결정됨)
- `STOP`은 보내지 않고 central은 거절합니다.
- 정지 중에도 주문 접수는 받습니다. (→ 2026-12-03 설계 6장 6번 결정으로 바뀜: 정지 중에는 받지 않음)
- seed와 시험 틀은 `RUN`이고, S5 시험을 더합니다.

#### 제안하는 순서
1. 지금: #9의 central 쪽(서버 · S5)만 먼저 시작합니다. 겹치는 파일이 없습니다.
2. PR-2 뒤: #9의 브리지 · 웹 · DB 쪽을 합니다.

## Global Constraints

- 작업 폴더 `/home/ane/dev_ws/roscamp-repo-2-run-mode`, 브랜치 `feat/sprint5-run-mode`(`dev` `0fe72a9`에서 땀). push · PR · 브랜치 생성은 하지 않는다. `dev`를 합칠 때는 `git merge origin/dev`(rebase 아님).
- 주석 · 문서 · 커밋 메시지는 한국어. 커밋 머리는 `feat(central): … (로드맵 #9)` 꼴, 끝줄 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 커밋 전 검토 훅: `docs/설계/*` · `docs/superpowers/*` · `interfaces/*` · `design/db/*.dbml` 등을 고친 태스크는 바로 커밋하지 않고 **스테이징 → (컨트롤러가 커밋 전 검토) → 커밋**으로 끝낸다. 사용자 파일(`pc/central/`, `pc/service_bridge/`, `tools/net/test_central_restart.sh`)의 코드만 고친 태스크는 바로 커밋한다.
- 고치지 않는 파일: `sim/` 아래, `pc/fleet_core/fleet_core/arm/` 아래, `pc/fleet_manager/fleet_manager/fleet_manager_node.py` · `adapters.py`, `bringup/iponic_bringup/launch/pc.launch.py`, `tools/net/net_ds.sh`, `contract.yaml`. 팀원 영역에서 고치는 것은 `interfaces/fleet_interfaces/srv/SetRunMode.srv` 주석과 `pc/fleet_manager/test/test_report_not_ready_connected.py`(사용자 파일로 봄) 둘뿐이고 PR 설명에 알린다(설계 5장).
- `~/.pgpass` · `design/db/secrets/`는 열지도 출력하지도 않는다. 에이전트는 docker 명령을 직접 치지 않는다(`design/db/tools/gen_sql.sh` · compose 포함). `tools/net/test_central_restart.sh`는 안에서 `docker exec`를 부르므로 **에이전트는 돌리지 않는다**(사용자 규칙: 에이전트는 docker를 쓰지 않음). S1 ~ S6 실행은 사용자가 하고, 에이전트는 명령과 기대 결과를 보고서에 적는다. 예외: Task 4의 `bash -n`과 모르는 시나리오 이름으로 docker 전에 코드 2로 끝나는 점검은 돌려도 된다. 모든 대기에 시간 한도.
- 값(설계 그대로):
  - `run_mode`는 `RUN` · `PAUSE`만. `STOP`을 보내는 길(화면 · API · 브리지 · 대역)은 만들지 않는다.
  - central 처음 값 `PAUSE`. `STOP` · 빈 값 · 모르는 글은 `accepted=false`, `reason="INVALID_REQUEST"`, 값 그대로, WARN 로그. 단계와 상관없이 받는다(`NOT_READY` 없음). 같은 값도 `accepted=true`.
  - central: 목록과 작업 모드를 둘 다 받아야 `RUNNING`. 모드를 기다리는 동안 5초마다 "작업 모드 기다리는 중" 로그.
  - 브리지 보내기: DB 읽기 한도 0.2 s, 1초마다 + 웹이 깨울 때. 응답 한도 2 s, 1초 간격 5번(IR-40), 다섯 번 모두 실패하면 WARN 한 줄 뒤 10초 간격. `accepted=false`면 `(boot_id, want)`마다 ERROR 한 번, 30초 간격. `boot_id`나 `want`가 바뀌면 바로 처음부터. central 보기가 `LOST`면 보내지 않는다. 한 번에 하나만.
  - DB: 표 `run_state(id smallint PK DEFAULT 1, run_mode text NOT NULL, updated_at timestamptz NOT NULL DEFAULT now(), updated_by bigint FK → account)`, CHECK `ck_run_state_one (id = 1)` · `ck_run_state_mode (run_mode IN ('RUN', 'PAUSE'))`, 처음 줄 `PAUSE`. 코드는 줄이 없으면 `PAUSE`. seed는 `RUN`.
  - 누를 때마다 `admin_action` 한 줄: `action` = `SERVICE_RESUME`(→ RUN) · `SERVICE_PAUSE`(→ PAUSE), `payload` = `{"from", "to", "via": "button"}`, `request_id` = `Idempotency-Key`, `result` = `LOCAL`. 같은 값이어도 쓴다. 같은 키로 다시 오면 처음 답, 아무것도 쓰지 않음. 다른 본문이나 다른 `action`에 쓰인 키는 409 `IDEMPOTENCY_CONFLICT`.
  - API `POST /api/admin/run_mode`, 헤더 `Idempotency-Key`, 본문 `{"account_id": 3, "mode": "PAUSE"}`. `ADMIN` · `DEV`만(403). `mode`가 `RUN` · `PAUSE`가 아니면 400 `BAD_REQUEST`. 키 없음 · UUID 아님 400. 잠금 · 풀 대기 503 `BUSY` + `Retry-After: 1`. 성공 202 `{"run_mode": "PAUSE", "changed": true, "applied": false}`. 시험 모드도 받는다.
  - 주문 접수: 정지 중 503 `SERVICE_PAUSED`, 메시지 "운영 준비 중입니다.". 시험 모드의 503 `MAINTENANCE`가 먼저.
  - 고객 안내: `{"kind": "SERVICE_PAUSED", "message": "운영 준비 중입니다."}`. 시험 모드가 먼저.
  - `work_state` = `{system_mode, central, run_mode, run_mode_applied}`.
  - 관리자 화면: `RUN`이면 [서비스 정지], `PAUSE`면 [작업 시작]. [서비스 정지]만 확인 창. 배지 "서비스 정지", 반영 전 "central 반영 대기". `LOST`여도 누를 수 있다. 옛 글 "서비스 일시 정지" → "서비스 정지".
  - 시험 도메인: central 새 시험 63 ~ 65, 브리지 보내기 시험 66, 대역 시험 93(있던 값), S5 95 · S6 96, 가짜 시나리오 `-d 81`.
- 시험 실행:
  - 빌드: `cd /home/ane/dev_ws/roscamp-repo-2-run-mode && source /opt/ros/jazzy/setup.bash && colcon build --packages-up-to central service_bridge fleet_manager && source install/setup.bash` (install은 복사본이라 Python을 고치면 다시 빌드). 이어서 `FLEET_DOMAIN_ID=<n> FLEET_LOCAL=1 source /home/ane/dev_ws/roscamp-repo-2/tools/net/net_ds.sh`(도메인 `ROS_DOMAIN_ID=<n>`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`).
  - central: `cd pc/central && python3 -m pytest test -q -p no:cacheprovider`
  - fleet_manager 연결 시험: `cd pc/fleet_manager && python3 -m pytest test/test_report_not_ready_connected.py -q -p no:cacheprovider` (`FLEET_DOMAIN_ID`는 6이 아닌 값)
  - 브리지 · DB: `IPONIC_DB_DSN=service=ifp_test IFP_PG_DSN=service=ifp_test_admin ~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q -p no:cacheprovider` (DB는 `design/db/tests`). 틀 DB를 지우고 만들므로 **한 번에 하나만**(다른 작업 폴더 · 다른 에이전트 포함).
  - 화면: `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` → `결과: 통과 N · 실패 0`
  - central 재시작: `IPONIC_WS=/home/ane/dev_ws/roscamp-repo-2-run-mode tools/net/test_central_restart.sh build/out_central_restart` (Task 4 뒤 `SCENARIOS="s5"`로 고를 수 있음)
  - 가짜 시나리오: `tools/sim/run_scenarios.sh -d 81 build/out_scenarios` → 11/11 PASS (가짜 central은 `/central/state`를 내지 않아 #9와 무관해야 함)
- **알려진 실패 구간:** Task 2(central (가-2)) 뒤부터 Task 8(브리지 보내기) 전까지 진짜 브리지는 `SetRunMode`를 보내지 않아 central이 `SYNCING`에 머문다. 이 동안 `pc/service_bridge/test/test_loop.py` · `test_web_loop.py`와 S1 ~ S4는 실패가 맞다. 이 구간의 브랜치는 `dev`에 넣지 않는다(설계 4.1 병합 단위). 그 밖의 실패는 고친다.
- Task 6 ~ 11의 파일:줄은 PR-2 작업 폴더 `/home/ane/dev_ws/roscamp-repo-2-pr2`(`feat/sprint5-admin-commands` `b6f6553`)에서 읽은 값이다. Task 5의 병합 뒤 `grep -n`으로 다시 맞춘다.

## Review Focus

1. 보내는 중에 목표가 바뀐다(관리자가 정지 · 시작을 빨리 누름, 또는 답을 기다리는 중 central이 다시 켜짐) → 옛 `(boot_id, want)`에 온 늦은 `accepted=true`가 새 목표를 "반영됨"으로 만들지 않고, 새 목표를 바로 보낸다 (Task 7 `test_late_answer_for_old_target_does_not_apply_new_one`).
2. 고객 주문이 `RUN`에서 접수됐는데 답을 못 받아, 정지가 시작된 뒤 같은 `Idempotency-Key`로 다시 온다 → 503이 아니라 처음 202를 그대로 돌려준다 (Task 9 `test_order_replay_after_pause_returns_first_answer`).
3. 시험 모드 서버에서 작업 모드가 바뀐다 → 고객의 "점검 중" 안내가 지워지거나 "운영 준비 중"으로 바뀌지 않는다(`customer_notice`를 보내지 않음) (Task 9 `test_run_mode_change_in_test_mode_keeps_maintenance`).
4. 두 관리자(또는 두 탭)가 다른 키로 같은 값을 동시에 누른다 → `run_state`는 한 번만 바뀌고 기록은 두 줄, 답은 하나만 `changed=true` (Task 7 `test_two_keys_same_mode_change_once`).
5. 브리지가 도는 중 DB가 잠깐 안 읽힌다 → 지난 `want`로 계속 맞추고(`PAUSE`로 떨어지거나 멈추지 않음), 켜진 뒤 한 번도 못 읽었으면 보내지 않는다 (Task 8 `test_db_read_failure_keeps_last_want`).

---

### Task 1: 명세에 사유 · 오류 코드 · 안내 먼저(IR-91), `SetRunMode.srv` 주석과 타입 해시

**Files:**
- Modify: `docs/설계/인터페이스_명세.md` (머리 1 · 3행, 2.2 표 81행과 92행 문단, 3.1 `POST /api/orders` 100행, 사건 표 `customer_notice` 114행, `data` 표 129행, 8장 변경 이력)
- Modify: `interfaces/fleet_interfaces/srv/SetRunMode.srv:1`

**Interfaces:**
- Produces: 명세의 이름 `INVALID_REQUEST`(사유 표), `SERVICE_PAUSED`(주문 503 코드 · `customer_notice` `kind`), "빈 `message`면 안내를 지움". Task 2 · 9 · 10이 이 이름을 쓴다.

- [ ] **Step 1: 빌드하고 지금 해시를 적는다**

```bash
cd /home/ane/dev_ws/roscamp-repo-2-run-mode && source /opt/ros/jazzy/setup.bash
colcon build --packages-select fleet_interfaces
python3 -c "import json; d=json.load(open('install/fleet_interfaces/share/fleet_interfaces/srv/SetRunMode.json')); print('\n'.join(h['type_name']+' '+h['hash_string'] for h in d['type_hashes']))" > build/run_mode_hash_before.txt
```
Expected: 파일에 `fleet_interfaces/srv/SetRunMode … RIHS01_…` 줄들(요청 · 응답 · 사건 포함).

- [ ] **Step 2: `SetRunMode.srv` 1행 주석을 바꾼다** (칸은 그대로)

```
# mode는 OrderBoard.MODE_RUN("RUN") · MODE_PAUSE("PAUSE")만.
# STOP · 빈 값 · 그 밖은 central이 accepted=false, reason="INVALID_REQUEST"로 거절하고 값을 바꾸지 않음 (D-10a)
```

- [ ] **Step 3: 다시 빌드해 해시를 비교한다**

Run: 같은 빌드 뒤 같은 `python3 -c …`를 `build/run_mode_hash_after.txt`로, `diff build/run_mode_hash_before.txt build/run_mode_hash_after.txt`
Expected: 출력 없음. **다르면 여기서 멈추고** 주석을 되돌리지 말고 사용자에게 묻는다(contract 버전 올림 · `interfaces/` 공동 담당 협의 문서가 필요해짐, 설계 4.7).

- [ ] **Step 4: 명세를 고친다** (contract 버전 · 3.2 139행 · 4.2 318행 · 5장 616행은 Task 11)
  - 머리: `(v0.6)`, 수정 2026-12-03. PR-2가 v0.5를 쓰므로 v0.6으로 적는다(Task 5 병합 때 두 이력 줄을 모두 남김).
  - 2.2 `요청 거절 (공통)` 줄 끝에 `` · `INVALID_REQUEST`(요청 값이 틀림: `SubmitTrip` 품목, `SetRunMode`의 `STOP` · 모르는 값) ``. 92행 "이 문서에서 붙인 이름" 목록에 `INVALID_REQUEST`(central이 쓰던 값을 표에 올림, 2026-12-03)를 더한다.
  - 3.1 `POST /api/orders` 내용 끝에: `. 서비스 정지(작업 모드 PAUSE) 중이면 503 SERVICE_PAUSED("운영 준비 중입니다."), 시험 모드의 503 MAINTENANCE가 먼저 (로드맵 #9)`.
  - 사건 표 `customer_notice` 내용: `고객 위쪽 알림 (일부 출고 · 취소 · 점검 중 · 운영 준비 중)`.
  - `data` 표 `customer_notice`: `` `{kind, message}`. `kind`: `MAINTENANCE`("점검 중") · `SERVICE_PAUSED`("운영 준비 중입니다.", 서비스 정지 중, 로드맵 #9). `message`가 빈 글이면 안내를 지운다. 시험 모드에서는 `MAINTENANCE`만 ``.
  - 8장 맨 위: `| 2026-12-03 | v0.6 | 로드맵 #9 앞당김(IR-91): 2.2 사유 표에 INVALID_REQUEST, 3.1 주문 접수 503 SERVICE_PAUSED, customer_notice kind SERVICE_PAUSED와 빈 message로 지우기. SetRunMode.srv 주석(STOP 거절, 타입 해시 같음). contract 변경 없음 |`

- [ ] **Step 5: 바뀐 파일을 확인한다**

Run: `git status --short`
Expected: ` M docs/설계/인터페이스_명세.md`, ` M interfaces/fleet_interfaces/srv/SetRunMode.srv` 둘만(계획 파일 제외).

- [ ] **Step 6: 스테이징 → (컨트롤러가 커밋 전 검토) → 커밋** `docs(interfaces): SetRunMode 주석(STOP 거절)과 명세 사유 INVALID_REQUEST · 주문 503 SERVICE_PAUSED · 안내 kind (로드맵 #9, IR-91)`

### Task 2: central 작업 모드 서버 · 처음 값 `PAUSE` · (가-2) 단계 조건

**Files:**
- Modify: `pc/central/central/lifecycle.py:19-50`
- Modify: `pc/central/central/central_node.py` (import `:10-15`, `__init__` `:35-62`, `_sync_step` `:116-137`, `_on_list_done` `:144-162`, `_publish` `:175-184`)
- Modify: `pc/central/README.md:3-16`
- Test: `pc/central/test/test_lifecycle.py`, `pc/central/test/test_central_node.py`, `pc/central/test/test_contract_central.py`
- Test: `pc/fleet_manager/test/test_report_not_ready_connected.py:76-89` (대역이 `SetRunMode`를 부름, 설계 5장)

**Interfaces:**
- Consumes: Task 1의 사유 이름 `INVALID_REQUEST`(`central.board.INVALID_REQUEST`로 이미 있음).
- Produces:
  - `Lifecycle.on_list(accepted: bool, trips) -> bool`: True = 목록으로 주문판을 세움. 모드를 이미 받았으면 `RUNNING`, 아니면 `SYNCING`에 남음. False = 거절 · `SYNCING` 아님 · 이미 세움.
  - `Lifecycle.on_run_mode() -> bool`: "작업 모드를 받음"을 표시. 이 부름으로 `RUNNING`이 되면 True. 어느 단계에서 불러도 됨.
  - `Lifecycle.waiting_for_mode -> bool`(property): `SYNCING`이고 목록은 세웠고 모드는 아직.
  - `CentralNode._run_mode: str`(처음 `OrderBoard.MODE_PAUSE`), 서버 콜백 `CentralNode._set_run_mode(request, response)`, 이름은 `contract.name("set_run_mode")` = `/central/set_run_mode`.
  - 상수 `MODE_WAIT_LOG_SEC = 5.0`, 로그 글 `작업 모드 기다리는 중 (목록은 받음, SYNCING)`.
  - 시험 틀: `make_stub(trips=(), name=…, run_mode: str | None = "RUN")` — `run_mode`가 있으면 대역이 0.2 s 타이머로 `SetRunMode(mode=run_mode)`를 `accepted=True`를 받을 때까지 부른다. 다른 시험 파일도 이 모양을 따른다.

- [ ] **Step 1: 실패하는 단계 시험을 쓴다** (`test_lifecycle.py`. 기존 시험 중 `on_list` 뒤 `RUNNING`을 기대하는 셋은 `ready_to_sync` 뒤 `life.on_run_mode()`를 먼저 부르게 고친다)

```python
def test_list_without_run_mode_stays_syncing():
    board, life = _new()
    life.ready_to_sync(True, True)
    assert life.on_list(True, [("t1", {"A": 1}, T1, "RECEIVED")]) is True
    assert life.state == SYNCING and life.waiting_for_mode is True
    assert [e.trip_id for e in board.entries()] == ["t1"] and life.accepts_work() is False
    assert life.on_run_mode() is True and life.state == RUNNING
    assert life.on_run_mode() is False

def test_run_mode_before_list_runs_on_list():
    _, life = _new()
    assert life.on_run_mode() is False and life.state == CONNECTING
    life.ready_to_sync(True, True)
    assert life.on_list(True, []) is True and life.state == RUNNING

def test_rejected_list_then_retry_keeps_the_mode():
    _, life = _new()
    life.ready_to_sync(True, True); life.on_run_mode()
    assert life.on_list(False, []) is False and life.state == SYNCING
    assert life.on_list(True, []) is True and life.state == RUNNING
```

- [ ] **Step 2: 실패하는 노드 시험을 쓴다** (`test_central_node.py`. `make_stub`를 Interfaces대로 고친다. 새 시험은 도메인 63 · 64 · 65)
  - `test_the_node_opens_latched_board_and_both_services`에 `"/central/set_run_mode"`를, `test_contract_central.py`에 `c.name("set_run_mode") == "/central/set_run_mode"`를 더한다.
  - `test_starts_paused`: `CentralNode()._run_mode == "PAUSE"`.
  - `test_board_carries_run_mode_and_changes_at_once` (63): `start_running()`(대역이 RUN) → 마지막 주문판 `run_mode == "RUN"`. 상대가 `PAUSE`를 부름 → `(accepted, reason) == (True, "")`, 0.5 s 안에(1초 주기보다 먼저) `run_mode == "PAUSE"` 주문판이 옴. `PAUSE`를 한 번 더 → `accepted is True`.
  - `test_invalid_modes_are_rejected_and_kept` (63): `"STOP"`, `""`, `"run"`, `"HALT"` 각각 `(False, "INVALID_REQUEST")`, `node._run_mode`는 그대로, WARN 4줄.
  - `test_set_run_mode_is_answered_before_running` (64): 대역 없이(CONNECTING) `PAUSE` → `accepted is True`, 상태는 그대로 `CONNECTING`.
  - `test_list_only_stays_syncing_until_run_mode` (65): `make_stub(run_mode=None)` → 3 s 돌려도 `SYNCING`, 주문판 0개, info 로그에 `작업 모드 기다리는 중` 한 줄 이상, 목록 요청은 한 번만(대역의 목록 콜백 횟수 1). 상대가 `RUN`을 부름 → `RUNNING`, 받은 주문판이 모두 `run_mode == "RUN"`(PAUSE 주문판이 한 번도 없음).
  - `test_report_not_ready_connected.py`: 87행 뒤 대역 노드에 `SetRunMode` 클라이언트를 만들어 `RUN`을 부르고 `_call(...)`의 `accepted is True`를 본 뒤 `RUNNING`을 기다린다.

- [ ] **Step 3: 실패 확인**

Run: 빌드 · 환경(Global Constraints) 뒤 `cd pc/central && python3 -m pytest test -q -p no:cacheprovider`
Expected: FAIL (`AttributeError: 'Lifecycle' object has no attribute 'on_run_mode'` 등)

- [ ] **Step 4: 구현**
  - `lifecycle.py`: 칸 `_list_loaded` · `_mode_received`. `on_list`는 주문판을 세운 뒤 `_mode_received`일 때만 `RUNNING`.
  - `central_node.py`: `self._run_mode = OrderBoard.MODE_PAUSE`, `create_service(SetRunMode, contract.name("set_run_mode"), self._set_run_mode)`. `_set_run_mode`는 `RUN` · `PAUSE`면 값을 바꾸고 `accepted=True`. 바뀌면 info `작업 모드 {old} → {new}`. `self._life.on_run_mode()`가 True면 `RUNNING` 로그 · `_publish_state()` · `_publish()`, 아니면 바뀌었고 `RUNNING`일 때 `_publish()`. 그 밖은 WARN 뒤 `(False, INVALID_REQUEST)`. `_sync_step`은 `waiting_for_mode`면 목록을 다시 부르지 않고 처음 한 번 + `MODE_WAIT_LOG_SEC`마다 로그. `_on_list_done`은 `on_list`가 True일 때 `RUNNING`이면 지금처럼 발행, 아니면 기다림 로그. `_publish`는 `run_mode=self._run_mode`. `TODO(Q-24)`(`:109`)는 건드리지 않는다.
  - README: 단계 2 · 3에 "목록과 작업 모드(`set_run_mode`)를 둘 다 받아야 `RUNNING`", 서버 줄에 `set_run_mode`(`RUN` · `PAUSE`, 그 밖은 `INVALID_REQUEST`, 처음 값 `PAUSE`), 주문판 `run_mode`는 받은 값.

- [ ] **Step 5: 통과 확인**

Run: 다시 빌드 뒤 central 명령, 이어서 fleet_manager 연결 시험(Global Constraints)
Expected: central 기존 + 새 시험 모두 PASS, `test_report_not_ready_connected.py` 1 PASS.

- [ ] **Step 6: Commit** `feat(central): 작업 모드 서버 set_run_mode, 처음 값 PAUSE, 목록과 모드를 받아야 RUNNING (로드맵 #9, (가-2))` (`pc/central/` · `pc/fleet_manager/test/test_report_not_ready_connected.py`)

### Task 3: 브리지 대역이 작업 모드를 보냄

**Files:**
- Modify: `pc/service_bridge/service_bridge/tools/board_trips_stub.py` (머리 주석 `:1-9`, `__init__` `:67-86`, `main` `:128-146`)
- Modify: `pc/service_bridge/README.md:25` (대역이 하는 일에 "새 `boot_id`마다 `SetRunMode`(기본 `RUN`, `--run-mode PAUSE`)")
- Test: `pc/service_bridge/test/test_board_trips_stub.py`

**Interfaces:**
- Consumes: Task 2의 `/central/set_run_mode` 서버와 (가-2) 단계 조건.
- Produces: `BoardTripsStub(trips: list[OpenTrip], run_mode: str = "RUN", **kwargs)`. CLI `--run-mode` (`choices=("RUN", "PAUSE")`, 기본 `RUN`). `/central/state`(contract `central_state` QoS)를 구독하고, 마지막으로 `accepted=True`를 받은 `boot_id`와 다른 `boot_id`를 보면 `SetRunMode(mode=run_mode)`를 한 번 보낸다(보내는 중이면 기다림, 거절 · 예외면 다음 상태 메시지에 다시). 받으면 info `set_run_mode {mode} boot_id={boot_id} 받음`. 가짜 central은 `/central/state`를 내지 않으므로 가짜 시나리오에서는 아무것도 보내지 않는다.

- [ ] **Step 1: 실패하는 시험을 쓴다** (도메인 93 그대로. 시험 쪽 노드에 가짜 `SetRunMode` 서버와 `CentralState` 발행자를 두고 직접 돌린다)
  - `test_stub_sends_run_mode_once_per_new_boot_id`: `boot_id="b1"`, `state="SYNCING"`을 0.2 s마다 → 5 s 안에 요청 1건, `mode == "RUN"`. 2 s 더 `b1` → 여전히 1건. `b2` → 2건.
  - `test_stub_run_mode_pause_option`: `BoardTripsStub([], run_mode="PAUSE")` → 요청 `mode == "PAUSE"`.
  - `test_stub_retries_after_rejection`: 가짜 서버가 처음 `accepted=False` → 다음 상태 메시지 뒤 다시 1건, 그 뒤 더 없음.
  - `test_stub_cli_rejects_stop`: `main(["board_trips_stub", "--run-mode", "STOP"])` → `SystemExit` 코드 2.
  - `test_stub_with_real_central_runs_with_run_board`: `pytest.importorskip("central")`. `CentralNode`와 대역을 한 `MultiThreadedExecutor`에 → 10 s 안에 `node._life.state == "RUNNING"`, 주문판 `run_mode == "RUN"`.
- [ ] **Step 2: 실패 확인** — `~/venv/iponic/bin/python -m pytest pc/service_bridge/test/test_board_trips_stub.py -q -p no:cacheprovider` (빌드 · 환경 뒤) / Expected: FAIL(`TypeError: … unexpected keyword argument 'run_mode'` 등).
- [ ] **Step 3: 구현.** psycopg를 부르지 않는 규칙(`test_stub_does_not_import_psycopg`)을 지킨다. 머리 주석의 "하는 일"에 한 줄.
- [ ] **Step 4: 통과 확인** — 같은 명령 / Expected: 기존 9 + 새 5 PASS.
- [ ] **Step 5: Commit** `feat(service_bridge): 브리지 대역이 새 central boot_id마다 SetRunMode를 보냄 (로드맵 #9, (가-2))`

### Task 4: central 재시작 시험 S5 · S6 (쓰기만)

**Files:**
- Modify: `tools/net/test_central_restart.sh` (머리 주석 `:2-9`, 함수 자리 `:61-75`, 실행 줄 `:167`)

**Interfaces:**
- Consumes: Task 9의 `POST /api/admin/run_mode`, Task 8의 브리지 로그 `작업 모드 보냄 boot_id=… mode=…`(S6이 셈). 그래서 **이 태스크에서는 돌리지 않고 Task 11에서 돌린다**.
- Produces: 환경 변수 `SCENARIOS`(기본 `"s1 s2 s3 s4 s5 s6"`), 모르는 이름이면 `모르는 시나리오: <이름>`을 찍고 코드 2(사전 점검 · docker 전에). 함수 `admin_account()`(SQL `select account_id from account where login_id='admin'`), `set_mode_api MODE`(curl로 POST, 새 UUID 키, HTTP 202가 아니면 실패), `board_mode()`(`echo_once "$DOM" /central/orders --field run_mode`의 첫 줄).

- [ ] **Step 1: S5 (도메인 95)를 쓴다** — 설계 7장 그대로:
  ① 브리지 → central, `RUNNING`, `board_mode` = `RUN` ② `set_mode_api PAUSE` → 10 s 안에 `PAUSE` ③ central만 끄고 다시 켬 → `boot_id` 바뀜, `RUNNING`, 그 뒤 1초 간격 5번 모두 `PAUSE` ④ `set_mode_api RUN` → 10 s 안에 `RUN` ⑤ central만 다시 켬 → `RUNNING` 뒤 첫 `board_mode`가 `RUN`. 실패 문장은 S1 ~ S4처럼 `fail S5 "<무엇>(마지막 값)"`.
- [ ] **Step 2: S6 (도메인 96, 설계자 제안 · 선택)을 쓴다** — ① ②까지 S5와 같고, 브리지만 끄고 다시 켬 → 10 s 뒤 1초 간격 5번 `board_mode` 모두 `PAUSE`, 새 브리지 로그(`s6.bridge2.log`)에 `작업 모드 보냄` 줄이 정확히 1개.
- [ ] **Step 3: 머리 주석** 도메인 "91 ~ 96", S5 · S6 한 줄씩, `SCENARIOS` 쓰는 법.
- [ ] **Step 4: 확인**

Run: `bash -n tools/net/test_central_restart.sh && SCENARIOS=s9 bash tools/net/test_central_restart.sh build/x; echo "code=$?"`
Expected: `모르는 시나리오: s9`, `code=2`, docker · ROS 프로세스를 띄우지 않음.

- [ ] **Step 5: Commit** `test(net): central 재시작 시험에 S5(정지 중 재시작) · S6(브리지 재시작)과 시나리오 고르기 (로드맵 #9)`

### Task 5: 관문 — PR-2 병합 확인 → `git merge origin/dev` → 전체 시험

**Files:** 병합으로 들어오는 것. 충돌을 푸는 파일만 고친다.

**Interfaces:**
- Produces: PR-2 코드가 있는 브랜치(`core/admin_commands.py`, `ros/command_sender.py` 등). 이 뒤의 줄 번호는 여기서 다시 맞춘다.

- [ ] **Step 1: PR-2가 `dev`에 병합됐는지 본다**

Run: `git fetch origin && gh pr list --state merged --head feat/sprint5-admin-commands --json number,mergedAt && git show origin/dev:pc/service_bridge/service_bridge/ros/command_sender.py | head -1`
Expected: PR 하나와 파일 첫 줄. 아니면 **여기서 멈추고** 사용자에게 알린다(Task 6 ~ 11은 하지 않음).

- [ ] **Step 2: PR-3(알림 목록)의 상태를 사용자에게 묻는다.** PR-3도 `design/db/order_db_extra.sql`을 고치므로(설계 8장 2), 먼저 병합되면 그 뒤에 Task 6을 얹고, 아직이면 Task 6의 `order_db_extra.sql` 줄을 PR-3 담당과 맞춘다.
- [ ] **Step 3: 병합** — `git merge --no-commit origin/dev`(커밋은 Step 6에서). 예상 충돌은 `docs/설계/인터페이스_명세.md` 머리 · 8장: 머리는 v0.6, 이력은 v0.6 줄 아래 PR-2의 v0.5 줄을 둘 다 남긴다. 그 밖의 충돌은 풀지 말고 멈춰 알린다.
- [ ] **Step 4: 다시 빌드하고 전체 시험**

Run: central · fleet_manager 연결 시험 · 브리지 · DB · 화면(Global Constraints)
Expected: 모두 PASS. 예외는 "알려진 실패 구간"의 `test_loop.py::test_full_loop` · `test_web_loop.py`뿐이고, PR-2 계획이 적은 기존 실패(`test_dispatch.py::test_fifth_failure_rests_and_alerts`)가 남았으면 그것도 그대로 적는다.

- [ ] **Step 5: 줄 번호를 맞춘다.** Task 6 ~ 10의 Files 줄을 `grep -n`(예: `grep -n "def create_app\|if mode == \"TEST\"\|async def robots_ticker" pc/service_bridge/service_bridge/web/app.py`)으로 확인하고 다르면 실행 중 메모로 남긴다(계획 파일은 고치지 않음).
- [ ] **Step 6: 충돌을 푼 명세를 스테이징 → (컨트롤러가 커밋 전 검토) → 병합 커밋** `merge: dev(PR-2)를 #9 브랜치에 합침`

### Task 6: DB `run_state` · seed `RUN` · 주문 DB 설계

**Files:**
- Modify: `design/db/order_db.dbml` (`app_setting` `:191-197` 뒤에 표, `admin_action.request_id` 노트)
- Modify: `design/db/order_db.sql` (손으로, `dbml2sql` 모양 그대로: `CREATE TABLE "run_state"`는 `app_setting` `:156-161` 뒤, `COMMENT ON`은 `:357-361` 뒤, FK는 `:451` 뒤, `:313` `request_id` 설명)
- Modify: `design/db/order_db_extra.sql` (CHECK는 `:78-80` 옆, 트리거는 `:132` 옆, 처음 줄은 `:460` 옆)
- Modify: `pc/service_bridge/service_bridge/tools/seed.py:25-41`
- Modify: `design/db/README.md:10` ("테이블 16개" → 17개)
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md` (4.9 `:335` 문장, 4.9 칸 설명에 `SERVICE_PAUSE` · `SERVICE_RESUME`의 `LOCAL` · `request_id`, 새 절 4.17 `run_state`)
- Test: `design/db/tests/test_schema.py:3-5` · `:125-127`, `design/db/tests/test_constraints.py`
- Create: `pc/service_bridge/test/test_run_mode.py` (이 태스크는 seed 시험 하나)

**Interfaces:**
- Produces: 표 `run_state`(Global Constraints 값), 트리거 `tg_run_state_updated_at`(`fn_set_updated_at`, `app_setting`과 같음), 처음 줄 `INSERT INTO run_state (run_mode) VALUES ('PAUSE');  -- D-11a`. seed 뒤 `run_mode = 'RUN'`.
- dbml:

```
Table run_state {
  id smallint [pk, default: 1, note: 'CHECK = 1 (한 줄만)']
  run_mode text [not null, note: "CHECK IN ('RUN','PAUSE'). 처음 줄 PAUSE (D-11a)"]
  updated_at timestamptz [not null, default: `now()`]
  updated_by bigint [ref: > account.account_id, note: '처음 줄은 NULL']
  Note: '작업 모드 현재 값 (D-11, SCR-16 · CEN-10 · BRG-05). 바꿀 때마다 admin_action SERVICE_PAUSE · SERVICE_RESUME 한 줄(result LOCAL)'
}
```

- `admin_action.request_id` 설명(dbml 노트와 `COMMENT ON` 같은 글): `관리 명령의 request_id (UUID, 관리 명령은 Idempotency-Key 그대로). 작업 모드 변경도 Idempotency-Key를 싣는다(result=LOCAL). 그 밖에 ROS로 보내지 않는 입력은 NULL (통신 규칙 #25 · #37)`

- [ ] **Step 1: 실패하는 시험을 쓴다**
  - `test_schema.py`: `TABLES`에 `"run_state"`, `test_defaults`의 칸 지도에 `"run_state": "updated_at"`.
  - `test_constraints.py`: `test_run_state_starts_paused` (`select id, run_mode, updated_by from run_state` == `[(1, "PAUSE", None)]`), `test_run_state_rejects_stop` (`update … set run_mode='STOP'` → `CheckViolation`), `test_run_state_has_one_row` (`insert … (id, run_mode) values (2, 'RUN')` → `CheckViolation`, `id=1` → `UniqueViolation`), `test_run_state_updated_at_moves` (update 뒤 `updated_at`가 커짐).
  - `test_run_mode.py`: `test_seed_sets_run(conn, seeded)` → `select run_mode from run_state` == `"RUN"`.
- [ ] **Step 2: 실패 확인** — DB 시험과 `test_run_mode.py`(Global Constraints, 하나씩) / Expected: FAIL(`relation "run_state" does not exist`).
- [ ] **Step 3: 구현.** dbml · sql · extra · seed(`UPDATE run_state SET run_mode = 'RUN'`을 seed 트랜잭션 안에) · README. 주문 DB 설계 4.9 문장은 설계 4.7 첫 줄의 글 그대로, 4.17에는 표 · 한 줄 규칙 · 처음 값 `PAUSE` · seed `RUN` · `admin_action` 기록 규칙(설계 4.3) · tmpfs라 DB를 다시 만들면 `PAUSE`.
- [ ] **Step 4: 통과 확인** — DB 시험 / Expected: Task 5 결과 + 새 4 PASS. 브리지 전체 / Expected: Task 5 결과 + 1 PASS.
- [ ] **Step 5: 권한 표(#13) 확인.** `ls design/db/ | grep -i grant`가 비어 있으면 #13이 아직이므로 고치지 않고 PR 설명 메모에 "`run_state` 읽기 · 쓰기(브리지 계정)를 #13 권한 표 1판에"를 남긴다.
- [ ] **Step 6: 스테이징 → (컨트롤러가 커밋 전 검토) → 커밋.** 검토 때 사용자에게 `bash design/db/tools/gen_sql.sh && git diff --exit-code design/db/order_db.sql`(docker)를 한 번 돌려 손으로 쓴 SQL이 생성본과 같은지 확인해 달라고 한다. 메시지 `feat(db): 작업 모드 현재 값 표 run_state(처음 PAUSE)와 seed RUN (로드맵 #9, D-11 · D-11a)`

### Task 7: 브리지 core `run_mode.py` (DB 쓰기 · 읽기, 보내기 판단)

**Files:**
- Create: `pc/service_bridge/service_bridge/core/run_mode.py`
- Test: `pc/service_bridge/test/test_run_mode.py`

**Interfaces:**
- Consumes: Task 6의 `run_state`. PR-2 `core/admin_commands.py`의 `check_key`(`:75-80`)와 `_KeyRace` 처리 모양(`:91-102`), `core/types.PlaceError`.
- Produces (모두 ROS 없음):
  - `RUN_MODES = ("RUN", "PAUSE")`, `ACTIONS = {"RUN": "SERVICE_RESUME", "PAUSE": "SERVICE_PAUSE"}`
  - `@dataclass(frozen=True) class RunModeOut: run_mode: str; changed: bool; replayed: bool = False`
  - `@dataclass(frozen=True) class RunModeView: run_mode: str; applied: bool`, `INITIAL_VIEW = RunModeView("PAUSE", False)`
  - `read_run_mode(conn) -> str` — 줄이 없으면 `"PAUSE"`.
  - `set_run_mode(conn, mode: str, account_id: int, key: str) -> RunModeOut | PlaceError` — 한 트랜잭션: `run_state` 줄 `FOR UPDATE` → 같은 키 확인 → 값(바뀔 때만 `UPDATE`, 줄이 없으면 `INSERT … ON CONFLICT (id) DO UPDATE`) · `admin_action` 한 줄. 잠금 대기 예외는 올린다(웹이 503). `admin_action_request_id_key` 충돌이면 새 트랜잭션에서 다시 확인해 처음 답 또는 409. `mode` · 역할은 보지 않는다(웹 몫). `#12`가 다시 쓸 함수는 이것 하나.
  - `class RunModeSync` — 상수 `TRIES = 5`, `RETRY_SEC = 1.0`, `SLOW_SEC = 10.0`, `REJECTED_SEC = 30.0`. `now`는 monotonic 초.
    - `next_send(now: float, boot_id: str | None, view: str, want: str | None) -> tuple[str, str] | None` — 지금 보낼 `(boot_id, want)`. 보내는 중 · `view == "LOST"` · `boot_id` 또는 `want`가 None · 이미 반영 · 아직 때가 아님이면 None. 목표가 바뀌면 횟수를 0으로, 바로 보낼 수 있게.
    - `on_answer(now: float, sent: tuple[str, str], accepted: bool | None) -> str` — `None`은 답 없음(2 s 넘김 · 예외). 돌려주는 값 `"applied"` · `"retry"` · `"slow"`(다섯 번째 실패, WARN 한 줄) · `"rejected_first"`(이 목표에서 처음 거절, ERROR 한 줄) · `"rejected"` · `"stale"`(보낸 목표가 지금 목표와 다름: `accepted=True`면 그 목표만 반영으로 적음).
    - `is_applied(boot_id: str | None, want: str | None) -> bool`

- [ ] **Step 1: 실패하는 시험을 쓴다** (`seeded`로 시작 값 `RUN`, 관리자 `seeded["accounts"]["admin"]`. 키는 `str(uuid.uuid4())`)
  - `test_no_row_reads_pause` — `delete from run_state` 뒤 `read_run_mode(conn) == "PAUSE"`.
  - `test_change_writes_state_and_action` — `PAUSE` → `RunModeOut("PAUSE", True)`. `run_state` = `("PAUSE", admin)`. `admin_action` 한 줄 = `("SERVICE_PAUSE", "LOCAL", key, {"from": "RUN", "to": "PAUSE", "via": "button"})`.
  - `test_same_mode_still_records` — `RUN` → `RunModeOut("RUN", False)`, 줄 하나(`from == to == "RUN"`, `SERVICE_RESUME`), `run_state.updated_at` 그대로.
  - `test_same_key_replays_even_after_change` — k1 `PAUSE`, k2 `RUN`, k1 `PAUSE` 다시 → `RunModeOut("PAUSE", True, replayed=True)`, `read_run_mode == "RUN"`, `admin_action` 2줄.
  - `test_same_key_other_body_conflicts` — k1 `PAUSE` 뒤 k1 `RUN` → `PlaceError(409, "IDEMPOTENCY_CONFLICT", …)`. 다른 계정 · 같은 키 `PAUSE`도 409.
  - `test_key_used_by_other_action_conflicts` — SQL로 `admin_action(action='FORCE_PARTIAL', request_id=k, result='SENT')`를 넣은 뒤 k로 `PAUSE` → 409, 값 그대로.
  - `test_two_keys_same_mode_change_once` (Review Focus 4) — 연결 둘, `threading.Barrier(2)`로 동시에 k1 · k2 `PAUSE` → 답 하나만 `changed is True`, `admin_action` 2줄, `read_run_mode == "PAUSE"`.
  - `RunModeSync` (DB 없음):
    - `test_sends_once_per_target` — `next_send(0, "b1", "SYNCING", "RUN") == ("b1", "RUN")`, 답 전 다시 부르면 None, `on_answer(0.1, ("b1","RUN"), True) == "applied"`, 그 뒤 None, `is_applied("b1", "RUN") is True`.
    - `test_lost_or_unknown_sends_nothing` — `view="LOST"`, `boot_id=None`, `want=None` 각각 None.
    - `test_five_misses_then_every_ten_seconds` — 답 없음 1 ~ 4번은 `"retry"`이고 다음 보냄이 1 s 뒤, 5번째는 `"slow"`, 그 뒤는 10 s 간격(`9.9`에 None, `10.0`에 보냄).
    - `test_rejected_logs_once_and_retries_every_30s` — `accepted=False` → `"rejected_first"`, 30 s 전 None, 30 s에 보냄, 다시 거절 → `"rejected"`, `is_applied` False.
    - `test_new_boot_or_want_restarts_at_once` — 다섯 번 실패로 10 s를 기다리는 중 `want`가 바뀌면 바로 보냄. `boot_id`가 바뀌어도 같음.
    - `test_late_answer_for_old_target_does_not_apply_new_one` (Review Focus 1) — `("b1","RUN")` 보내는 중 `want="PAUSE"`로 바뀜 → `on_answer(…, ("b1","RUN"), True) == "stale"`, `is_applied("b1","PAUSE") is False`, 바로 `next_send(…, "PAUSE") == ("b1","PAUSE")`. `boot_id`가 `b2`로 바뀐 경우도 같은 모양.
- [ ] **Step 2: 실패 확인** — `… -m pytest pc/service_bridge/test/test_run_mode.py -q -p no:cacheprovider` / Expected: `ModuleNotFoundError: service_bridge.core.run_mode`.
- [ ] **Step 3: 구현** — Interfaces대로. `payload`는 `psycopg.types.json.Jsonb`.
- [ ] **Step 4: 통과 확인** — 같은 명령, 이어서 브리지 전체 / Expected: 모두 PASS(알려진 실패 구간 둘 제외).
- [ ] **Step 5: Commit** `feat(service_bridge): 작업 모드 쓰기 · 읽기(run_state + admin_action LOCAL)와 보내기 판단 RunModeSync (로드맵 #9)`

### Task 8: 브리지 보내기 `RunModeSender` · `CentralWatch` · 노드 연결

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/central_watch.py:19-47`
- Create: `pc/service_bridge/service_bridge/ros/run_mode_sender.py`
- Modify: `pc/service_bridge/service_bridge/ros/bridge_node.py` (`__init__` `:40-54`, 시작 자리 `:138-145`, `wake_commands` `:156-159` 옆)
- Test: `pc/service_bridge/test/test_central_watch.py`, `pc/service_bridge/test/test_run_mode_sender.py`(새), `pc/service_bridge/test/test_loop.py`

**Interfaces:**
- Consumes: Task 7의 `read_run_mode`, `RunModeSync`. PR-2 `ros/command_sender.py:50-114`의 모양(자기 `MutuallyExclusiveCallbackGroup`, 가드 조건, 1 s 타이머 + 0.1 s 빠른 타이머, 응답 한도는 `remove_pending_request`).
- Produces:
  - `CentralWatch.current_boot_id() -> str | None` — 마지막으로 받은 `boot_id`(아직 없으면 None).
  - `RunModeSender(node: Node, pool: ConnectionPool, contract, watch: CentralWatch, on_run_mode: Callable[[str, bool], None] | None = None)`, `.start() -> None`(클라이언트 `contract.name("set_run_mode")`), `.wake() -> None`(어느 스레드에서나). 상수 `TICK_SEC = 1.0`, `FAST_SEC = 0.1`, `REPLY_TIMEOUT_SEC = 2.0`, `DB_TIMEOUT_SEC = 0.2`.
  - 1 s 확인: DB에서 `want`(실패면 지난 값, 한 번도 못 읽었으면 보내지 않음) → `next_send` → 서비스가 보일 때만 `call_async(SetRunMode.Request(mode=want))`(안 보이면 이번엔 보내지 않고 횟수도 세지 않음). 0.1 s 확인: 답 · 2 s 넘김을 `on_answer`로, 다시 보낼 때가 되면 DB를 읽지 않고 보냄.
  - 로그: 목표마다 처음 보낼 때 info `작업 모드 보냄 boot_id={boot_id} mode={want}`(다시 보냄은 info 아님), `"slow"`면 WARN `central이 작업 모드에 답하지 않음 5번: 10초마다 다시 보냄`, `"rejected_first"`면 ERROR `central이 작업 모드를 거절: mode={want} reason={reason}`.
  - `(want, applied)`가 바뀔 때마다 `on_run_mode(want, applied)`(예외는 로그만).
  - `BridgeNode(pool, on_robots=None, on_central=None, on_run_mode: Callable[[str, bool], None] | None = None, command_window_s=…, **kwargs)`, `BridgeNode.wake_run_mode() -> None`. 보내기는 DB가 준비된 뒤 `CommandSender` 바로 뒤에서 시작(`:138-141`), 준비 로그 문장에 "작업 모드 보내기"를 더함.

- [ ] **Step 1: 실패하는 시험을 쓴다**
  - `test_central_watch.py`: `test_current_boot_id_is_the_last_seen` — 처음 None, `on_state("b1", …)` 뒤 `"b1"`, `"b2"` 뒤 `"b2"`.
  - `test_run_mode_sender.py` (도메인 66, `pool` · `seeded`. 시험 노드에 가짜 `/central/set_run_mode` 서버(답 고를 수 있음, 받은 요청을 적음)와 `CentralState` 발행자. `on_run_mode`는 목록에 적음):
    - `test_sends_once_per_new_boot_id` — `b1` `SYNCING`을 0.2 s마다 → 3 s 안에 요청 1건 `mode == "RUN"`, 3 s 더 → 1건, `b2` → 2건.
    - `test_db_change_and_wake_send_again` — `set_run_mode(conn, "PAUSE", admin, key)` 뒤 `sender.wake()` → 1 s 안에 `PAUSE` 요청.
    - `test_lost_sends_nothing` — `CentralState`를 내지 않음 → 3 s 동안 0건.
    - `test_callback_values` — `[("RUN", False), ("RUN", True)]`.
    - `test_rejected_answer_keeps_applied_false` — 가짜 서버가 `(False, "INVALID_REQUEST")` → 콜백은 `("RUN", False)`뿐, ERROR 로그 1줄(`log_of` 틀), 3 s 동안 요청 1건.
    - `test_db_read_failure_keeps_last_want` (Review Focus 5) — 처음 `RUN` 반영 뒤 `read_run_mode`를 예외로 바꿈(monkeypatch) → `b2` → `RUN` 요청 1건. 따로: 처음부터 예외면 `b1`에 3 s 동안 0건.
  - `test_loop.py`: `test_paused_db_gives_paused_board` — 노드를 켜기 전 `update run_state set run_mode='PAUSE'` → `RUNNING` 뒤 마지막 주문판 `run_mode == "PAUSE"`.
- [ ] **Step 2: 실패 확인** — 빌드 · 환경 뒤 `… -m pytest pc/service_bridge/test/test_central_watch.py pc/service_bridge/test/test_run_mode_sender.py pc/service_bridge/test/test_loop.py -q -p no:cacheprovider` / Expected: FAIL(`ModuleNotFoundError` · `AttributeError`).
- [ ] **Step 3: 구현** — Interfaces대로.
- [ ] **Step 4: 통과 확인** — 다시 빌드 뒤 브리지 전체 / Expected: 모두 PASS. **알려진 실패 구간이 여기서 끝난다**: `test_loop.py::test_full_loop` · `test_web_loop.py`도 PASS여야 한다.
- [ ] **Step 5: Commit** `feat(service_bridge): DB 작업 모드를 central에 맞추는 RunModeSender, CentralWatch 지금 boot_id (로드맵 #9, (가-2))`

### Task 9: 웹 API · `work_state` · 정지 중 주문 거절 · 고객 안내

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/app.py` (`create_app` `:124-132`, 스냅샷 `:135-151`, 티커 `:187-202`, `lifespan` bind `:206-224`, `post_order` `:243-249`, 관리 명령 API `:284-312` 옆에 새 경로)
- Modify: `pc/service_bridge/service_bridge/core/snapshot.py:50-81`
- Modify: `pc/service_bridge/service_bridge/core/intake.py` (`_replay_or_conflict` `:151-166` 옆에 공개 함수)
- Modify: `pc/service_bridge/service_bridge/main.py:23-45`
- Modify: `docs/설계/인터페이스_명세.md` 3.1 (`POST /api/admin/run_mode` 줄, `work_state` 상태 줄과 `data` 줄)
- Test: `pc/service_bridge/test/test_web.py` (틀 `_make_client` `:35-43`), `work_state` · `admin_snapshot` · `customer_snapshot`을 부르는 다른 시험(`grep -ln "work_state(\|admin_snapshot(\|customer_snapshot(" pc/service_bridge/test`)

**Interfaces:**
- Consumes: Task 7의 `set_run_mode`, `RunModeView`, `INITIAL_VIEW`, `RUN_MODES`. Task 8의 `BridgeNode(on_run_mode=…)`, `wake_run_mode()`. PR-2의 `current_account(conn, id, ADMIN_ROLES)`, `check_key`, `BUSY_ERRORS`, `LatestBox`.
- Produces:
  - `create_app(pool, dsn, mode, wake_dispatch, wake_commands=lambda: None, wake_run_mode: Callable[[], None] = lambda: None) -> FastAPI`. `app.state.run_mode = LatestBox(INITIAL_VIEW)` — 브리지가 DB에서 읽은 마지막 값(설계 4.5). 못 읽었으면 `PAUSE`.
  - `snapshot.SERVICE_PAUSED_NOTICE = {"kind": "SERVICE_PAUSED", "message": "운영 준비 중입니다."}`, `snapshot.customer_notice(mode: str, run_mode: str) -> dict | None`(TEST → 지금의 `MAINTENANCE` dict, 아니고 `PAUSE` → `SERVICE_PAUSED_NOTICE`, 아니면 None).
  - `snapshot.customer_snapshot(conn, account_id, mode, run_mode: str)`, `snapshot.work_state(mode, central, run_mode: RunModeView) -> {"system_mode", "central", "run_mode", "run_mode_applied"}`, `snapshot.admin_snapshot(conn, mode, robots, central, run_mode: RunModeView)`.
  - `intake.find_replay(conn, req: OrderRequest, idem_key: str) -> PlaceOk | PlaceError | None` — 자기 트랜잭션에서 `_replay_or_conflict`만(쓰지 않음).
  - `POST /api/admin/run_mode`: 본문 모델 `_RunModeBody(account_id: int, mode: str)`(strict, `extra="forbid"`). 순서: 키(`check_key`) → `mode not in RUN_MODES`면 400 `BAD_REQUEST` "mode는 RUN · PAUSE 중 하나" (`detail={"mode": …}`) → 계정 · 역할 → `set_run_mode` → `BUSY_ERRORS`면 503 `BUSY` + `Retry-After: 1`. 202 본문 `{"run_mode", "changed", "applied"}`, `applied = not out.changed and app.state.run_mode.latest() == RunModeView(out.run_mode, True)`. 다시 온 요청이 아니면 `wake_run_mode()`.
  - `post_order`: `MAINTENANCE` 검사 바로 뒤, `app.state.run_mode.latest().run_mode != "RUN"`이면 — 키가 있으면 `find_replay`를 먼저 보고 찾으면 그 답(202 처음 답 또는 409), 없으면 503 `SERVICE_PAUSED` "운영 준비 중입니다."(**판정**: 설계 "같은 자리"를 지키되 같은 키 재요청은 처음 답, Review Focus 2, 2026-12-03 사용자 결정 (가) · 설계 4.5).
  - 티커: `run_mode` 상자 판이 바뀌면 관리자에게 `work_state`. `customer_notice(mode, 새 값)`이 지난번 보낸 것과 다르면 모든 고객에게 `customer_notice`(None이면 `{"kind": "", "message": ""}`로 지움, Task 1 명세). central 상자가 바뀔 때의 `work_state`도 네 칸.
  - `main.build`: `on_run_mode(run_mode, applied)` → `app.state.run_mode.put(RunModeView(run_mode, applied))`, `create_app(…, wake_run_mode=node.wake_run_mode)`.

- [ ] **Step 1: 실패하는 시험을 쓴다** (`_make_client`는 앱을 만든 뒤 `app.state.run_mode.put(RunModeView("RUN", True))` — 설계 G5 "시험 틀은 RUN". 계정은 `seeded`)
  - `test_run_mode_needs_admin` — tester → 403 `NOT_ADMIN`, 없는 계정 → 404.
  - `test_run_mode_rejects_stop_and_bad_key` — `"STOP"` · `"pause"` → 400 `BAD_REQUEST`, 키 없음 · `"abc"` → 400.
  - `test_run_mode_accepted_and_replayed` — 202 `{"run_mode": "PAUSE", "changed": True, "applied": False}`, `wake_run_mode` 1번. 같은 키 다시 → 같은 본문, 깨우기 그대로 1번.
  - `test_run_mode_same_value_reports_applied` — 상자 `RunModeView("RUN", True)`에서 `RUN` → `{"run_mode": "RUN", "changed": False, "applied": True}`.
  - `test_run_mode_conflict` — 같은 키 다른 `mode` → 409 `IDEMPOTENCY_CONFLICT`.
  - `test_run_mode_busy` — PR-2 `test_admin_command_busy_is_503`과 같은 방법(`monkeypatch.setattr(app_mod, "set_run_mode", …)`이 `psycopg.errors.LockNotAvailable`을 던짐. 그래서 `app.py`는 `set_run_mode`를 모듈 이름으로 import) → 503 `BUSY`, `Retry-After: 1`.
  - `test_run_mode_in_test_mode_is_accepted` (`client_test_mode`) — 202.
  - `test_order_paused_is_503` — 상자 `PAUSE` → `POST /api/orders` 503 `{"code": "SERVICE_PAUSED", "message": "운영 준비 중입니다."}`, 상자 `RUN` → 202.
  - `test_order_test_mode_and_paused_is_maintenance` — `client_test_mode` + 상자 `PAUSE` → 503 `MAINTENANCE`.
  - `test_order_replay_after_pause_returns_first_answer` (Review Focus 2) — `RUN`에서 키 k로 202 → 상자 `PAUSE` → 같은 k · 같은 본문 → 202, 같은 `order_id`. 새 키 → 503 `SERVICE_PAUSED`.
  - `test_order_before_bridge_reads_is_paused` — 상자를 넣지 않은 앱 → 주문 503 `SERVICE_PAUSED`.
  - `test_customer_notice_table` — `customer_notice` 네 경우: `("NORMAL","RUN")` None, `("NORMAL","PAUSE")` `SERVICE_PAUSED_NOTICE`, `("TEST","RUN")` · `("TEST","PAUSE")` `{"kind": "MAINTENANCE", "message": "점검 중"}`. 고객 스냅샷 `notice`도 같음.
  - `test_customer_ws_notice_on_pause_and_clear_on_run` — 고객 WS 연결 → 상자 `PAUSE` → `customer_notice` `SERVICE_PAUSED_NOTICE` → 상자 `RUN` → `{"kind": "", "message": ""}` → `RunModeView("RUN", False)`로 반영 여부만 바뀜 → 고객 메시지 없음(0.5 s).
  - `test_run_mode_change_in_test_mode_keeps_maintenance` (Review Focus 3) — `client_test_mode` 고객 WS → 상자 `PAUSE` · `RUN` → 고객 `customer_notice` 0건(1 s).
  - `test_admin_work_state_has_run_mode` — 관리자 스냅샷 `work_state == {"system_mode": "NORMAL", "central": "LOST", "run_mode": "RUN", "run_mode_applied": True}`, 상자 `RunModeView("PAUSE", False)` → WS `work_state`의 두 칸.
- [ ] **Step 2: 실패 확인** — `… -m pytest pc/service_bridge/test/test_web.py -q -p no:cacheprovider` / Expected: FAIL(`404` · `KeyError: 'run_mode'` 등).
- [ ] **Step 3: 구현** — Interfaces대로. 명세 3.1: 표에 `| POST /api/admin/run_mode | HTTP, Idempotency-Key (같은 키면 처음 답) | 작업 모드 RUN · PAUSE (ADMIN · DEV). 202 {run_mode, changed, applied}. STOP · 그 밖 400, 같은 키 다른 본문 409, 잠금 대기 503 BUSY. 결과는 work_state의 run_mode_applied (로드맵 #9) |`, 상태 줄 `work_state` 내용에서 "작업 모드"를 정해진 칸으로, `data` 줄을 `{system_mode, central, run_mode, run_mode_applied}`와 뜻(`run_mode`: 브리지가 DB에서 읽은 값, `run_mode_applied`: 지금 central `boot_id`가 그 값을 받음)으로. 8장 v0.6 줄에 이 내용을 더한다(같은 브랜치라 줄 하나로).
- [ ] **Step 4: 통과 확인** — 다시 빌드 뒤 브리지 전체 / Expected: 모두 PASS(`test_web_loop.py` 포함, 브리지가 seed `RUN`을 읽어 주문 202).
- [ ] **Step 5: 스테이징 → (컨트롤러가 커밋 전 검토) → 커밋** `feat(service_bridge): 작업 모드 API POST /api/admin/run_mode, work_state 칸, 정지 중 주문 503 SERVICE_PAUSED · 고객 안내 (로드맵 #9)`

### Task 10: 관리자 버튼 · 고객 안내 화면

**Files:**
- Modify: `pc/service_bridge/service_bridge/web/static/common/words.js` (`rejectMessage` `:83-110`, `MAINTENANCE_TEXT` · `noticeText` `:112-118`)
- Modify: `pc/service_bridge/service_bridge/web/static/common/live.js:67-78` 옆, `common/demo.js:50-53` 옆
- Modify: `pc/service_bridge/service_bridge/web/static/customer/state.js` (`canOrder` `:111-113`, 거절 반영 `:172-175`)
- Modify: `pc/service_bridge/service_bridge/web/static/admin/index.html:20`, `admin/state.js:9-30`, `admin/app.js`(그리기 `:99-…`)
- Test: `pc/service_bridge/service_bridge/web/static/test/admin.test.js`, `customer.test.js`, `words.test.js`

**Interfaces:**
- Consumes: Task 9의 API · `work_state` 칸 · `customer_notice` 모양 · 503 `SERVICE_PAUSED`.
- Produces:
  - `words.js`: `SERVICE_PAUSED_TEXT = "운영 준비 중입니다."`, `RUN_MODE_BUTTON = { RUN: "서비스 정지", PAUSE: "작업 시작" }`(지금 값 → 버튼 글), `PAUSE_CONFIRM_TEXT`, `noticeText`가 `SERVICE_PAUSED`면 `SERVICE_PAUSED_TEXT`, `rejectMessage(503, {code: "SERVICE_PAUSED"})` → `{ text: SERVICE_PAUSED_TEXT, action: "paused" }`.
  - `PAUSE_CONFIRM_TEXT = "Pode에 배정된 운반 건까지 마치고 멈춥니다. 멈춘 동안 새 주문은 받지 않고, 고객 화면에 \"운영 준비 중입니다.\"가 보입니다."` (**판정**: 설계 4.5의 "주문 접수는 계속 받습니다."는 6장 6번 결정과 반대라 이 글로 바꿈. 사용자 확인 대상)
  - source: `postRunMode(body, key) -> {status, body}`(live: `POST /api/admin/run_mode`, 망 오류는 `{status: 0, body: null}`. demo: 기본 404).
  - `admin/state.js`: `initialState()`에 `runMode: null, runModeApplied: false`. 스냅샷 · `work_state`가 `run_mode` · `run_mode_applied`를 읽음(칸이 없으면 지난 값). `runModeButton(s) -> {label, mode, confirm} | null`(`runMode`가 null이면 null = 버튼 끔), `runModeBadge(s) -> {text, tone} | null`, `runModeRequest(s, confirmFn) -> {mode} | null`(확인이 필요한데 `confirmFn(PAUSE_CONFIRM_TEXT)`가 false면 null), `applyRunModeReply(s, status, body)`(202면 `runMode` · `runModeApplied`를 본문 값으로, 그 밖은 `runModeError`에 사람 말).
  - `customer/state.js`: `canOrder`는 `notice.kind`가 `MAINTENANCE` · `SERVICE_PAUSED`면 false. 거절 `action === "paused"`면 `notice = {kind: "SERVICE_PAUSED", message: SERVICE_PAUSED_TEXT}`.
  - `admin/index.html:20`: `<button id="run-mode" class="btn-pause" type="button" disabled>서비스 정지</button>`. `app.js`는 누를 때마다 새 키(`makeUuid`), `window.confirm`을 `confirmFn`으로, 보내기 실패면 버튼 옆에 `runModeError`와 "다시 누르세요". central `LOST`여도 켬.

- [ ] **Step 1: 실패하는 시험을 쓴다**
  - `admin.test.js`: `admin: 작업 모드 버튼 글` — `work_state` `RUN` → `{label: "서비스 정지", mode: "PAUSE", confirm: true}`, `PAUSE` → `{label: "작업 시작", mode: "RUN", confirm: false}`, 칸 없음 → null. `admin: 정지 배지 · 반영 대기` — (`PAUSE`, true) → 글 `"서비스 정지"`, (`PAUSE`, false) → `"서비스 정지 · central 반영 대기"`, (`RUN`, false) → `"central 반영 대기"`, (`RUN`, true) → null. `admin: 확인 창 취소면 요청 없음` — `runModeRequest(s(RUN), () => false) === null`, `() => true` → `{mode: "PAUSE"}`, `s(PAUSE)`는 `confirmFn`을 부르지 않고 `{mode: "RUN"}`. `admin: 202 답이 버튼을 바꿈` — `applyRunModeReply(s, 202, {run_mode: "PAUSE", changed: true, applied: false})` 뒤 버튼 `작업 시작`.
  - `customer.test.js`: `customer: 운영 준비 중 안내` — `customer_notice` `{kind: "SERVICE_PAUSED", message: "운영 준비 중입니다."}` → `noticeText(s.notice) === "운영 준비 중입니다."`, `canOrder` false. `customer: 빈 안내는 지움` — 뒤이어 `{kind: "", message: ""}` → `s.notice === null`. `customer: 주문 503 SERVICE_PAUSED` — 거절 반영 뒤 `notice.kind === "SERVICE_PAUSED"`.
  - `words.test.js`: `rejectMessage(503, {code: "SERVICE_PAUSED"})` → `{text: "운영 준비 중입니다.", action: "paused"}`.
- [ ] **Step 2: 실패 확인** — `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` / Expected: `실패:` 줄이 있음.
- [ ] **Step 3: 구현** — Interfaces대로. 옛 글 "서비스 일시 정지"가 `web/static`에 남지 않게(`grep -rn "일시 정지" pc/service_bridge/service_bridge/web/static` 빈 결과). 스토리보드 도구의 같은 용어는 #14(설계 4.5).
- [ ] **Step 4: 통과 확인** — 같은 명령 / Expected: `결과: 통과 N · 실패 0` (N = Task 5 때 수 + 새 시험).
- [ ] **Step 5: Commit** `feat(web): 관리자 [작업 시작 · 서비스 정지] 버튼 · 반영 배지, 고객 "운영 준비 중입니다." 안내 (로드맵 #9)`

### Task 11: 문서 · S5 · S6 · 전체 시험

**Files:**
- Modify: `docs/설계/인터페이스_명세.md` (3.2 `/central/set_run_mode` 줄 139행 근처, 4.2 "`SetRunMode.srv`는 0.6 그대로" 318행 근처, 5장 서비스 정지 줄 616행 근처의 "지금 central은 `MODE_RUN` 고정" 지움, 3.2 central 단계 문단에 (가-2))
- Modify: `docs/설계/통신_규칙.md` (IR-70에 "작업 모드를 한 번 받음", 변경 이력)
- Modify: `docs/설계/설계_검토_사항.md` (Q-07 "남은 것"에서 `work_state`의 작업 모드 칸을 지움)
- Modify: `docs/설계/주문_흐름_1차_인터페이스.md:297`, `docs/설계/백엔드_검토_목록.md` (255행 "(2.1 표 9번)", 467 · 470행에 `SERVICE_PAUSED`)
- Modify: `docs/superpowers/specs/2026-12-02-sprint5-admin-commands-design.md` 4.9(`:312` 근처, F-15 문장) — PR-2에서 이미 고쳤으면 건드리지 않음
- Modify: `reports/스프린트_5회차/주문-운영-로드맵.md` (버전 줄 다음 번호, C 표 `central_node.py:183` · 상태, 3장 #9 행, 4장 #9 답, 변경 이력)
- Modify: `docs/개발_규칙.md:132,138` (대역이 `SetRunMode`를 보냄, seed 없이 만든 DB는 `PAUSE`라 먼저 [작업 시작]), `docs/1차_연동_실행_안내.html`(같은 안내 한 줄), `pc/service_bridge/README.md`(관리 명령 절 옆 `## 작업 모드 (로드맵 #9)`: API · 보내기 규칙 · 화면 · seed `RUN`)

**Interfaces:**
- Consumes: Task 1 ~ 10 전부. 문서 문장은 설계 4.7 표의 "바꿀 것" 칸 그대로.

- [ ] **Step 1: 문서를 고친다** (설계 4.7의 "문서 단계" 줄 전부). 기능 목록(SCR-16 · SCR-03 · COM-06)은 Google 시트가 원본이라 파일을 고치지 않고 PR 설명 메모에 시트 수정 요청을 적는다.
- [ ] **Step 2: 전체 시험** — central · fleet_manager 연결 시험 · 브리지 · DB · 화면(Global Constraints, 하나씩) / Expected: 모두 PASS(알려진 실패 구간은 끝났으므로 `test_loop.py` · `test_web_loop.py`도 PASS).
- [ ] **Step 3: 가짜 시나리오** — `tools/sim/run_scenarios.sh -d 81 build/out_scenarios` / Expected: 11/11 PASS.
- [ ] **Step 4: central 재시작 S1 ~ S6 (사용자가 돌림, docker)** — `IPONIC_WS=/home/ane/dev_ws/roscamp-repo-2-run-mode tools/net/test_central_restart.sh build/out_central_restart` (약 6분, `timeout 900`으로 감쌈) / Expected: `S1 통과` ~ `S6 통과`, `전체 통과`, 종료 코드 0. DB 컨테이너가 없으면 띄우지 않고 사용자에게 알린다.
- [ ] **Step 5: 남은 프로세스 확인** — `pgrep -af "service_bridge.main|central/central|fastdds discovery|board_trips_stub"` / Expected: 빈 결과(있으면 PID로 끈다).
- [ ] **Step 6: PR 설명 메모를 보고에 남긴다** (PR은 만들지 않음): `SetRunMode.srv` 주석(`interfaces/` 공동, 해시 같음), `test_report_not_ready_connected.py`(fleet_manager 폴더), 공동 원본 문서 수정 목록, #13 권한 표에 `run_state`, 시트 수정 요청, 마감 관련은 #12(6장 4번), "seed 없이 만든 DB는 [작업 시작] 전까지 배정 · 주문이 멈춤".
- [ ] **Step 7: 스테이징 → (컨트롤러가 커밋 전 검토) → 커밋** `docs: #9 서비스 시작 · 정지 반영 (명세 · IR-70 · Q-07 · 로드맵 · 실행 안내)`
