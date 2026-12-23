# 비상정지 estop 노드(`feat/e-stop-node`) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 새 패키지 `pc/estop`에 estop 노드 · 대역 · 시험을 만들고, 대역 선택 인자와 `estop_required` 전달(`pc.launch.py` → `fakes.launch.py` → 로봇 노드)을 더하고, 5차 통합 시험용 실행 파일(ES-10)을 만든다.

**Architecture:** 판단은 ROS를 모르는 순수 모듈(`state.py`: 상태 파일 · `stamp` 규칙 · 정지 · 해제, `http_api.py`: 정지 전용 HTTP)에 두고, `estop_node.py`는 contract 이름으로 토픽 · 서비스를 열어 그 모듈을 부르기만 한다. 그래야 판단 시험이 ROS 없이 CI `pytest` 작업에서 돈다. 대역(`estop_stub.py`)은 별도 실행 파일이다. 실제 실행에는 발행기를 하나만 쓴다(대역과 실제 노드를 함께 띄우지 않음).

**Tech Stack:** Python 3.12 · rclpy(ament_python) · 표준 라이브러리 `http.server`(HTTP) · pytest · launch.

**Spec:** `docs/superpowers/specs/2026-12-15-sprint7-estop-design.md` v0.2 (1 · 2 · 3장, 4-3의 estop 노드 쪽, 7장 ES-10 문단, 9장 차례 3, 10장 "estop 노드" 줄과 v0.2 시험 셋)

**기준 커밋:** `dev` `98aba33`(시험 모드 병합. 옛 시험 모드 worktree와 코드 내용이 같은 `cbc8583`). 이 계획의 줄 번호는 `98aba33` 기준이다. 읽기: `git -C /home/ane/dev_ws/roscamp-work show 98aba33:<경로>`.

**브랜치:** `feat/e-stop-node` (PR #82와 #73 병합 뒤 `origin/dev`에서). worktree는 `/home/ane/dev_ws/roscamp-work` 하나만 쓰고 브랜치를 바꿔 가며 작업한다(빌드 링크 `~/iponic_ws/src/roscamp-repo-2`가 그곳을 가리킴). **리뷰어:** 박정욱 님(sim · launch 담당: Task 6 launch 변경 · ES-10 실행 파일 확인, F-42 (다)). `ci-ros` 라벨은 사용자가 붙임(에이전트는 붙이지 않음). `feat/e-stop-core-fleet`은 이 PR 뒤에 병합한다(12-17 사용자 결정 1).

**결정 표기:** "12-17 사용자 결정 N"은 이 계획의 codex 검토 뒤 사용자가 정한 결정 1 ~ 6이다. 꾸밈 없는 "결정 1 묶음"(락 길) · "2차 결정 N"은 설계 문서의 결정(2차 토의 5장, 12-16)이다.

**계획 판:** v0.2 (2026-12-17)

## Global Constraints

- contract는 `"1.10"` 그대로이고 판을 올리지 않는다. 이 PR은 인터페이스(이름 · 타입 · 칸)를 바꾸지 않는다. 이름 · QoS는 코드에 적지 않고 `contract.name("estop")` · `contract.name("estop_release")` · `contract.qos("estop")`로 읽는다(IR-01). 명세 · 통신 규칙은 이 PR에서 고치지 않는다.
- `/safety/set_lock`은 결정 1 묶음(설계의 락 길)이라 이 PR에서 열지 않는다(끝 메모). estop 노드의 서비스는 `/safety/release` 하나다.
- `EStop.stamp`는 값이 바뀔 때마다 앞 값보다 크다(같거나 작으면 앞 값 + 1 ns). 저장한 값을 읽지 못한 `BOOT` 시작만 지금 시각(contract `EStop.msg` 주석, 설계 3장). 값은 ROS `Time`으로 나타낼 수 있어야 한다: `1 <= stamp_ns <= MAX_STAMP_NS`(`sec`이 int32 최대).
- 해제는 지금 값이 `active=true`이고 `stamp`가 같을 때만. 이미 풀렸거나 새 정지면 `accepted=false`, `reason="INVALID_REQUEST"`(새 사유 코드 없음). 같은 `request_id`는 **처음 답의 네 칸**(`accepted` · `reason` · `request_id` · `detail`)을 그대로 돌려준다(IR-20 · IR-21). 저장 실패 답도 처음 답이라 굳는다(고치려면 새 `request_id`).
- 저장이 끝났다는 기준: 임시 파일 쓰기 + `fsync` → `os.replace` → 부모 폴더 `fsync`. 그 셋이 모두 끝나야 "저장됨". **저장이 어디서든 실패하면 상태 파일을 지운다**(`invalidate`). 다음 켬은 파일이 없으니 `BOOT` 정지다. 그래서 오래된 `active=false`나 반쯤 바뀐 파일이 남아 재시작으로 정지가 풀리지 않는다. 지우기도 실패하면 로그만 남긴다(한계, 문서에 적음).
- HTTP는 정지만 받는다(`POST /estop`). 해제 · 락 길은 HTTP로 열지 않는다. 다른 출처의 화면이 부르므로 CORS 머리를 낸다. `/estop` 이외 경로는 모든 메서드에 404, `/estop`의 `POST` · `OPTIONS` 이외 메서드(표준에 없는 이름 포함)는 405. 모든 답에 CORS 머리.
- 정지는 상태 파일에 먼저 쓰고(원자적) 그다음 `/safety/estop`을 낸다. 켜질 때 파일을 읽지 못하면(없음 · 깨짐 · 값이 틀림) `active=true` `source=BOOT`로 시작한다. 판정 → 저장 → 메모리 → 발행은 잠금 하나 안에서 이어서 한다. 잠금 안의 일은 그것뿐이고 대기 한도는 두지 않는다(저장이 느리면 그만큼 정지 HTTP가 기다림, (계획 판단)).
- estop 노드는 실제 시계(`time.time_ns`)를 쓴다. 시뮬 시계(`use_sim_time`)를 따르지 않는다.
- 시험은 상태 파일을 늘 임시 경로로 준다. 실제 `~/.ros/estop_state.json`을 건드리는 시험은 없다. ES-10 · 손 확인 명령도 실행마다 임시 상태 파일을 명시한다.
- 순수 모듈(`state.py` · `http_api.py`)과 순수 시험은 `rclpy` · `fleet_interfaces`를 가져오지 않는다(CI `pytest` 작업은 ROS가 없음). ROS가 필요한 시험은 모듈 맨 위에서 `pytest.importorskip("rclpy")`로 건너뛴다. 공용 `conftest.py`는 ROS를 맨 위에서 가져오지 않고, ROS fixture는 함수 안에서 `pytest.importorskip`을 부른다.
- 짧은 교육 프로젝트다. 설계에 없는 장치를 더하지 않는다. 설계가 비운 곳에서 고른 것은 "(계획 판단)"으로 표시했다.
- 빌드: `cd ~/iponic_ws && colcon build --packages-select estop`(`--symlink-install` 쓰지 않음). 실시간 ROS 시험: `ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DISCOVERY_SERVER` 해제. 도메인 6은 쓰지 않음.
- ruff: `uvx "ruff==0.17.6" check <파일>`. 시험 예시도 한 줄에 문장 하나(E702 · E701). 화면 글은 없다(로그 · 코드 주석은 한국어).
- 커밋: 경로를 적어 `git add`(`git add -A` · `commit -a` 금지). 끝 줄 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. `docs/설계/*` · `docs/superpowers/*` · `interfaces/*`를 만지는 커밋은 컨트롤러가 훅(spec-reviewer · decision-scout → `--mark`)을 거쳐 한다. 이 PR의 코드 Task는 그 경로를 만지지 않는다.
- `dev` 병합은 PR merge commit으로만. push · PR 만들기는 사용자 확인 뒤에.

## Review Focus

1. 상태 파일이 비었거나 반쯤 쓰였거나(전원 차단 · 디스크 가득) 칸 값이 틀렸음(버전 `true` · 시각이 ROS 범위 밖 포함), 또는 쓰기가 실패함 → 노드는 풀린 채 시작하지 않는다. 읽지 못하면 `BOOT` 정지이고, **정지 저장이 실패해도 정지는 나가며 파일은 지워져 재시작해도 정지다.** 교체 뒤(폴더 `fsync`) 실패한 해제도 파일이 지워져 풀린 채 남지 않는다. (Task 1 `test_corrupt_file_starts_boot_stop` · `test_save_order_and_dir_fsync`, Task 2 `test_stop_save_failure_then_restart_is_stop` · `test_release_save_fails_after_replace_restart_is_stop`)
2. 시계가 같은 값이거나 뒤로 감(NTP 조정) → 정지마다 `stamp`가 달라야 해제가 그 정지 하나만 가리킨다. (Task 2 `test_stamp_unique_on_clock_back`)
3. 앞 정지의 해제 요청이 다시 오거나(같은 키 · 새 키), 해제 답이 사라진 뒤 노드가 다시 켜져 같은 키가 옴 → 새 정지는 풀리지 않는다. 같은 키는 처음 답의 네 칸을 그대로 받는다. (Task 2 `test_release_bound_to_stamp` · `test_first_reply_four_fields_kept_across_new_stop` · `test_release_replay_after_restart`)
4. 브라우저가 보내는 것: 본문 없음 · 깨진 JSON · 느리게 오다 멈춘 본문 · 모르는 `source`, 미리 보내기(`OPTIONS`), `GET /estop` · `POST /release` 같은 정지가 아닌 길 → 정지는 늘 받고(`source`는 `ADMIN`으로 맞춤), 정지가 아닌 길은 정지 중에도 아무것도 바꾸지 못한다. 정지를 두 번 눌러도 값이 바뀌지 않는다. (Task 2 `test_stop_is_idempotent_while_active`, Task 3 `test_http_*`)
5. 해제 저장 중에 정지가 들어오거나, 정지 처리 중에 노드가 꺼짐 → 파일 · 메모리 · 마지막 발행이 늘 같고, 꺼질 때 진행 중 요청이 끝난 뒤에 발행기가 정리된다. (Task 2 `test_stop_waits_for_release_save_and_ends_consistent`, Task 3 `test_close_waits_for_inflight_stop`)
6. 대역이 실제 estop 노드와 같은 실행에 뜸 → LATCHED 값이 `active=false`로 덮여 진짜 정지가 사라질 수 있다. 대역은 다른 발행자가 보이면 뜨지 않고, 그때 `/safety/estop` 발행자는 실제 노드 하나뿐이다. (Task 5 `test_stub_refuses_when_estop_node_publishes`)
7. `estop_required`가 launch를 지나다 사라짐(인자만 받고 로봇 노드에 안 내림) → 로봇이 정지를 무시하는 실행이 생긴다. launch가 만드는 가짜 Pode · 작업셀 · 팔 노드가 실제로 받는 파라미터 파일에서 값을 읽어 확인한다. (Task 6 `test_fakes_launch_hands_estop_required_to_every_robot_node`)

## 외부 인터페이스 (`feat/e-stop-core-fleet` · `feat/e-stop-bridge-web` 계획이 기대는 것)

| 무엇 | 정확한 값 |
|---|---|
| 토픽 | `/safety/estop` · `fleet_interfaces/msg/EStop`(`active` · `source` · `stamp`) · QoS `LATCHED`(reliable · transient_local · depth 1). 켜질 때 저장한 값을 같은 `stamp`로 한 번 낸다. 값이 바뀔 때마다 낸다. 주기 발행은 없다(늦게 붙은 구독자는 LATCHED로 받음) |
| 서비스 | `/safety/release` · `fleet_interfaces/srv/EStopRelease`(요청 `request_id` · `stamp`, 답 `accepted` · `reason` · `request_id` · `detail`). 성공 `accepted=true`, `reason=""`, `detail=""`. 거절 `accepted=false`, `reason="INVALID_REQUEST"`, `detail`은 `not in estop` · `stamp mismatch` · `request_id required` · `invalid stamp`(`nanosec`이 10^9 이상이거나 `sec`이 범위 밖) · `state save failed` 다섯 중 하나. `request_id`는 늘 요청 값을 되돌림 |
| HTTP | `POST http://<estop PC>:<http_port>/estop`, 본문 `{"source": "ADMIN"}`(없거나 깨져도 정지는 받음). 성공 200 `{"active": true, "source": "ADMIN", "stamp": {"sec": 1765950000, "nanosec": 123456789}, "already_active": false}`. 이미 정지 중이면 200 + `already_active: true`(값 · 발행 그대로). `/estop` 이외 경로는 모든 메서드에 404, `/estop`의 `POST` · `OPTIONS` 이외는 405(`Allow: POST, OPTIONS`). 모든 답(404 · 405 포함)에 `Access-Control-Allow-Origin: *`. `OPTIONS /estop`은 204 + `Allow-Methods: POST, OPTIONS` · `Allow-Headers: Content-Type`. HTTP 200은 "정지 요청을 받음"이지 "로봇이 멈춤"이 아니다 |
| 노드 파라미터 | `state_file`(기본 `~/.ros/estop_state.json`), `http_host`(기본 `0.0.0.0`), `http_port`(기본 **`8100`**, 0이면 빈 포트. 브리지 8000 · 로그 서버 8090 · 시험 8097과 겹치지 않음). 화면 · 브리지가 이 주소를 아는 설정은 ROS 파라미터 `estop_url`(예 `-p estop_url:=http://<PC>:8100/estop`)로 통일(12-17 사용자 결정 4). 받는 쪽은 `feat/e-stop-bridge-web` |
| 상태 파일 | JSON 한 객체 `{"version": 1, "active": true, "source": "ADMIN", "stamp_ns": 1765950000123456789}`. `version`은 정수 1(`true` 불가), `source`는 `ADMIN` · `TABLET` · `BOOT`, `stamp_ns`는 `1`부터 `MAX_STAMP_NS`까지 정수. 끝 확인 스크립트가 `active`를 읽는다(설계 9장 시험 5 끝 확인 3번). 저장이 실패하면 파일이 없다 |
| 실행 파일 | `ros2 run estop estop_node`, `ros2 run estop estop_stub`(`active=false`를 한 번 내는 LATCHED 발행기, 실제 노드와 같은 실행에 띄우지 않음) |
| launch 인자 | `estop_stub`(대역을 띄움, 기본 `false`), `estop_required`(로봇 노드 파라미터, 기본 `false`). `pc.launch.py` · `fakes.launch.py` · `gz.launch.py`가 받고 `run_scenarios.sh`가 넘긴다. 기본값을 `true`로 바꾸는 것은 `feat/e-stop-core-fleet`(로봇이 값을 읽기 시작할 때) |
| 열지 않는 것 | `/safety/set_lock`(결정 1 묶음). ES-10 그래프 검사는 `--skip estop_set_lock`으로 한다 |

---

### Task 0 (컨트롤러): 브랜치와 문서

- [ ] `git -C /home/ane/dev_ws/roscamp-work fetch origin` 뒤 **같은 참조 `origin/dev`에서** 확인한다: `git show origin/dev:interfaces/fleet_interfaces/contract.yaml | grep -n '^version'`이 `"1.10"`, `git ls-tree origin/dev interfaces/fleet_interfaces/msg/EStop.msg interfaces/fleet_interfaces/srv/EStopRelease.srv`에 둘 다 나오고, `git log origin/dev --merges --oneline | grep -E '#(73|82)'`에 두 병합 커밋이 나온다(시험 모드 병합 `98aba33`이 포함되는지 `git merge-base --is-ancestor 98aba33 origin/dev`도). 하나라도 아니면 이 PR을 시작하지 않는다.
- [ ] `git switch -c feat/e-stop-node origin/dev`(worktree `/home/ane/dev_ws/roscamp-work`). 마감 보완 PR 1이 먼저 병합됐으면 `origin/dev`를 다시 받는다. 이 PR은 마감 보완 PR이 만지는 브리지 · 화면 파일을 만지지 않는다. 겹칠 수 있는 곳은 Task 6의 `pc.launch.py` · `run_scenarios.sh`와 Task 8의 `ci.yml` · `run_ros_local.sh` · `docs/CI_안내.md`뿐이라 그때 줄 번호를 다시 본다.
- [ ] 본 checkout의 설계(`2026-12-15-sprint7-estop-design.md` v0.2)와 이 계획을 브랜치에 옮긴다. spec-reviewer · decision-scout → 사용자 확인 → `--mark` → 커밋 `docs: 비상정지 estop 노드 구현 계획 v0.2`. 명세 판 올리기 없음(인터페이스 변경 없음).
- [ ] `~/iponic_ws/src/roscamp-repo-2`가 `/home/ane/dev_ws/roscamp-work`를 가리키는지 확인한다(`readlink -f`). 그다음 `cd ~/iponic_ws && colcon build --packages-select fleet_interfaces`로 1.10 형을 받는다.

### Task 1: 패키지 뼈대, 상태 파일, `stamp` 규칙, 켜질 때 값

**Files:**
- Create: `pc/estop/package.xml`, `pc/estop/setup.py`, `pc/estop/setup.cfg`, `pc/estop/resource/estop`(빈 파일), `pc/estop/estop/__init__.py`(빈 파일)
- Create: `pc/estop/estop/state.py`
- Test: `pc/estop/test/conftest.py`, `pc/estop/test/test_state.py`

(뼈대는 `pc/central/{package.xml,setup.py,setup.cfg,resource}`를 따른다.)

**Interfaces:**
- Produces(`estop/state.py`, ROS 없음):
  - `SOURCES = ("ADMIN", "TABLET", "BOOT")`, `REPLY_CACHE_SIZE = 32`, `DEFAULT_STATE_FILE = "~/.ros/estop_state.json"`, `MAX_STAMP_NS = (2**31 - 1) * 10**9 + 999_999_999`
  - `@dataclass(frozen=True) EStopValue(active: bool, source: str, stamp_ns: int)`
  - `stamp_after(prev_ns: int | None, now_ns: int) -> int`
  - `ns_from_time(sec: int, nanosec: int) -> int | None` — `0 <= sec <= 2**31 - 1`이고 `0 <= nanosec < 10**9`일 때만 `sec * 10**9 + nanosec`, 아니면 `None`(정규가 아닌 `Time`).
  - `StateFile(path)`: `load() -> EStopValue | None`(없음 · 깨짐이면 `None`), `save(value) -> None`(OSError를 올림), `invalidate() -> bool`(파일을 지움, 지웠거나 원래 없으면 `True`). 폴더 동기화는 `_fsync_dir()`로 따로 둔다(시험이 바꿔 끼움).
  - `EStopCore(store: StateFile, clock_ns: Callable[[], int], publish: Callable[[EStopValue], None], log: Callable[[str], None] | None = None)`: `start() -> EStopValue`, `value` 속성. 정지 · 해제 메서드는 Task 2.
- Produces(`test/conftest.py`): fixture `make_core(clock=None, path=None) -> (EStopCore, published)`. `published`는 `list`의 하위 클래스로, 발행 순간 **디스크에 있던 값**을 `published.disk`(리스트, `StateFile.load()` 결과)에 나란히 쌓는다. 기본 시계 `lambda: 1_000`, 기본 경로 `tmp_path / "estop_state.json"`, `log`는 버림.
- `package.xml`: `rclpy` · `fleet_interfaces` · `fleet_core` · `builtin_interfaces` · `ament_index_python` exec_depend, test_depend `python3-pytest` · `launch` · `launch_ros`(`iponic_bringup`은 적지 않음: `iponic_bringup`이 `estop`을 쓰므로 순환). 빌드 형 `ament_python`. `setup.py`는 `tests_require=['pytest']`를 central과 같이 둬서 colcon이 pytest를 고르게 한다. 진입점은 이 Task에서 비워 두고 Task 4 · 5가 `estop_node` · `estop_stub`을 더한다. `setup.cfg`의 `script_dir=$base/lib/estop`.

- [ ] **Step 1: 실패하는 시험** (`test_state.py`)

```python
def test_stamp_after():
    assert stamp_after(None, 500) == 500
    assert stamp_after(100, 500) == 500
    assert stamp_after(500, 500) == 501      # 같은 시각 -> + 1 ns
    assert stamp_after(900, 500) == 901      # 시계가 뒤로 -> 앞 값 + 1 ns

@pytest.mark.parametrize("sec,nanosec,expected", [
    (1, 5, 1_000_000_005), (0, 0, 0), (2**31 - 1, 999_999_999, MAX_STAMP_NS),
    (1, 10**9, None), (1, -1, None), (-1, 0, None), (2**31, 0, None)])
def test_ns_from_time(sec, nanosec, expected):
    assert ns_from_time(sec, nanosec) == expected

def test_missing_file_starts_boot_stop(make_core, tmp_path):
    core, published = make_core(clock=lambda: 7_000)
    v = core.start()
    assert (v.active, v.source, v.stamp_ns) == (True, "BOOT", 7_000)
    assert published == [v]
    assert published.disk == [v]                 # 발행 순간 디스크에 이미 있었음
    assert StateFile(tmp_path / "estop_state.json").load() == v

BROKEN = ["", "{", "[]", "null", '{"active": true}',
          '{"version": 1, "active": "yes", "source": "ADMIN", "stamp_ns": 5}',
          '{"version": 1, "active": false, "source": "NOPE", "stamp_ns": 5}',
          '{"version": 1, "active": false, "source": "ADMIN", "stamp_ns": 0}',
          '{"version": 1, "active": false, "source": "ADMIN", "stamp_ns": true}',
          '{"version": 1, "active": false, "source": "ADMIN", "stamp_ns": "5"}',
          '{"version": true, "active": false, "source": "ADMIN", "stamp_ns": 5}',
          '{"version": 1.0, "active": false, "source": "ADMIN", "stamp_ns": 5}',
          '{"version": 2, "active": false, "source": "ADMIN", "stamp_ns": 5}',
          '{"version": 1, "active": false, "source": "ADMIN", "stamp_ns": 99999999999999999999}']

@pytest.mark.parametrize("text", BROKEN)
def test_corrupt_file_starts_boot_stop(make_core, tmp_path, text):
    (tmp_path / "estop_state.json").write_text(text)
    core, published = make_core(clock=lambda: 7_000)
    v = core.start()
    assert v.active is True and v.source == "BOOT" and v.stamp_ns == 7_000
    assert published == [v]

def test_saved_value_is_republished_with_same_stamp(make_core, tmp_path):
    saved = EStopValue(False, "ADMIN", 123)
    StateFile(tmp_path / "estop_state.json").save(saved)
    def no_clock():
        raise AssertionError("저장한 값을 다시 낼 때는 시계를 보지 않는다")
    core, published = make_core(clock=no_clock)
    assert core.start() == saved
    assert published == [saved]

def test_save_is_atomic(tmp_path, monkeypatch):
    store = StateFile(tmp_path / "estop_state.json")
    store.save(EStopValue(True, "ADMIN", 10))
    def broken_replace(*args):
        raise OSError("full")
    monkeypatch.setattr(os, "replace", broken_replace)
    with pytest.raises(OSError):
        store.save(EStopValue(False, "ADMIN", 11))
    monkeypatch.undo()
    assert store.load() == EStopValue(True, "ADMIN", 10)        # 앞 값 그대로
    assert [p.name for p in tmp_path.iterdir()] == ["estop_state.json"]  # 임시 파일 남지 않음

def test_save_order_and_dir_fsync(tmp_path, monkeypatch):
    calls = []
    real_fsync, real_replace = os.fsync, os.replace
    def fsync(fd):
        calls.append("fsync")
        real_fsync(fd)
    def replace(src, dst):
        calls.append("replace")
        real_replace(src, dst)
    monkeypatch.setattr(os, "fsync", fsync)
    monkeypatch.setattr(os, "replace", replace)
    StateFile(tmp_path / "estop_state.json").save(EStopValue(True, "ADMIN", 10))
    assert calls == ["fsync", "replace", "fsync"]    # 파일 fsync -> 교체 -> 폴더 fsync

def test_save_dir_fsync_failure_raises(tmp_path, monkeypatch):
    store = StateFile(tmp_path / "estop_state.json")
    def broken(self):
        raise OSError("dir")
    monkeypatch.setattr(StateFile, "_fsync_dir", broken)
    with pytest.raises(OSError):
        store.save(EStopValue(True, "ADMIN", 10))

def test_invalidate_removes_file_and_tolerates_missing(tmp_path):
    store = StateFile(tmp_path / "estop_state.json")
    assert store.invalidate() is True                   # 원래 없음
    store.save(EStopValue(True, "ADMIN", 10))
    assert store.invalidate() is True and store.load() is None

def test_default_state_file_is_under_dot_ros():
    assert DEFAULT_STATE_FILE == "~/.ros/estop_state.json"
```

- [ ] **Step 2:** 이 브랜치 checkout에서 `PYTHONPATH=pc/estop python -m pytest pc/estop/test/test_state.py -q` → Expected: `ModuleNotFoundError: estop.state` 또는 import 오류(FAIL).
- [ ] **Step 3: 구현** `estop/state.py`.
  - `StateFile.load`: 파일을 읽어 JSON이 객체이고 `type(version) is int and version == 1` · `active`가 `bool` · `source in SOURCES` · `stamp_ns`가 `bool`이 아닌 `int`이고 `1 <= stamp_ns <= MAX_STAMP_NS`일 때만 `EStopValue`. 그 밖의 모든 경우(읽기 오류 포함)는 `None`.
  - `StateFile.save`: 같은 폴더의 `<이름>.tmp`에 JSON을 쓰고 `flush` + `os.fsync` → `os.replace` → `_fsync_dir()`(폴더를 열어 `os.fsync`). 어느 단계에서든 예외가 나면 임시 파일을 지우고(있으면) 예외를 다시 올림. 폴더가 없으면 만든다(`~` 확장은 `StateFile`이 `os.path.expanduser`로). "교체 뒤 폴더 `fsync` 실패"에서는 디스크에 이미 새 값이 보일 수 있으므로, 부른 쪽(Task 2)이 실패 시 파일을 지운다.
  - `StateFile.invalidate`: `os.unlink`, 없으면 `True`, 그 밖의 `OSError`는 `False`(폴더 `fsync`는 하지 않음).
  - `stamp_after(prev, now)`: `prev is None or now > prev`이면 `now`, 아니면 `prev + 1`.
  - `EStopCore.start()`: `load()`가 값이면 그 값을 저장하지 않고 `publish`만(같은 `stamp`). `None`이면 `EStopValue(True, "BOOT", clock_ns())`를 저장하고 `publish`. 저장 실패는 Task 2의 규칙(파일 지움, `log`, 계속)과 같다. `threading.Lock` 하나로 값을 지킨다(HTTP 스레드와 서비스 콜백이 같이 부름).
- [ ] **Step 4:** 같은 명령 → 전부 통과. `uvx "ruff==0.17.6" check pc/estop` 새 지적 0.
- [ ] **Step 5: 커밋** `git add pc/estop/package.xml pc/estop/setup.py pc/estop/setup.cfg pc/estop/resource/estop pc/estop/estop/__init__.py pc/estop/estop/state.py pc/estop/test/conftest.py pc/estop/test/test_state.py` → `feat(estop): 새 패키지 estop — 상태 파일 · stamp 규칙 · 켜질 때 값 (ES-03)`

### Task 2: 정지 · 해제 규칙, 처음 답, 저장 실패 처리

**Files:**
- Modify: `pc/estop/estop/state.py`
- Test: `pc/estop/test/test_core.py`

**Interfaces:**
- Consumes: Task 1의 `EStopCore` · `EStopValue` · `StateFile` · `stamp_after` · `ns_from_time`.
- Produces:
  - `@dataclass(frozen=True) ReleaseReply(accepted: bool, reason: str, request_id: str, detail: str)`
  - `EStopCore.request_stop(source: str) -> tuple[EStopValue, bool]` — 이미 `active`면 `(지금 값, False)`로 발행하지 않는다(저장이 모자란 상태면 저장만 다시 시도). 아니면 `(새 값, True)`.
  - `EStopCore.release(request_id: str, stamp_ns: int | None) -> ReleaseReply` — `stamp_ns`가 `None`이면 정규가 아닌 `Time`(Task 4가 `ns_from_time`으로 변환).
  - 해제로 생긴 값의 `source`는 `"ADMIN"`(contract: `ADMIN`은 관리자 화면 [비상정지] · [비상정지 해제], (계획 판단)).

저장 실패 정책(계획 판단, 리뷰 반영): 내부 `_persist(value) -> bool`이 `save`를 부르고, `OSError`면 `log`에 남기고 `store.invalidate()`를 시도한 뒤 `False`를 돌려준다. 정지 · 해제 · 시작 모두 같은 규칙이다. 메모리 값이 `active=true`인데 디스크가 비어 있거나 오래된 상태는 `_unsaved=True`로 표시하고, 같은 정지를 다시 눌렀을 때 저장을 한 번 더 시도한다(성공하면 `_unsaved=False`, 발행은 하지 않음).

- [ ] **Step 1: 실패하는 시험** (`test_core.py`)

```python
INVALID = "INVALID_REQUEST"

def fields(reply):
    return (reply.accepted, reply.reason, reply.request_id, reply.detail)

def failing_save(self, value):
    raise OSError("full")

def test_stamp_unique_on_clock_back(make_core):
    now = [1_000]
    core, published = make_core(clock=lambda: now[0])
    core.start()                              # 파일 없음 -> BOOT, stamp 1000
    assert core.release("a", 1_000).accepted  # 시계가 같음
    assert core.value.stamp_ns == 1_001
    now[0] = 500                              # 시계가 뒤로 감
    value, changed = core.request_stop("ADMIN")
    assert changed and value.stamp_ns == 1_002
    now[0] = 9_000                            # 시계가 다시 앞서감
    assert core.release("b", 1_002).accepted
    assert core.value.stamp_ns == 9_000
    stamps = [v.stamp_ns for v in published]
    assert stamps == sorted(set(stamps)) == [1_000, 1_001, 1_002, 9_000]

def test_publish_follows_save(make_core):
    core, published = make_core()
    core.start()
    core.release("a", core.value.stamp_ns)
    core.request_stop("ADMIN")
    assert len(published) == 3
    assert published.disk == list(published)    # 발행 순간마다 디스크 값 == 발행 값

def test_release_bound_to_stamp(make_core):
    t = [1_000]
    core, published = make_core(clock=lambda: t[0])
    s0 = core.start().stamp_ns                       # BOOT 정지
    first = core.release("r0", s0)
    assert fields(first) == (True, "", "r0", "")
    t[0] = 2_000
    s1 = core.request_stop("ADMIN")[0].stamp_ns
    assert core.release("r1", s1).accepted           # 정지 1 해제
    t[0] = 3_000
    v2, _ = core.request_stop("ADMIN")               # 새 정지
    n = len(published)
    late = core.release("r-late", s1)                # 새 키로 앞 정지 stamp
    assert (late.accepted, late.reason, late.detail) == (False, INVALID, "stamp mismatch")
    assert core.value == v2
    assert len(published) == n                       # 풀리지 않고 발행도 없음
    assert core.release("r2", v2.stamp_ns).accepted
    assert not core.value.active
    done = core.release("r3", v2.stamp_ns)           # 이미 풀림
    assert (done.accepted, done.reason, done.detail) == (False, INVALID, "not in estop")

def test_first_reply_four_fields_kept_across_new_stop(make_core):
    t = [1_000]
    core, published = make_core(clock=lambda: t[0])
    s0 = core.start().stamp_ns
    first = core.release("k1", s0)
    assert fields(first) == (True, "", "k1", "")
    t[0] = 2_000
    s1 = core.request_stop("ADMIN")[0].stamp_ns
    core.release("k2", s1)
    t[0] = 3_000
    v3, _ = core.request_stop("ADMIN")               # 새 정지
    n = len(published)
    again = core.release("k1", s0)                   # 앞 정지 해제의 재전송
    assert fields(again) == fields(first)            # 처음 답의 네 칸 그대로
    again2 = core.release("k2", s1)
    assert fields(again2) == (True, "", "k2", "")
    assert core.value == v3
    assert len(published) == n                       # 새 정지는 그대로

def test_release_replay_after_restart(make_core, tmp_path):
    t = [1_000]
    core, _ = make_core(clock=lambda: t[0])
    s0 = core.start().stamp_ns
    assert core.release("k1", s0).accepted
    t[0] = 2_000
    v2, _ = core.request_stop("ADMIN")
    core2, published2 = make_core(clock=lambda: 5_000)   # 같은 파일로 다시 켬(처음 답 메모리는 사라짐)
    assert core2.start() == v2
    assert published2 == [v2]                            # 같은 stamp를 다시 냄
    reply = core2.release("k1", s0)                      # 해제 답이 사라진 뒤 같은 키
    assert (reply.accepted, reply.reason) == (False, INVALID)
    assert core2.value == v2
    assert StateFile(tmp_path / "estop_state.json").load() == v2
    core3, _ = make_core(clock=lambda: 6_000)            # 해제 직후 재시작(새 정지 없음)
    core3.start()
    assert core3.release("k2", v2.stamp_ns).accepted     # 정지 2를 풂
    core4, _ = make_core(clock=lambda: 7_000)
    v = core4.start()
    assert not v.active
    assert not core4.release("k2", v2.stamp_ns).accepted
    assert not core4.value.active

@pytest.mark.parametrize("state", ["stopped", "released"])
def test_restart_keeps_state(make_core, state):
    core, _ = make_core()
    s0 = core.start().stamp_ns
    if state == "released":
        core.release("a", s0)
    last = core.value
    core2, published2 = make_core(clock=lambda: 9_000)
    assert core2.start() == last
    assert published2 == [last]

def test_stop_is_idempotent_while_active(make_core, tmp_path):
    core, published = make_core()
    core.start()
    core.release("a", core.value.stamp_ns)
    v, changed = core.request_stop("TABLET")
    assert changed and v.source == "TABLET"
    again, changed2 = core.request_stop("ADMIN")
    assert not changed2 and again == v and core.value == v
    assert published[-1] == v
    assert len(published) == 3                          # BOOT, 해제, 정지 하나씩
    assert StateFile(tmp_path / "estop_state.json").load() == v

def test_reply_cache_is_bounded(make_core):
    core, published = make_core()
    s0 = core.start().stamp_ns
    first = core.release("k", s0)
    n = len(published)
    assert core.release("k", s0) == first
    assert len(published) == n
    for i in range(40):
        core.release(f"x{i}", 1)
    assert len(core._replies) == REPLY_CACHE_SIZE

def test_evicted_key_is_judged_fresh_by_stamp(make_core):
    core, published = make_core()
    s0 = core.start().stamp_ns
    assert core.release("k", s0).accepted
    for i in range(40):
        core.release(f"x{i}", 1)                         # "k"가 표에서 밀림
    v2, _ = core.request_stop("ADMIN")
    reply = core.release("k", s0)                        # 밀린 키는 처음 보는 키: stamp가 다르니 거절
    assert (reply.accepted, reply.detail) == (False, "stamp mismatch")
    assert core.value == v2

def test_release_requires_request_id(make_core):
    core, _ = make_core()
    s0 = core.start().stamp_ns
    r = core.release("", s0)
    assert (r.accepted, r.reason, r.detail) == (False, INVALID, "request_id required")
    assert core.value.active

def test_release_rejects_non_canonical_stamp(make_core):
    core, published = make_core()
    core.start()
    n = len(published)
    r = core.release("k", None)                          # ns_from_time이 None을 돌려준 요청
    assert (r.accepted, r.reason, r.detail) == (False, INVALID, "invalid stamp")
    assert core.value.active and len(published) == n

def test_stop_published_even_if_save_fails(make_core, monkeypatch):
    core, published = make_core()
    core.start()
    core.release("a", core.value.stamp_ns)
    monkeypatch.setattr(StateFile, "save", failing_save)
    v, changed = core.request_stop("ADMIN")
    assert changed and v.active
    assert core.value == v
    assert published[-1] == v                            # 저장이 안 돼도 정지는 냄

def test_stop_save_failure_then_restart_is_stop(make_core, tmp_path, monkeypatch):
    core, _ = make_core()
    core.start()
    assert core.release("a", core.value.stamp_ns).accepted    # 디스크에는 풀린 값이 남음
    monkeypatch.setattr(StateFile, "save", failing_save)
    v, changed = core.request_stop("ADMIN")
    assert changed and v.active
    monkeypatch.undo()
    assert not (tmp_path / "estop_state.json").exists()  # 오래된 해제 값이 지워짐
    core2, published2 = make_core(clock=lambda: 9_000)   # 같은 경로로 재시작
    started = core2.start()
    assert started.active and started.source == "BOOT"
    assert published2[-1].active

def test_stop_retries_save_when_unsaved(make_core, tmp_path, monkeypatch):
    core, published = make_core()
    core.start()
    core.release("a", core.value.stamp_ns)
    monkeypatch.setattr(StateFile, "save", failing_save)
    v, _ = core.request_stop("ADMIN")
    n = len(published)
    monkeypatch.undo()
    again, changed = core.request_stop("ADMIN")          # 다시 누름: 저장만 다시 시도
    assert not changed and again == v
    assert len(published) == n
    assert StateFile(tmp_path / "estop_state.json").load() == v

def test_release_refused_when_save_fails_and_reply_is_first_reply(make_core, monkeypatch):
    core, published = make_core()
    s0 = core.start().stamp_ns
    n = len(published)
    monkeypatch.setattr(StateFile, "save", failing_save)
    r = core.release("k", s0)
    assert (r.accepted, r.reason, r.detail) == (False, INVALID, "state save failed")
    assert core.value.active and len(published) == n     # 풀지 않음
    monkeypatch.undo()
    again = core.release("k", s0)                        # 실패 답도 처음 답으로 굳음
    assert fields(again) == fields(r)
    assert core.release("k2", s0).accepted               # 고치려면 새 request_id

def test_release_save_fails_after_replace_restart_is_stop(make_core, tmp_path, monkeypatch):
    core, published = make_core()
    s0 = core.start().stamp_ns
    def broken_dir(self):
        raise OSError("dir")
    monkeypatch.setattr(StateFile, "_fsync_dir", broken_dir)   # 교체는 됐고 폴더 fsync가 실패
    r = core.release("k", s0)
    assert (r.accepted, r.detail) == (False, "state save failed")
    monkeypatch.undo()
    assert core.value.active
    core2, _ = make_core(clock=lambda: 9_000)
    assert core2.start().active                          # 풀린 값이 디스크에 남아 재시작에 풀리지 않음

def test_stop_waits_for_release_save_and_ends_consistent(make_core, tmp_path, monkeypatch):
    path = tmp_path / "estop_state.json"
    core, published = make_core(path=path)
    s0 = core.start().stamp_ns
    entered = threading.Event()
    gate = threading.Event()
    real = StateFile.save
    def slow(self, value):
        if not value.active:
            entered.set()
            assert gate.wait(5)
        real(self, value)
    monkeypatch.setattr(StateFile, "save", slow)
    results = {}
    def do_release():
        results["rel"] = core.release("r", s0)
    def do_stop():
        results["stop"] = core.request_stop("ADMIN")
    t1 = threading.Thread(target=do_release)
    t1.start()
    assert entered.wait(5)                               # 해제가 저장 중
    t2 = threading.Thread(target=do_stop)
    t2.start()
    t2.join(0.3)
    assert t2.is_alive()                                 # 정지는 잠금에서 기다림
    gate.set()
    t1.join(5)
    t2.join(5)
    assert results["rel"].accepted
    assert results["stop"][1] is True
    final = published[-1]
    assert final.active
    assert core.value == final
    assert StateFile(path).load() == final               # 파일 == 메모리 == 마지막 발행
    assert [v.active for v in published] == [True, False, True]
    stamps = [v.stamp_ns for v in published]
    assert stamps == sorted(set(stamps))
```

- [ ] **Step 2:** `PYTHONPATH=pc/estop python -m pytest pc/estop/test/test_core.py -q` → Expected: `AttributeError: 'EStopCore' object has no attribute 'request_stop'`(FAIL).
- [ ] **Step 3: 구현** `request_stop` · `release`(Lock 안에서, 판정 → 저장 → 메모리 → 발행을 이어서).
  - `request_stop(source)`: 이미 `active`면 바꾸지 않는다. `_unsaved`면 `_persist(value)`를 한 번 더 해 성공하면 `_unsaved=False`(발행 없음). 아니면 `EStopValue(True, source, stamp_after(value.stamp_ns, clock_ns()))`를 `_persist`(실패해도 정지는 막지 않음, `_unsaved = not ok`) → 메모리 값 바꿈 → `publish`.
  - `release(request_id, stamp_ns)` 판정 순서: ① `request_id`가 처음 답 표(`_replies`: `OrderedDict`, 최근 `REPLY_CACHE_SIZE`건)에 있으면 그 답 그대로 ② `request_id == ""`이면 `detail="request_id required"`(표에 넣지 않음) ③ `stamp_ns is None`이면 `detail="invalid stamp"` ④ `not value.active`이면 `detail="not in estop"` ⑤ `stamp_ns != value.stamp_ns`이면 `detail="stamp mismatch"` ⑥ 풂: `EStopValue(False, "ADMIN", stamp_after(...))`를 `_persist`, 실패면 풀지 않고 `detail="state save failed"`, `_unsaved=True`(파일이 지워졌으므로). 성공은 메모리 값 → `publish`. ③ ~ ⑥의 모든 답(성공 · 거절 · 저장 실패)은 표에 넣고 가득 차면 가장 오래된 것을 뺀다. 표에서 밀린 키는 처음 보는 키로 판정하며, 그래도 `stamp` 묶임이 앞 정지의 해제를 막는다(`test_evicted_key_is_judged_fresh_by_stamp`).
  - 처음 답은 메모리에만 둔다(파일 저장 없음). `test_release_replay_after_restart`가 통과하므로 마지막 키 저장은 더하지 않는다(설계 4-3 · 한계 12). 이 시험이 실패하면 그때만 마지막 `request_id` 한 건을 상태 파일에 더한다.
- [ ] **Step 4:** 같은 명령 → 전부 통과. `test_state.py`도 통과. ruff 새 지적 0.
- [ ] **Step 5: 커밋** `git add pc/estop/estop/state.py pc/estop/test/test_core.py` → `feat(estop): 정지 · 해제 규칙 — 해제는 그 정지의 stamp에만, 같은 키는 처음 답, 저장 실패는 파일을 지워 BOOT (ES-03)`

### Task 3: 정지 전용 HTTP

**Files:**
- Create: `pc/estop/estop/http_api.py`
- Test: `pc/estop/test/test_http.py`

**Interfaces:**
- Consumes: Task 2의 `EStopCore.request_stop`, `EStopCore.value`.
- Produces: `make_http_server(core: EStopCore, host: str, port: int, read_timeout_s: float = 3.0) -> ThreadingHTTPServer`. `daemon_threads = False` · `block_on_close = True`(꺼질 때 진행 중 요청을 기다림). 실제 포트는 `server.server_address[1]`. 접속 로그는 표준 오류에 찍지 않는다(`log_message` 비움). `close_http_server(server)`: `shutdown()` → `server_close()`(진행 중 요청이 끝나야 돌아옴). 호출한 쪽이 `serve_forever()`를 스레드로 돌린다.
- 시험 fixture `served(make_core)`: 해제된 상태 `core`로 서버를 `127.0.0.1:0`에 띄워 `(core, published, port)`를 줌. fixture `served_stopped`는 같은 서버를 **정지 중**으로 띄운다(해제 → `request_stop`).

- [ ] **Step 1: 실패하는 시험** (`http.client` 사용)

```python
def call(port, path, body=None, method="POST"):
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
    c.request(method, path, body=body, headers={"Content-Type": "application/json"})
    r = c.getresponse()
    data = r.read()
    return r, data

def test_http_stop_returns_200_and_stops(served):
    core, published, port = served
    r, data = call(port, "/estop", '{"source": "ADMIN"}')
    body = json.loads(data)
    assert r.status == 200 and r.getheader("Access-Control-Allow-Origin") == "*"
    assert body["active"] is True and body["source"] == "ADMIN" and body["already_active"] is False
    assert body["stamp"] == {"sec": core.value.stamp_ns // 10**9, "nanosec": core.value.stamp_ns % 10**9}
    assert core.value.active and published[-1] == core.value
    r2, data2 = call(port, "/estop", '{"source": "ADMIN"}')            # 두 번 누름
    assert r2.status == 200 and json.loads(data2)["already_active"] is True
    assert json.loads(data2)["stamp"] == body["stamp"]
    assert len(published) == 3                                         # BOOT, 해제, 정지

@pytest.mark.parametrize("body,source", [('{"source": "TABLET"}', "TABLET"), (None, "ADMIN"),
    ("not json", "ADMIN"), ('{"source": "BOOT"}', "ADMIN"), ('{"source": 5}', "ADMIN"), ("[]", "ADMIN")])
def test_http_stop_always_accepted_source_normalized(served, body, source):
    core, _, port = served
    r, _ = call(port, "/estop", body)
    assert r.status == 200 and core.value.active and core.value.source == source

def test_http_slow_body_still_stops(make_core):
    core, port, close = serve(make_core, read_timeout_s=0.3)   # 시험 도우미: 해제 상태로 서버를 띄움
    sock = socket.create_connection(("127.0.0.1", port), timeout=3)
    sock.sendall(b"POST /estop HTTP/1.1\r\nHost: x\r\nContent-Length: 100\r\n\r\n{")  # 본문이 오다 멈춤
    reply = sock.recv(4096)
    sock.close()
    close()
    assert reply.startswith(b"HTTP/1.1 200") and core.value.active

def test_http_oversized_body_is_not_read_fully(served):
    core, _, port = served
    r, _ = call(port, "/estop", '{"source": "TABLET", "pad": "' + "x" * 5000 + '"}')
    assert r.status == 200 and core.value.active
    assert core.value.source == "ADMIN"                        # 1 KiB 뒤가 잘려 깨진 JSON -> ADMIN

def test_http_preflight_changes_nothing(served):
    core, published, port = served
    before, n = core.value, len(published)
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
    c.request("OPTIONS", "/estop", headers={"Origin": "http://localhost:8000",
              "Access-Control-Request-Method": "POST", "Access-Control-Request-Headers": "content-type"})
    r = c.getresponse()
    r.read()
    assert r.status == 204 and r.getheader("Access-Control-Allow-Origin") == "*"
    assert "POST" in r.getheader("Access-Control-Allow-Methods")
    assert "Content-Type" in r.getheader("Access-Control-Allow-Headers")
    assert core.value == before and len(published) == n         # 미리 보내기는 정지시키지 않음

@pytest.mark.parametrize("method", ["GET", "PUT", "DELETE", "HEAD", "PATCH", "TRACE", "FOO"])
def test_http_other_methods_on_estop_are_405_with_cors(served, method):
    core, published, port = served
    before, n = core.value, len(published)
    r, _ = call(port, "/estop", None, method)
    assert r.status == 405 and "POST" in r.getheader("Allow")
    assert r.getheader("Access-Control-Allow-Origin") == "*"
    assert core.value == before and len(published) == n

PATHS = ["/release", "/safety/release", "/set_lock", "/safety/set_lock", "/", "/estop/x"]

@pytest.mark.parametrize("method", ["POST", "GET", "OPTIONS", "PUT"])
def test_http_other_paths_are_404_and_change_nothing_while_stopped(served_stopped, method):
    core, published, port = served_stopped                      # 실제 정지 상태
    before, n = core.value, len(published)
    stamp_ns = core.value.stamp_ns
    stamp = {"sec": stamp_ns // 10**9, "nanosec": stamp_ns % 10**9}
    body = json.dumps({"request_id": "x", "stamp": stamp, "stamp_ns": stamp_ns})
    for path in PATHS:
        r, _ = call(port, path, body, method)
        assert r.status == 404 and r.getheader("Access-Control-Allow-Origin") == "*", (method, path)
    assert core.value == before                                  # 정지는 풀리지 않음
    assert len(published) == n                                   # 발행 불변
    assert StateFile(core._store.path).load() == before          # 저장 불변

def test_close_waits_for_inflight_stop(make_core, monkeypatch):
    core, port, server, thread = serve_parts(make_core)          # 시험 도우미: 서버와 스레드를 따로 줌
    entered = threading.Event()
    gate = threading.Event()
    real = StateFile.save
    def slow(self, value):
        entered.set()
        assert gate.wait(5)
        real(self, value)
    monkeypatch.setattr(StateFile, "save", slow)
    result = {}
    def post():
        result["r"], _ = call(port, "/estop", '{"source": "ADMIN"}')
    poster = threading.Thread(target=post)
    poster.start()
    assert entered.wait(5)                                        # 정지가 저장 중
    closer = threading.Thread(target=close_http_server, args=(server,))
    closer.start()
    closer.join(0.3)
    assert closer.is_alive()                                      # 진행 중 요청이 끝날 때까지 닫지 않음
    gate.set()
    closer.join(5)
    poster.join(5)
    thread.join(5)
    assert result["r"].status == 200 and core.value.active
```

(시험 도우미 `serve(make_core, read_timeout_s=3.0)` · `serve_parts(make_core)`는 `test_http.py` 안에 둔다. `served`는 풀린 상태를 만들려고 `core.start()` 뒤 `core.release(...)`를 한 번 부르고, 끝에서 `close_http_server`로 닫는다.)

- [ ] **Step 2:** `PYTHONPATH=pc/estop python -m pytest pc/estop/test/test_http.py -q` → Expected: import 오류(FAIL).
- [ ] **Step 3: 구현** `http_api.py`(`BaseHTTPRequestHandler` 하위 클래스를 `make_http_server` 안에서 만든다).
  - 경로는 쿼리를 뗀 뒤 `/estop`과 정확히 같을 때만 `/estop`으로 본다. 그 밖의 경로는 **메서드와 상관없이** 404 + CORS(`__getattr__`로 `do_*`가 없는 모든 메서드 이름을 한 핸들러로 보냄. 표준 핸들러는 모르는 메서드를 501로 떨어뜨리므로).
  - `POST /estop`: 핸들러 `timeout = read_timeout_s`(소켓 읽기 한도). 본문은 `Content-Length`(숫자가 아니거나 음수면 0)만큼, 최대 1 KiB까지만 읽고, 읽다가 시간이 넘으면(`TimeoutError`) 읽은 만큼만 본다. JSON 객체이면 `source`를 본다. `source`가 `"ADMIN"` · `"TABLET"`이 아니면(없음 · 깨짐 · `BOOT` · 숫자 · 객체가 아님 포함) `"ADMIN"`으로 맞춘다. 정지는 늘 받는다((계획 판단): 안전 쪽). `core.request_stop(source)` 결과로 200 JSON(외부 인터페이스 표의 모양, `stamp`는 `{"sec", "nanosec"}`).
  - `OPTIONS /estop` → 204, 머리 `Access-Control-Allow-Origin: *` · `Access-Control-Allow-Methods: POST, OPTIONS` · `Access-Control-Allow-Headers: Content-Type` · `Access-Control-Max-Age: 600`. 정지시키지 않는다.
  - `/estop`의 그 밖의 모든 메서드(`GET` · `PUT` · `DELETE` · `HEAD` · `PATCH` · `TRACE` · 모르는 이름) → 405 + `Allow: POST, OPTIONS`. 모든 답(404 · 405 포함)에 `Access-Control-Allow-Origin: *`.
  - 꺼짐: `daemon_threads = False` · `block_on_close = True`로 `server_close()`가 진행 중 요청을 기다린다. 소켓 읽기 한도(`read_timeout_s`)가 기다림의 상한이고, 저장이 느려서 잠금을 기다리는 시간은 한도를 두지 않는다(Global Constraints).
  - 표준 라이브러리를 고른 까닭(계획 판단): 저장소의 fastapi · uvicorn은 브리지와 로그 서버가 쓰는 pip 패키지이고(`pc/requirements.txt`), estop 노드는 정지 길의 한가운데라 pip 의존 없이 `apt`만으로 떠야 한다(`log_ingest` 보내는 도구도 같은 이유로 표준 라이브러리만 씀). 길이 하나라 프레임워크가 필요 없다.
- [ ] **Step 4:** 같은 명령 → 통과. ruff 새 지적 0.
- [ ] **Step 5: 커밋** `git add pc/estop/estop/http_api.py pc/estop/test/test_http.py` → `feat(estop): 정지만 받는 HTTP POST /estop — CORS · 두 번 눌러도 그대로 · 꺼질 때 진행 중 요청을 기다림 (ES-03)`

### Task 4: estop 노드(ROS)

**Files:**
- Create: `pc/estop/estop/estop_node.py`
- Modify: `pc/estop/setup.py`(진입점 `'estop_node = estop.estop_node:main'`)
- Create: `pc/estop/test/ros_helpers.py`(ROS 시험 도우미. 맨 위에서 `rclpy`를 가져오므로 ROS 시험 모듈이 `importorskip` 뒤에만 가져옴)
- Modify: `pc/estop/test/conftest.py`(fixture `ros_node` 추가. ROS는 fixture 안에서 `pytest.importorskip`으로 가져와 ROS 없는 `pytest` 작업의 수집이 깨지지 않게 함)
- Test: `pc/estop/test/test_node.py`

**Interfaces:**
- Consumes: Task 1 ~ 3의 `EStopCore` · `StateFile` · `DEFAULT_STATE_FILE` · `ns_from_time` · `make_http_server` · `close_http_server`, `fleet_core.common.contract.load_contract` · `to_ros_qos`(central과 같은 방법: `get_package_share_directory("fleet_interfaces") + "/contract.yaml"`).
- Produces: `EStopNode(parameter_overrides=None)`(`rclpy.node.Node`, 이름 `estop`), 속성 `http_port`(실제 포트), `close()`(HTTP 서버를 끄고 진행 중 요청을 기다린 뒤 발행기 · 서비스를 정리). `main()`. 외부 인터페이스는 위 표 그대로.
  - 발행기: `EStop`, `contract.name("estop")`, `to_ros_qos(contract.qos("estop"))`. 서비스: `EStopRelease`, `contract.name("estop_release")`. `/safety/set_lock`은 만들지 않는다.
  - 파라미터: `state_file` · `http_host` · `http_port`(위 표). `use_sim_time`은 만지지 않는다(launch가 넘겨도 `time.time_ns`를 쓰므로 영향 없음).
  - 값 ↔ 메시지: `EStopValue.stamp_ns` → `builtin_interfaces/Time(sec=ns // 10**9, nanosec=ns % 10**9)`. 요청의 `Time` → `ns_from_time(sec, nanosec)`(`None`이면 `release(request_id, None)`).
  - 켜질 때 로그 한 줄: `estop 시작: active=… source=… stamp=… state_file=<절대 경로> http=<host>:<port>`(ES-10 끝 확인이 같은 절대 경로를 봄).

- [ ] **Step 1: 실패하는 시험** (`test_node.py`, 맨 위 `rclpy = pytest.importorskip("rclpy")` · `pytest.importorskip("fleet_interfaces")`, 도메인 6이면 건너뜀 — 기존 `fleet_manager/test`의 `skipif` 문구를 따른다)

```python
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

def test_node_publishes_boot_stop_latched_to_late_subscriber(ros_node):   # 파일 없음
    node = ros_node()
    got = latch_one(node)                       # 늦게 붙은 LATCHED 구독자가 받음
    assert (got.active, got.source) == (True, "BOOT")
    assert got.stamp.sec > 0

def test_node_republishes_saved_value_with_same_stamp(ros_node, tmp_path):
    StateFile(tmp_path / "s.json").save(EStopValue(False, "ADMIN", 1_700_000_000_000_000_123))
    got = latch_one(ros_node(state_file=tmp_path / "s.json"))
    assert (got.active, got.source) == (False, "ADMIN")
    assert (got.stamp.sec, got.stamp.nanosec) == (1_700_000_000, 123)

def test_node_starts_boot_when_saved_time_is_out_of_ros_range(ros_node, tmp_path):
    (tmp_path / "s.json").write_text(
        '{"version": 1, "active": false, "source": "ADMIN", "stamp_ns": 99999999999999999999}')
    got = latch_one(ros_node(state_file=tmp_path / "s.json"))
    assert (got.active, got.source) == (True, "BOOT")        # 변환에서 죽지 않고 BOOT

def test_release_service_binds_stamp(ros_node):
    node = ros_node()
    boot = latch_one(node)
    bad = call_release(node, "q1", Time(sec=boot.stamp.sec, nanosec=boot.stamp.nanosec + 1))
    assert (bad.accepted, bad.reason, bad.request_id) == (False, "INVALID_REQUEST", "q1")
    ok = call_release(node, "q2", boot.stamp)
    assert (ok.accepted, ok.reason, ok.request_id) == (True, "", "q2")
    after = latch_one(node)
    assert after.active is False
    assert stamp_ns(after.stamp) > stamp_ns(boot.stamp)
    assert call_release(node, "q2", boot.stamp) == ok            # 같은 키: 처음 답

@pytest.mark.parametrize("sec,nanosec", [(1, 10**9), (1, 4_000_000_000), (-1, 0), (2**31 - 1, 10**9)])
def test_release_service_rejects_non_canonical_time(ros_node, sec, nanosec):
    node = ros_node()
    boot = latch_one(node)
    reply = call_release(node, "q", Time(sec=sec, nanosec=nanosec))
    assert (reply.accepted, reply.reason, reply.detail) == (False, "INVALID_REQUEST", "invalid stamp")
    assert latch_one(node).active is True and stamp_ns(latch_one(node).stamp) == stamp_ns(boot.stamp)

def test_http_stop_publishes_latched_stop(ros_node):
    node = ros_node()
    boot = latch_one(node)
    call_release(node, "q", boot.stamp)
    r, _ = post(node.http_port, "/estop", '{"source": "ADMIN"}')
    got = latch_one(node)
    assert r.status == 200 and (got.active, got.source) == (True, "ADMIN")
    assert stamp_ns(got.stamp) > stamp_ns(boot.stamp)

def test_node_opens_only_the_contract_names(ros_node):
    node = ros_node()
    topics = dict(node.get_topic_names_and_types())
    services = dict(node.get_service_names_and_types())
    assert "/safety/estop" in topics and "/safety/release" in services
    assert "/safety/set_lock" not in services                   # 결정 1 묶음 — 이 PR에서는 열지 않음

def test_exactly_one_publisher_on_estop_topic(ros_node):
    node = ros_node()
    infos = node.get_publishers_info_by_topic("/safety/estop")
    assert [i.node_name for i in infos] == ["estop"]
    assert infos[0].topic_type == "fleet_interfaces/msg/EStop"
    qos = infos[0].qos_profile
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert qos.reliability == ReliabilityPolicy.RELIABLE and qos.depth == 1
```

`ros_node`(fixture, `conftest.py`): 함수 안에서 `pytest.importorskip("rclpy")` 뒤 `EStopNode`를 `state_file`(기본 `tmp_path/s.json`) · `http_host=127.0.0.1` · `http_port=0`으로 만들고 끝에 `close()` · `destroy_node()`. `ros_helpers.py`: `latch_one`은 시험용 노드에서 `/safety/estop`을 LATCHED로 구독해 `SingleThreadedExecutor`로 돌려 메시지 하나를 받음(한도 5초). `call_release`는 서비스 클라이언트를 만들어 `EStopRelease`를 부르고 답을 받음(두 노드를 한 실행기에 올림). `post`는 Task 3의 `call`과 같은 모양. 이름은 contract에서 읽는다.
- [ ] **Step 2:** `source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash && source ~/venv/iponic/bin/activate && export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_DISCOVERY_SERVER; PYTHONPATH=pc/estop:pc/fleet_core:$PYTHONPATH python -m pytest pc/estop/test/test_node.py -q` → Expected: `ModuleNotFoundError: estop.estop_node`(FAIL).
- [ ] **Step 3: 구현** `EStopNode.__init__` 순서: 파라미터 선언 → contract 읽기 → 발행기 · 서비스 만들기 → `EStopCore(StateFile(expanduser(state_file)), time.time_ns, self._publish, self.get_logger().error)` → `core.start()`(파일 읽고 BOOT 판단, 첫 발행) → HTTP 서버를 `http_host`에 열어 스레드로 돌림(포트가 이미 쓰이면 예외로 노드가 뜨지 않음 — 조용히 정지 길이 막히지 않게) → 시작 로그. 서비스 콜백은 `ns_from_time`으로 `stamp`를 ns로 바꿔 `core.release`의 답을 응답 칸에 옮길 뿐이다. `close()` 순서(계획 판단): ① `close_http_server`(진행 중 요청이 끝나길 기다림) ② 서비스 · 발행기 · 노드 정리. 그래서 요청 스레드가 이미 정리된 발행기를 부르는 일이 없다. `main()`은 `rclpy.init` · `spin` · 끝날 때 `close()`.
- [ ] **Step 4:** 같은 명령 → 통과. 이어 `cd ~/iponic_ws && colcon build --packages-select estop` 성공.
- [ ] **Step 5: 커밋** `git add pc/estop/estop/estop_node.py pc/estop/setup.py pc/estop/test/ros_helpers.py pc/estop/test/conftest.py pc/estop/test/test_node.py` → `feat(estop): estop 노드 — /safety/estop LATCHED 발행 · /safety/release (ES-03)`

### Task 5: 비상정지 대역 `estop_stub`

**Files:**
- Create: `pc/estop/estop/estop_stub.py`
- Modify: `pc/estop/setup.py`(`'estop_stub = estop.estop_stub:main'`)
- Test: `pc/estop/test/test_stub.py`

**Interfaces:**
- Consumes: contract `estop` 이름 · QoS.
- Produces: `EStopStub(parameter_overrides=None)`(`rclpy.node.Node`, 이름 `estop_stub`), 파라미터 `discover_wait_s`(기본 `2.0`), 속성 `done: bool` · `refused: bool`, `main()`. 뜨면 `discover_wait_s` 뒤 한 번 `/safety/estop`에 `EStop(active=False, source="ADMIN", stamp=지금 실제 시각)`을 LATCHED로 내고 그대로 둔다. 기존 발행자가 보이면 내지 않고 `refused=True`, 로그 ERROR, `main()`은 종료 코드 1. 시작 로그 `estop_stub: active=false 대역(estop 노드가 없는 실행 전용)`.

- [ ] **Step 1: 실패하는 시험** (`test_node.py`와 같은 importorskip · 도메인 건너뜀)

```python
def test_stub_publishes_inactive_once_latched():
    stub = EStopStub(parameter_overrides=[Parameter("discover_wait_s", value=0.3)])
    spin_until(stub, lambda: stub.done)
    got = latch_one_from(stub)                                  # 늦게 붙은 LATCHED 구독자
    assert (got.active, got.source) == (False, "ADMIN")
    assert got.stamp.sec > 0
    assert not stub.refused
    infos = stub.get_publishers_info_by_topic("/safety/estop")
    assert [i.node_name for i in infos] == ["estop_stub"]

def test_stub_refuses_when_estop_node_publishes(ros_node):
    real = ros_node()                                          # 실제 estop 노드(BOOT 정지)가 먼저 떠 있음
    stub = EStopStub(parameter_overrides=[Parameter("discover_wait_s", value=1.0)])
    spin_until(stub, lambda: stub.done, others=[real])
    assert stub.refused
    spin_for(1.0, [stub, real])                                # 거절 뒤에도 잠시 더 돌려 늦은 발행을 잡음
    infos = real.get_publishers_info_by_topic("/safety/estop")
    assert [i.node_name for i in infos] == ["estop"]           # 발행자는 실제 노드 하나뿐(대역은 발행기를 만들지 않음)
    assert latch_one(real).active is True                      # 진짜 정지가 덮이지 않음
    seen = collect_for(real, 1.0)                              # 새로 붙은 LATCHED 구독자가 받는 전부
    assert all(m.active for m in seen)                         # false가 한 건도 없음
```

- [ ] **Step 2:** Task 4와 같은 환경에서 `... pytest pc/estop/test/test_stub.py -q` → Expected: import 오류(FAIL).
- [ ] **Step 3: 구현** 발행기는 guard를 통과한 뒤에 만든다(자기 발행기가 `count_publishers`에 섞이지 않게). guard: `discover_wait_s` 한 번짜리 타이머에서 `count_publishers(contract.name("estop")) > 0`이면 거절. 대역의 `stamp`는 실제 시계(`time.time_ns`). 한계(README에 한 줄): 디스커버리 서버 환경은 `discover_wait_s`보다 느릴 수 있어 이 확인은 안전망이지 보증이 아니다. 설계가 정한 "estop 노드와 한 실행에 함께 띄우지 않음"은 launch(Task 6 · 7)가 지키고, 예행에서 발행자 수를 직접 확인한다(Task 9).
- [ ] **Step 4:** 통과. ruff 새 지적 0. `colcon build --packages-select estop` 후 `ros2 run estop estop_stub`이 뜨는지만 확인.
- [ ] **Step 5: 커밋** `git add pc/estop/estop/estop_stub.py pc/estop/setup.py pc/estop/test/test_stub.py` → `feat(estop): 대역 estop_stub — active=false 한 번, 진짜 발행자가 있으면 뜨지 않음 (ES-03 · F-42 (다))`

### Task 6: 대역 선택 인자와 `estop_required` 전달 (12-17 사용자 결정 1)

**Files:**
- Modify: `bringup/iponic_bringup/launch/pc.launch.py`(`defaults`에 두 인자, `fakes.launch.py`로 넘김. `:92-110`, `:173-192` 근처)
- Modify: `sim/fake_robots/launch/fakes.launch.py`(두 인자 선언 · 대역 노드 · 로봇 노드 파라미터. `:53-108`, `:115-128` 근처)
- Modify: `sim/fleet_gz_sim/launch/gz.launch.py`(`ARGS`에 두 인자, `fleet()`에서 대역과 `estop_required`. `:25-`, `:270-330` 근처)
- Modify: `tools/sim/run_scenarios.sh`(`:64-65`의 `ros2 launch ... pc.launch.py` 줄)
- Modify: `sim/fake_robots/package.xml`, `sim/fleet_gz_sim/package.xml`(`<exec_depend>estop</exec_depend>`)
- Test: `sim/fake_robots/test/test_launch_estop.py`, `sim/fleet_gz_sim/test/test_launch_estop_args.py`

(줄 번호는 `98aba33` 기준. 마감 보완 PR이 먼저 병합됐으면 다시 본다. `pc.launch.py`는 지금 `estop` 이름이 하나도 없다.)

**Interfaces:**
- 인자(세 launch 공통): `estop_stub`(기본 `"false"`, `true`면 `estop` 패키지의 `estop_stub`을 띄움), `estop_required`(기본 `"false"`, `true`면 로봇 노드 파라미터 `estop_required=true`). 값은 `true`/`false` 문자열이고 `_truthy`로 읽는다. 기본값을 `true`로 바꾸는 일은 `feat/e-stop-core-fleet`이 한다(로봇이 값을 읽기 시작하는 PR).
- `pc.launch.py`: 두 인자를 `defaults`에 더하고 `fakes.launch.py`의 `launch_arguments`로 그대로 넘긴다(`use_fake=false`면 넘길 곳이 없으니 무시).
- `fakes.launch.py`: `estop_stub`이 참이면 `Node(package="estop", executable="estop_stub", name="estop_stub", output="screen")`을 `actions`에 더한다(**실제 estop 노드와 함께 쓰지 않음**: 발행기는 하나). `estop_required`는 가짜 Pode(`fake_pode_node`) · 가짜 작업셀(`fake_workcell_node`) · 가짜 출고 팔(`fake_arm_node`)의 노드 파라미터에 bool로 넣는다(`fake_central` · 모니터 · 시계에는 넣지 않음). 지금 이 노드들은 그 파라미터를 선언하지 않으므로 값은 그대로 무시된다(로봇 노드가 읽는 일은 `feat/e-stop-core-fleet`).
- `gz.launch.py`: `ARGS`에 두 인자를 더하고, `fleet()`의 가짜 작업셀 · 가짜 팔에는 같은 방법으로, 진짜 `pode_fsm`을 띄우는 곳에는 `estop_required`를 그 파라미터로 넘긴다(`grep -n pode_fsm sim/fleet_gz_sim/launch/gz.launch.py`로 위치를 확인). 대역은 `fleet()`에서 한 번.
- `run_scenarios.sh`: `ros2 launch iponic_bringup pc.launch.py use_fake:=true ...` 줄에 `estop_stub:=true estop_required:=true`를 더한다(estop 노드가 없는 시나리오 실행이라 대역을 쓰고, 로봇이 읽기 시작해도 `active=false`를 받도록).

- [ ] **Step 1: 실패하는 시험**

`sim/fake_robots/test/test_launch_estop.py`(맨 위 `importorskip("launch_ros")`, 설치된 `fakes.launch.py`를 `get_package_share_directory("fake_robots")`로 찾아 `importlib.util.spec_from_file_location`으로 읽음. 설치본이 없으면 건너뜀). 도우미 `nodes_for(args) -> dict[str, dict]`: `LaunchContext`에 인자를 넣고 `_setup(context)`를 불러 `Node` 동작을 얻은 뒤 `Node._perform_substitutions(context)`로 풀고, **각 노드의 명령줄에 실린 `--params-file` YAML을 읽어** 노드 이름 → `ros__parameters` 사전으로 돌려준다(비공개 이름 접근은 이 도우미 한 곳에 모으고 jazzy에서 확인). 구성 객체만 보지 않고 로봇 노드가 실제로 받는 파라미터를 본다.

```python
ARGS = dict(scenario="basic_orders", fake_robots="pode1 pode2", fake_arms="arm_left arm_right arm_ship",
            fake_central="false", use_sim_clock="false", monitor="false", map_file="",
            contract_file="", params_file="", result_dir="/tmp/x", dock_wait_robots="")

def test_fakes_launch_hands_estop_required_to_every_robot_node():
    params = nodes_for({**ARGS, "estop_required": "true", "estop_stub": "false"})
    robots = {n: p for n, p in params.items()
              if n in ("fake_pode1", "fake_pode2", "fake_workcell", "fake_arm_ship")}
    assert set(robots) == {"fake_pode1", "fake_pode2", "fake_workcell", "fake_arm_ship"}
    assert all(p["estop_required"] is True for p in robots.values())

def test_fakes_launch_estop_required_false_by_default():
    params = nodes_for({**ARGS, "estop_stub": "false"})          # 인자를 안 줌 -> 기본 false
    assert all(p.get("estop_required") is False
               for n, p in params.items() if n.startswith("fake_pode"))

def test_fakes_launch_stub_only_when_asked():
    assert "estop_stub" not in nodes_for({**ARGS, "estop_stub": "false", "estop_required": "false"})
    assert "estop_stub" in nodes_for({**ARGS, "estop_stub": "true", "estop_required": "false"})

def test_pc_launch_forwards_both_arguments_to_fakes():
    # pc.launch.py의 _setup이 만든 IncludeLaunchDescription의 launch_arguments에 두 인자가 실림
    forwarded = pc_include_arguments({"use_fake": "true", "estop_stub": "true", "estop_required": "true"})
    assert forwarded["estop_stub"] == "true" and forwarded["estop_required"] == "true"
```

`sim/fleet_gz_sim/test/test_launch_estop_args.py`: `gz.launch.py`의 `ARGS`에 `estop_stub` · `estop_required`가 있고 기본값이 `"false"`이며(순수 시험), `fleet()` 결과 `Node` 목록에서 `estop_stub=true`일 때만 `estop_stub` 노드가 있다. 가짜 작업셀 · 가짜 팔 노드의 파라미터 파일에 `estop_required`가 실린다. `grep`으로 `tools/sim/run_scenarios.sh`가 두 인자를 넘기는지도 한 단언(`assert "estop_stub:=true" in text`).

- [ ] **Step 2:** `... pytest sim/fake_robots/test/test_launch_estop.py sim/fleet_gz_sim/test/test_launch_estop_args.py -q`(Task 4와 같은 환경, `colcon build` 뒤 설치본 기준) → Expected: `estop_stub`/`estop_required` 인자를 몰라 FAIL.
- [ ] **Step 3: 구현** 위 Interfaces대로. 로봇 노드에 파라미터를 더할 때 기존 `common` 사전(모든 가짜 노드가 공유)에 넣지 않고 로봇 노드 세 종류에만 `estop_required`를 더한다. `gz.launch.py`의 `pode_fsm` 위치는 구현 때 찾아 맞춘다.
- [ ] **Step 4:** 통과. 기존 `sim/fake_robots/test/test_launch_dock_wait.py` 등 launch 시험이 그대로 통과하는지 같은 환경에서 `python -m pytest sim/fake_robots/test -q -k launch`. ruff 새 지적 0. `bash -n tools/sim/run_scenarios.sh`.
- [ ] **Step 5: 커밋** `git add bringup/iponic_bringup/launch/pc.launch.py sim/fake_robots/launch/fakes.launch.py sim/fleet_gz_sim/launch/gz.launch.py tools/sim/run_scenarios.sh sim/fake_robots/package.xml sim/fleet_gz_sim/package.xml sim/fake_robots/test/test_launch_estop.py sim/fleet_gz_sim/test/test_launch_estop_args.py` → `feat(sim): 대역 선택 인자 estop_stub · estop_required 전달 (pc → fakes → 로봇 노드) (ES-10 · F-42 (다))`

### Task 7: ES-10 통합 실행 파일과 README

**Files:**
- Create: `bringup/iponic_bringup/launch/estop_it.launch.py`
- Modify: `bringup/iponic_bringup/package.xml`(`<exec_depend>estop</exec_depend>`)
- Create: `pc/estop/README.md`
- Test: `pc/estop/test/test_launch_estop_it.py`

(실행 파일 이름은 설계 예시를 그대로 `estop_it.launch.py`로 정했다. `bringup/iponic_bringup/CMakeLists.txt`는 `launch/` 폴더를 통째로 설치하므로 고치지 않는다.)

**Interfaces:**
- Consumes: `pc.launch.py`(Task 6의 `estop_stub` · `estop_required` 인자 포함), Task 4의 `estop_node` 파라미터.
- Produces: `ros2 launch iponic_bringup estop_it.launch.py`. 모듈의 순수 함수 `include_arguments(get: Callable[[str], str]) -> dict[str, str]`(시험 대상), `estop_it_problems(get) -> list[str]`(비면 통과), `build_actions(get) -> list`.
  - 하는 일: ① **먼저** `estop_node`(`name="estop"`, 파라미터 `state_file`(비면 안 넘김) · `http_host` · `http_port`) ② `OnProcessStart(target_action=estop_node)`가 일어난 뒤에 `pc.launch.py`를 `include_arguments` 값으로 포함(가짜 Pode · 가짜 팔 · fleet) ③ `OnProcessExit(target_action=estop_node)`이면 `Shutdown()`(estop 노드가 죽으면 실행 전체가 끝남: 정지 길이 없는 채로 로봇만 도는 일이 없게). 프로세스 시작은 "준비 완료"가 아니므로 준비는 예행의 직접 확인(Task 9 손 확인 5의 ①)으로 본다.
  - 고정 인자: `use_fake=true`, `use_sim_clock=false`, `fake_central=false`, `monitor=false`, `bridge_stub=false`, `dock_node_robots=""`, `dock_wait_robots=""`, `estop_stub=false`, `estop_required=<estop_required 인자>`. 받는 인자(기본): `estop_state_file`(`""`), `estop_http_host`(`0.0.0.0`), `estop_http_port`(`8100`), `estop_required`(`true`), `scenario`(`real_three_orders`), `robots` · `fake_robots`(`pode1 pode2 pode3`), `fake_arms`(`arm_left arm_right arm_ship`, `none`이면 가짜 팔 없음), `params_file` · `contract_file`(`""`).
  - 거절: `estop_required`가 `true`가 아니면 `estop_it_problems`가 문제를 돌려주고 `RuntimeError`로 멈춘다(이 실행은 실제 노드가 있는 연동 시험용이라 로봇이 정지를 무시하면 안 됨, 설계 7장 · 1차 6장 3). 대역 · 가짜 central · 브리지 대역 · 실물 `pode_dock`은 띄우지 않는다.
  - 브리지 · central은 이 launch가 띄우지 않는다(지금처럼 별도 프로세스, `docs/개발_규칙.md` 실행 절). 머리말 주석에 5차 실행 순서를 적는다(설계 7장 "실제 estop 노드 우선"): DB → **이 launch(estop 노드가 먼저)** → 준비 확인 → 브리지 → central.

- [ ] **Step 1: 실패하는 시험** (`importorskip("launch_ros")` · `importorskip("ament_index_python")`. 파일은 **설치본**을 ament 색인으로 찾는다: `get_package_share_directory("iponic_bringup") + "/launch/estop_it.launch.py"`를 `importlib.util.spec_from_file_location`으로 읽고, 설치본이 없으면 건너뜀. 소스 경로를 읽지 않으므로 설치 경로(CMake 설치 · `package.xml` 의존)가 시험에 들어온다. `estop` 패키지의 `package.xml`에는 `iponic_bringup` 의존을 적지 않는다(순환))

```python
def test_include_arguments_are_the_fixed_it_set():
    args = mod.include_arguments(defaults)          # defaults: 위 기본값 사전의 .get
    assert args["use_fake"] == "true" and args["use_sim_clock"] == "false"
    assert args["fake_central"] == "false" and args["monitor"] == "false"
    assert args["bridge_stub"] == "false"
    assert args["dock_node_robots"] == "" and args["dock_wait_robots"] == ""
    assert args["estop_required"] == "true" and args["estop_stub"] == "false"
    assert args["scenario"] == "real_three_orders"

def test_estop_required_false_is_refused():
    assert mod.estop_it_problems(lambda n: "false" if n == "estop_required" else defaults(n))
    assert mod.estop_it_problems(defaults) == []

def test_estop_node_first_then_pc_after_start_and_shutdown_on_exit():
    actions = mod.build_actions(defaults)           # 경로 찾기는 미룸
    assert actions[0].node_executable == "estop_node" and actions[0].node_package == "estop"
    handlers = [a for a in actions if isinstance(a, RegisterEventHandler)]
    kinds = {type(h.event_handler).__name__ for h in handlers}
    assert kinds == {"OnProcessStart", "OnProcessExit"}
    exit_handler = next(h for h in handlers if type(h.event_handler).__name__ == "OnProcessExit")
    assert any(isinstance(a, Shutdown) for a in exit_handler.event_handler.entities)
    assert not any(getattr(a, "node_executable", "") == "estop_stub" for a in actions)

def test_estop_state_file_goes_to_node_when_given():
    get = lambda n: "/tmp/it/estop_state.json" if n == "estop_state_file" else defaults(n)  # noqa: E731
    node = mod.build_actions(get)[0]
    assert "/tmp/it/estop_state.json" in str(node.parameters)
```

(`build_actions(get)`은 `FindPackageShare`를 수행하지 않고 `PathJoinSubstitution`으로 `pc.launch.py` 경로를 만들어, 설치된 `iponic_bringup` 없이도 호출된다. `_setup(context)`는 `build_actions`를 부르기만 한다.)
- [ ] **Step 2:** `cd ~/iponic_ws && colcon build --packages-select iponic_bringup estop` 뒤 같은 환경에서 `PYTHONPATH=pc/estop python -m pytest pc/estop/test/test_launch_estop_it.py -q` → Expected: 파일이 없어 FAIL.
- [ ] **Step 3: 구현** 위 Interfaces대로. `pc.launch.py`는 이 Task에서 고치지 않는다(Task 6이 인자를 받게 했다). README(`pc/estop/README.md`)에는: 실행 파일 둘, 파라미터 표, 상태 파일 형식과 "저장이 실패하면 파일을 지운다(다음 켬은 BOOT 정지)", HTTP 예(`curl`), `ros2 service call /safety/release` 예, 비상정지 주소 설정은 `estop_url`(`-p estop_url:=http://<PC>:8100/estop`), 이 패키지에서 열지 않는 것(`/safety/set_lock`), 한계(지우기도 실패하면 오래된 값이 남을 수 있음, 대역 확인은 보증이 아님), ES-10 실행 순서와 임시 상태 파일 명령, 시험 명령을 적는다.
- [ ] **Step 4:** 통과. `ros2 launch iponic_bringup estop_it.launch.py --show-args`가 인자 목록을 보임(`cd ~/iponic_ws && colcon build --packages-select iponic_bringup estop` 뒤).
- [ ] **Step 5: 커밋** `git add bringup/iponic_bringup/launch/estop_it.launch.py bringup/iponic_bringup/package.xml pc/estop/README.md pc/estop/test/test_launch_estop_it.py` → `feat(bringup): 5차 통합 실행 파일 estop_it.launch.py — 실제 estop 노드 먼저 + 가짜 Pode · 팔, 대역 없음 (ES-10)`

### Task 8: CI에서 새 패키지 시험이 돌게

**Files:**
- Modify: `.github/workflows/ci.yml:160-175`(pytest 작업에 단계 하나), `:246-249`(`PKGS`에 `estop iponic_bringup`)
- Modify: `tools/ci/run_ros_local.sh:23-24`(`CI_PKGS`에 `estop iponic_bringup`)
- Modify: `docs/CI_안내.md:129`(순수 시험 명령 한 줄), `:194`(`ros` 대상 목록에 `estop iponic_bringup`)

(줄 번호는 `98aba33` 기준. 병합 뒤 `origin/dev`에서 다시 확인. `iponic_bringup`을 `PKGS`에 넣는 까닭: `pc/estop/test`의 launch 시험이 설치된 `iponic_bringup`을 읽는다. `estop`이 `iponic_bringup`을 선언하지 않으므로 두 이름을 함께 적어야 둘 다 설치된다.)

- [ ] **Step 1: 실패하는 확인** `grep -n 'estop' .github/workflows/ci.yml tools/ci/run_ros_local.sh docs/CI_안내.md` → Expected: 아무것도 안 나옴.
- [ ] **Step 2: 고침**
  - `ci.yml` pytest 작업, `pode_fsm 순수 시험` 단계 옆에 단계 하나: 이름 `estop 순수 시험 (ROS가 필요한 시험은 ros 작업에서)`, 같은 `if:` 조건, `run: PYTHONPATH=pc/estop python -m pytest pc/estop/test -q`. 순수 시험은 돌고 ROS 시험은 건너뛴다(ROS는 fixture · 모듈 안에서만 가져옴).
  - `ci.yml` `PKGS`에 `estop iponic_bringup`을 더한다(`colcon build --packages-up-to` · `colcon test --packages-select`가 같은 값을 씀). `estop`의 `setup.py`가 `tests_require=['pytest']`를 둬서 colcon이 pytest를 고른다.
  - `ci.yml` `ros` 작업 끝에 확인 단계: `colcon test-result --test-result-base build/estop --verbose`를 출력하고 `estop`의 시험 건수가 0이 아님을 단언(`pytest`가 실제로 골라져 돌았는지). 건너뜀이 있으면 도메인 · 환경 때문인지 로그로 본다.
  - `run_ros_local.sh` `CI_PKGS`에 `estop iponic_bringup`.
  - `docs/CI_안내.md`: 129번째 줄 근처 명령 목록에 `PYTHONPATH=pc/estop python -m pytest pc/estop/test -q  # estop 순수 시험`, 194번째 줄 `ros` 대상 목록에 `estop` · `iponic_bringup`.
- [ ] **Step 3: 확인** `python tools/ci/check_contract.py` → 심각 0. `grep -c estop .github/workflows/ci.yml`가 3 이상. YAML이 파싱되는지 `python -c "import yaml; yaml.safe_load(open('.github/workflows/ci.yml'))"`.
- [ ] **Step 4:** `bash tools/ci/run_ros_local.sh estop iponic_bringup`는 25분이 걸릴 수 있는 `colcon` 전체 대신 두 패키지만 돈다(빌드 + 시험 몇 분). 도메인은 스크립트가 42로 둔다. 통과 표시 확인, 이어 `colcon test-result --test-result-base build/estop --verbose`에서 시험 건수 0이 아닌지와 launch 시험이 건너뛰지 않았는지(설치본 사용) 확인.
- [ ] **Step 5: 커밋** `git add .github/workflows/ci.yml tools/ci/run_ros_local.sh docs/CI_안내.md` → `ci: 새 패키지 estop의 순수 시험을 pytest 작업에, 노드 · launch 시험을 ros 작업에 (ES-03)`

### Task 9: 전체 시험, 수집 검사, 빌드, 손 확인

- [ ] `pc/estop` 전체(ROS 켠 환경, 도메인 77): `source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash && source ~/venv/iponic/bin/activate && export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_DISCOVERY_SERVER; PYTHONPATH=pc/estop:pc/fleet_core:$PYTHONPATH python -m pytest pc/estop/test sim/fake_robots/test/test_launch_estop.py sim/fleet_gz_sim/test/test_launch_estop_args.py -q -rs` → 실패 0, 건너뜀은 도메인 6 · 환경 때문일 때만.
- [ ] ROS 없는 환경(CI와 같은 조건): `env -u AMENT_PREFIX_PATH -u PYTHONPATH bash -c 'source ~/venv/iponic/bin/activate; PYTHONPATH=pc/estop python -m pytest pc/estop/test -q'` → 순수 시험 통과, ROS 시험은 건너뜀(수집 오류 0, `conftest.py`가 ROS를 맨 위에서 가져오지 않음).
- [ ] 공통 수집 검사: `env -u AMENT_PREFIX_PATH -u PYTHONPATH bash -c 'source ~/venv/iponic/bin/activate; PYTHONPATH=pc/fleet_core:pc/service_bridge python -m pytest --collect-only -q pc/service_bridge/test'` 오류 0(이 PR은 브리지를 안 만지지만 규칙이라 한 번).
- [ ] `uvx "ruff==0.17.6" check pc/estop bringup/iponic_bringup/launch sim/fake_robots/launch sim/fleet_gz_sim/launch sim/fake_robots/test/test_launch_estop.py sim/fleet_gz_sim/test/test_launch_estop_args.py` 새 지적 0. `python tools/ci/check_contract.py`(심각 0), `bash tools/lint_ros.sh`(`package.xml` 검사 통과).
- [ ] `cd ~/iponic_ws && colcon build --packages-select estop iponic_bringup fake_robots fleet_gz_sim`(symlink 없이) 성공.
- [ ] **손 확인**(도메인 77, 상태 파일은 `/tmp` 아래 시험용 경로 `/tmp/estop_hand/estop_state.json`. 실제 `~/.ros/estop_state.json`은 건드리지 않음):
  1. `ros2 run estop estop_node --ros-args -p state_file:=/tmp/estop_hand/estop_state.json -p http_port:=8100` → 파일이 없었으므로 로그 `active=True source=BOOT`(로그의 `state_file=` 절대 경로가 위와 같음), `ros2 topic echo --once /safety/estop --qos-durability transient_local --qos-reliability reliable`로 확인.
  2. 해제: 위 `stamp`로 `ros2 service call /safety/release fleet_interfaces/srv/EStopRelease "{request_id: 'h1', stamp: {sec: <sec>, nanosec: <nanosec>}}"` → `accepted=True`. 같은 호출을 다시 → 같은 답. 틀린 `stamp` → `INVALID_REQUEST`. `nanosec: 1000000000` → `INVALID_REQUEST`(`invalid stamp`).
  3. `curl -i -X POST localhost:8100/estop -H 'Content-Type: application/json' -d '{"source":"ADMIN"}'` → 200 JSON. 한 번 더 → `already_active: true`. `curl -i -X OPTIONS localhost:8100/estop -H 'Origin: http://localhost:8000' -H 'Access-Control-Request-Method: POST'` → 204 + CORS 머리. `curl -i localhost:8100/estop`(GET) → 405 + CORS 머리. `curl -i -X POST localhost:8100/release -d '{}'` → 404.
  4. 노드를 끄고 다시 켬 → 같은 `stamp`로 다시 발행. 파일을 지우거나 `echo '{' > /tmp/estop_hand/estop_state.json`으로 깨고 다시 켬 → `BOOT` 정지.
  5. ES-10 예행(박정욱 님 확인 사항). 실행마다 `export ESTOP_IT_STATE=$(mktemp -d)/estop_state.json`로 임시 상태 파일을 정하고 시작 로그 · 끝 확인에서 같은 절대 경로를 쓴다.
     - **진입 조건 (시험 5로 들어가기 전에 모두 충족)** — ㉮ 이 PR의 launch 시험(Task 6)이 통과. ㉯ `feat/e-stop-core-fleet`의 로봇 노드가 `estop_required`를 선언함: launch를 띄운 뒤 `ros2 param get /fake_pode1 estop_required`(pode2 · pode3 · `/fake_workcell` · `/fake_arm_ship`도)가 `Boolean value is: True`. "Parameter not set"이면 로봇 구현이 아직 없는 것이니 ES-10 시험 5를 진행하지 않고 그 범위만 "미확인"으로 적는다(이 PR 병합은 막지 않음). ㉰ 가짜 팔의 `estop` 반응 구현(`feat/e-stop-core-fleet`)이 들어와 있음.
     - ① 실행 순서: DB → `ros2 launch iponic_bringup estop_it.launch.py estop_state_file:=$ESTOP_IT_STATE` → **준비 확인** → 브리지 → central. 준비 확인은 직접 본다: `ros2 topic info /safety/estop -v`에서 Publisher가 **정확히 하나**이고 노드 이름 `estop`, 타입 `fleet_interfaces/msg/EStop`, QoS Reliable · Transient Local · depth 1; `ros2 service call /safety/release fleet_interfaces/srv/EStopRelease "{request_id: 'probe', stamp: {sec: 0, nanosec: 0}}"`가 `INVALID_REQUEST`(`stamp mismatch`)로 **응답**함(서비스가 살아 있음).
     - ② `python scripts/check_interfaces.py --mode real --wait-s 8 --skip estop_set_lock`에서 `/safety/estop` · `/safety/release` 줄에 오류 없음(다른, 이 환경에 없는 항목의 오류는 이 PR 밖). 이 검사는 발행자 수를 보지 않으므로 ①의 `topic info`가 발행자 확인이다.
     - ③ `estop_required:=false`로 부르면 launch가 멈춤. ④ 대역을 같은 실행에 띄우면(`ros2 run estop estop_stub`) 뜨지 않고 `ros2 topic info /safety/estop -v`의 발행자는 여전히 `estop` 하나. ⑤ `estop` 노드 프로세스를 죽이면 launch 전체가 끝남. ⑥ 끝 확인: `python -c "import json,sys; print(json.load(open(sys.argv[1]))['active'])" $ESTOP_IT_STATE`.
- [ ] 끝나기 전 내가 띄운 노드 · 셸 정리(백그라운드 `ros2 run` · `launch`가 남지 않았는지 `bash ~/.claude/hooks/bg-check.sh --print`).

## 설계 절 → Task 대응

| 설계 절 | 내용 | Task |
|---|---|---|
| 1장 범위 · 상태 표 | B안 · [비상정지] 길(HTTP 직접) · 락 길 조건부 | Task 3(HTTP), 락 길은 끝 메모 |
| 2장 구성 표 | `pc/estop` · `estop_node` · `estop_stub` · 상태 파일 | Task 1 ~ 5 |
| 2장 정지 1 · 2번 | `POST /estop`(CORS, 정지만) · 파일 먼저(원자적) → 발행 · `BOOT` · 이미 `active`면 200 | Task 1 · 2 · 3 · 4 |
| 2장 정지 3 · 4번 | 로봇 · fleet · 브리지 · 화면의 반응 | 다른 PR(`feat/e-stop-core-fleet` · `feat/e-stop-bridge-web`) |
| 2장 락 | `/safety/set_lock` 흐름 | 결정 1 묶음 — 끝 메모 |
| 2장 해제 | `/safety/release`, 같은 `stamp`일 때만 파일 `active=false` → 발행 | Task 2 · 4 |
| 2장 해제 뒤 PAUSE 세 겹 | 브리지 · fleet · 로봇의 몫 | 다른 PR |
| 2장 하나씩 꺼졌을 때(estop 노드 줄) | 꺼지면 [비상정지] 안 됨(한계 2), 다시 켜면 저장 값 | Task 1(재발행) · Task 9 손 확인 4 |
| 3장 `EStop`/`EStopRelease` 형 · `stamp` 단조 · 새 토픽 · 서비스 · 거절 규칙 | 노드가 contract대로 열고 규칙을 지킴 | Task 1 · 2 · 4. contract 변경은 #73 |
| 3장 `SetLock` · `StandBox` · 사유 코드 · `Dock` · 판 번호 | estop 노드 몫이 아님 | 다른 PR · #73 |
| 4-1 ~ 4-5 | 브리지 · DB | 다른 PR. 4-3의 estop 노드 쪽(처음 답 · `INVALID_REQUEST` · 정지 중이 아닌 `set_lock`)은 Task 2 · 끝 메모 |
| 5 · 6 · 8장 | 주문 정리 · 화면 · 마감 | 다른 PR(화면이 받는 `estop_url`은 외부 인터페이스 표의 HTTP 주소) |
| 7장 ES-10 문단 | 새 실행 파일 · `estop_required:=true` 명시 · 대역 선택 인자 · 가짜 central · `pode_dock` 없음 | Task 6(대역 인자 · 전달) · Task 7(실행 파일). 로봇이 값을 읽는 쪽은 `feat/e-stop-core-fleet`(RQ-F10) |
| 7장 ES-06 · 07 · 08 · 09 | 로봇 · fleet | 다른 PR · 담당자 |
| 9장 차례 3 | `pc/estop` · 대역 · 시험 · ES-10 · +1 ns · `test_stamp_unique_on_clock_back` | Task 1 ~ 9 |
| 9장 시험 5 진입 조건 4 | 실제 estop 노드 + 가짜 Pode + 가짜 팔, 대조 실행 | Task 7(실행 파일) · Task 9 손 확인 5의 진입 조건. 대조 실행 · 측정은 예행 |
| 10장 estop 노드 줄 | 파일 없음 · 깨짐 · 저장 값 재발행 · HTTP 정지만 · 해제 `stamp` · 처음 답 | Task 1 · 2 · 3 · 4 |
| 10장 estop 노드 줄 중 `set_lock` | 정지 중에만 · `UNKNOWN_TARGET` · `ROBOT_TIMEOUT` | 결정 1 묶음 — 끝 메모 |
| 10장 v0.2 시험 셋 | `test_release_bound_to_stamp` · `test_stamp_unique_on_clock_back` · `test_release_replay_after_restart` | Task 2(셋 모두) |
| 11장 한계 2 · 12 · 14 | estop 노드가 죽으면 누름 실패 · 처음 답 미저장 · 새 화면 주소 | 알고 둠. 12는 Task 2가 시험으로 확인 |
| 12장 D-05 · 2차 결정 4 | 이름 셋 · `stamp` 규칙 | Task 2 · 4 |

## 계획 판단과 열린 질문

**계획 판단** (설계가 비운 곳에서 고른 것)

| 고른 것 | 까닭 |
|---|---|
| HTTP는 표준 라이브러리 `http.server` | 정지 길 한가운데라 pip 의존 없이 `apt`만으로 떠야 하고, 길이 하나라 프레임워크가 필요 없음. fastapi · uvicorn은 브리지 · 로그 서버가 씀 |
| 기본 포트 8100, 호스트 `0.0.0.0` | 브리지 8000 · 로그 서버 8090 · 브리지 시험 8097과 겹치지 않음. 화면이 다른 PC에서도 부르므로 모든 주소에서 받음. 주소 설정 이름은 `estop_url`(12-17 사용자 결정 4) |
| `POST /estop`은 본문이 깨지거나 느려도 정지를 받고 `source`는 `ADMIN`으로 맞춤 | 안전 쪽. 모르는 `source` · `BOOT`는 HTTP로 만들 수 없음. 본문 읽기는 1 KiB · 3초 한도 |
| 상태 파일 `stamp_ns` 정수 하나 | 비교 · 저장이 단순. 사람이 `active`만 읽으면 됨. ROS `Time` 범위(`MAX_STAMP_NS`)를 넘으면 깨진 파일로 봄 |
| 해제로 생긴 값의 `source`는 `ADMIN` | contract가 `ADMIN`을 "[비상정지] · [비상정지 해제]"로 정의 |
| 처음 답 표는 메모리에 최근 32건, 저장 실패 답도 처음 답으로 굳음 | IR-21 로봇 쪽 32건과 같은 크기. 같은 `request_id`는 늘 같은 네 칸(IR-20 · IR-21). 재시작 · 밀려난 키는 `stamp` 묶임이 막음(설계 한계 12). 저장 실패를 고치려면 새 키 |
| **저장이 실패하면 상태 파일을 지움**(`invalidate`) | 오래된 `active=false`나 교체만 된 파일이 남아 재시작으로 정지가 풀리는 길을 막음. 정지는 메모리에서 바로 나가고, 파일이 없으면 다음 켬이 `BOOT` 정지. 지우기마저 실패하면 로그만(한계) |
| 저장 완료 = 파일 `fsync` + 교체 + 폴더 `fsync` | 전원 차단 뒤에도 이름 바꾸기가 남도록. 폴더 `fsync` 실패도 저장 실패로 보고 같은 규칙(파일 지움)을 따름 |
| 잠금 안에서 판정 → 저장 → 발행, 잠금 대기 한도 없음 | 파일 · 메모리 · 마지막 발행이 늘 같음이 먼저. 저장이 느리면 정지 HTTP가 그만큼 기다리는 비용은 받아들임(디스크가 멎으면 어차피 노드가 위험) |
| 꺼질 때 HTTP 요청 스레드를 기다린 뒤 발행기를 정리 | 이미 정리된 발행기를 요청이 부르는 일을 막음. 기다림의 상한은 소켓 읽기 한도 |
| 대역은 다른 발행자가 보이면 뜨지 않음 | LATCHED depth 1이라 대역이 진짜 정지를 덮을 수 있음. 설계의 "한 실행에 함께 띄우지 않음"을 한 줄 코드와 launch가 받쳐 줌. 예행에서 발행자 수를 직접 확인 |
| 대역 선택 인자와 `estop_required` 전달은 이 PR(12-17 사용자 결정 1) | 로봇이 값을 읽는 `feat/e-stop-core-fleet`보다 먼저 들어가야 5차 실행 인자가 서 있음. 기본은 둘 다 `false`(지금 실행이 바뀌지 않음), `true`로 바꾸는 것은 core-fleet |
| ES-10는 estop 노드(먼저) + `pc.launch.py`(가짜 Pode · 팔 · fleet), 브리지 · central은 따로 | 지금 실행 관행(`docs/개발_규칙.md`, `tools/run/tmuxp_fleet_fake.yaml`)과 같음. 브리지는 DB와 uvicorn이 있어 launch에 넣지 않음. estop 노드가 죽으면 launch 전체가 끝남 |
| 순수 시험을 CI `pytest` 작업에 한 단계 더함 | `pode_fsm`과 같은 선례. 판단 시험이 `ci-ros` 라벨 없이도 돔 |
| `comm_log`를 붙이지 않음 | 설계에 없음. 정지 길에 의존을 늘리지 않음 |

**다른 PR** (이 계획의 몫이 아닌 것, 리뷰와 결정에서 나온 것)

- `feat/e-stop-core-fleet`: 잃은 팔 결과는 기다리지 않고 바로 `HELD(ESTOP)`, 늦게 온 결과는 수량만 기록하고 자동 출고 안 함(12-17 사용자 결정 2). 코드 병합과 실제 사용(활성 배포) 분리: es04 마이그레이션 · `feat/e-stop-bridge-web` 뒤에 실제 사용, 그 전 정지 시험은 격리된 시험 DB(12-17 사용자 결정 3). 가짜 출고 팔은 해제 뒤 `ERROR`로 남고 새 교환도 막음, 락 복귀 절차는 "미검증"(12-17 사용자 결정 5). 필요한 DB 권한은 es04 마이그레이션에, 서비스 계정 확인은 "미검증"으로 C-14 담당에게(12-17 사용자 결정 6). 이 PR 뒤에 병합(12-17 사용자 결정 1).
- `feat/e-stop-bridge-web`: 설계의 `--estop-url` 표기를 ROS 파라미터 `estop_url`로 고침(12-17 사용자 결정 4).

**열린 질문** (상황 | 제안)

| 상황 | 제안 |
|---|---|
| ~~`estop_required` 전달~~ | **결정(12-17)**: 이 PR의 Task 6이 `pc.launch.py` → `fakes.launch.py` → 로봇 노드 파라미터로 넘기고, 로봇 노드가 값을 받는지 확인을 ES-10 시험 5 진입 조건으로 둠(Task 9 손 확인 5) |
| ~~대역 선택 인자(설계 7장)~~ | **결정(12-17)**: `fakes.launch.py` · `gz.launch.py` · `run_scenarios.sh` · `pc.launch.py`에 `estop_stub` 인자를 이 PR에서 더함(Task 6). 기본값을 `true`로 바꾸는 것은 `feat/e-stop-core-fleet` |
| `check_interfaces.py --mode real`은 `/safety/set_lock`이 없으면 오류로 봄 | ES-10 확인 때 `--skip estop_set_lock`(발행자 수는 `ros2 topic info -v`로 따로 봄). 결정 1 묶음(락 길)을 넣기로 하면 이 skip을 뺌 |
| ~~기본 포트 8100~~ | **결정(12-17)**: 8100 확정, 주소 설정은 ROS 파라미터 `estop_url`로 통일(12-17 사용자 결정 4) |
| `CLAUDE.md` · `AGENTS.md` 표에 `pc/estop/README.md` 줄 | 병합 뒤 사용자가 정함(두 파일을 같이 고쳐야 해서 이 PR의 완료 조건에서 뺌) |

## 결정 1 묶음(락 길)을 넣기로 하면 더할 곳 (본문 Task 아님)

- `pc/estop/estop/state.py`에 락 기록: Pode별 "풀림" 집합. [락 해제] 요청을 로봇에 보내는 순간 넣고, [락 잠금]이 `accepted`로 돌아올 때만 빼며, 답 없음 · 처리 중은 풀림으로 셈. `release()`는 집합이 비어 있지 않으면 `LOCK_RELEASED`로 거절(설계 4-3). 락 명령과 해제는 하나씩 차례로.
- `pc/estop/estop/estop_node.py`에 `/safety/set_lock` 서비스(`contract.name("estop_set_lock")`, `SetLock`): 정지 중이 아니면 `accepted=false` · `INVALID_REQUEST` · `detail="not in estop"`, 모르는 로봇은 `UNKNOWN_TARGET`, 로봇 `/{robot}/set_lock`을 직접 불러 답을 그대로(무응답 `ROBOT_TIMEOUT`), 같은 `request_id`는 처음 답. 대상은 Pode 셋.
- 시험: `pc/estop/test/test_node.py`에 `set_lock` 줄(정지 중에만 · 로봇 답 그대로 · `UNKNOWN_TARGET` · `ROBOT_TIMEOUT`), `test_core.py`에 `test_release_blocked_when_lock_unobservable`의 estop 노드 쪽. Task 4의 `test_node_opens_only_the_contract_names`가 `/safety/set_lock`이 열려 있어야 하는 쪽으로 뒤집힘. ES-10 확인의 `--skip estop_set_lock`을 뺌.

## 계획 판 기록

| 판 | 날짜 | 내용 |
|---|---|---|
| v0.1 | 2026-12-17 | 처음 씀(설계 v0.2 · 기준 커밋 `cbc8583`). Task 0 ~ 8, 외부 인터페이스 표, 결정 1 묶음 메모 |
| v0.2 | 2026-12-17 | codex 계획 검토 반영, 사용자 결정 1 ~ 6. 기준 커밋을 `dev` `98aba33`으로, 브랜치를 worktree `/home/ane/dev_ws/roscamp-work` 하나로. **Task 0**: 같은 `origin/dev` 참조에서 contract 1.10 · 타입 파일 · #73 · #82 병합 확인. **Task 1**: 파일 `fsync` → 교체 → 폴더 `fsync`, `invalidate`, `ns_from_time` · `MAX_STAMP_NS`, 버전 `true` · 범위 밖 시각은 깨진 파일, 발행 순간 디스크 값 확인(`published.disk`), `test_stamp_unique_on_clock_back`을 Task 2로 옮김, `tests_require`. **Task 2**: 저장 실패는 파일을 지워 BOOT(정지 · 해제 · 교체 뒤 실패 시험), 같은 정지 다시 누르면 저장 재시도, 같은 키는 처음 답 네 칸(저장 실패 답도 굳음), `invalid stamp`, 해제 · 정지 겹침 시험. **Task 3**: 404 · 405 · CORS 표 통일(모르는 메서드 포함), 정지 중 금지 경로 불변 확인, 본문 읽기 한도, 꺼질 때 진행 중 요청 기다림. **Task 4**: 서비스의 비정규 `Time` 거절, 범위 밖 파일 BOOT, 발행자 하나 · 이름 · 타입 · QoS 확인, `ros_node`를 `conftest.py`(지연 import)로, 꺼짐 순서. **Task 5**: 거절 시험을 발행자 목록 · `false` 한 건도 없음으로. **Task 6(새)**: 대역 선택 인자 `estop_stub` · `estop_required` 전달(`pc.launch.py` · `fakes.launch.py` · `gz.launch.py` · `run_scenarios.sh`)과 로봇 노드가 실제 받는 파라미터 파일 확인 시험. **Task 7(옛 6)**: estop 노드 먼저 · `OnProcessStart` · 종료 시 전체 종료, 설치본 launch 시험, 실행 순서 DB → launch → 준비 확인 → 브리지 → central. **Task 8(옛 7)**: `PKGS`에 `iponic_bringup` 추가, ROS 시험 실제 실행 확인. **Task 9(옛 8)**: ES-10 명령에 임시 상태 파일, 시험 5 진입 조건(로봇 노드 파라미터), 준비 확인(발행자 하나 · 서비스 응답), Minor(Task 0 · Step 기대 결과 · ruff E 한 줄 한 문장). 열린 질문 1 · 2 · 4는 결정(12-17)으로 닫음. 반영하지 않은 리뷰 항목 없음 |
| v0.2 (12-17 보탬) | 2026-12-17 | 결정 표기만 고침: 사용자 결정은 "12-17 사용자 결정 N", 설계 결정은 그대로(머리 "결정 표기" 줄). 내용 · Task는 판 그대로 |
