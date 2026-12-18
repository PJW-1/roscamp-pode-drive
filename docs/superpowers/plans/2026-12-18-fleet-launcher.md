# 주행 관제 실행 프로그램 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

- **판:** v0.2 (2026-12-18)
- **브랜치:** `feat/fleet-launcher`, worktree `/home/ane/dev_ws/roscamp-fleet-launcher` (설계 커밋 `7f0f787`)

**Goal:** 이 PC에서 창 하나로 Pode · Phody · Phony 실물/목업과 디스커버리 서버를 고르고, 주행 관제(비상정지 노드 포함)를 tmux 세션 `iponic-fleet`으로 켜고 끈다.

**Architecture:** 판단은 ROS · tkinter 없는 `fleet_launcher_core.py`(순수 함수)에, 명령 실행(tmux · ps · ss · ros2 CLI)은 실행기를 주입받는 `fleet_launcher_sys.py`에, 화면은 `fleet_launcher.py`(tkinter)에 둔다. 창은 tmux 세션을 만들고 그 셸에 `estop_it.launch.py` 명령을 보낼 뿐이라 창을 닫아도 주행 관제는 돈다. 상태는 2초마다 세션과 두 프로세스(세션 자손)를 읽어 정한다.

**Tech Stack:** 시스템 python3(3.12) + tkinter(Tk 8.6), 표준 라이브러리만. pytest(ROS 없이), tmux, `ps`, `ss`, ROS 2 Jazzy CLI.

**Spec:** `docs/superpowers/specs/2026-12-18-fleet-launcher-design.md` (v0.4). 구현자는 계획과 설계를 함께 읽는다.

## Global Constraints

- 새 의존 패키지 없음. `fleet_launcher_core.py` · `fleet_launcher_sys.py`는 `rclpy` · `launch` · `tkinter`를 import하지 않는다(CI pytest는 ROS 없이 돎).
- 세션 이름 `iponic-fleet`, 창 이름 `fleet`, tmux 기본 소켓, `tmux new-session -d`.
- 띄우는 명령은 `estop_it.launch.py`에 `fake_robots:=` · `fake_arms:=`만 넘긴다. `estop_state_file` · `scenario` · `dock_*` · 포트는 넘기지 않는다.
- `fake_robots`: Pode 목업 → `pode1 pode2 pode3`, 실물 → `none`. `fake_arms`: Phody 목업 → `arm_left arm_right`, Phony 목업 → `arm_ship`, 목업인 것만 이 순서로 이어 붙이고 둘 다 실물이면 `none`.
- 망 목록이 오류 없이 비면 막지 않고 알림만. 시간 초과 · 명령 오류만 멈춘다.
- 비상정지 포트 8100 고정. 망 검사 시간 제한 15초, 켜짐 판정 30초, 상태 읽기 2초.
- 서버 주소는 `IPv4:포트` 하나(포트 1 ~ 65535). 빈 칸 · 쉼표 목록은 거절.
- 작업 공간: 환경 변수 `IPONIC_WS`가 있으면 그것, 없으면 `~/iponic_ws`. `install/setup.bash`가 없으면 멈춤.
- 설정 파일 `~/.config/iponic/fleet_launcher.json`, 처음 값은 모두 목업 · 서버는 기본 주소(`tools/net/net_ds.sh`의 `DS_FLEET=` 줄 값, 지금 `192.168.0.252:11811`). 주소를 코드에 적지 않는다.
- 상태 글과 색: 꺼짐(회색) · 켜는 중(노랑) · 켜짐(녹색) · 끄는 중(노랑) · 이상(빨강). 버튼: 꺼짐 "실행", 켜짐 · 이상 "정지", 켜는 중 · 끄는 중은 누를 수 없음.
- 화면 글에 내부 이름 · 코드 값(`fleet`, `estop_it`, `fake_robots` 등)을 쓰지 않는다. tmux 세션 이름과 `tmux attach` 명령은 사람이 쳐야 하므로 쓴다.
- 남이 띄운 세션 · 프로세스는 끄지 않는다. 정지는 `tools/run/stop_1cha.sh iponic-fleet`만.
- 시험 중 이 PC의 실가동(tmux `iponic-ds` · `iponic-real` · `iponic-fake` · `iponic-log`, DB 컨테이너)을 끄거나 건드리지 않는다. 실제로 켜고 끄는 확인은 사용자와 함께 한다(Task 5 Step 7).
- ruff `E` · `F` · `I` · `B`로 검사한다(`E501` 줄 길이는 저장소 `ruff.toml`에서 끔).

## Review Focus

1. 서버 칸에 앞뒤 공백 · 줄바꿈이 붙은 값(`" 192.168.0.168:11811\n"`)은 다듬어 받고, 호스트 이름(`localhost:11811`) · 범위 밖 숫자(`256.1.1.1:11811`, `…:0`, `…:70000`)는 거절한다 — Task 1 `test_check_server_*`.
2. 설정 파일이 깨졌거나(JSON 아님) 키가 빠졌거나 값이 이상해도 창이 뜨고 처음 값을 쓴다 — Task 1 `test_load_settings_*`.
3. `grep fleet_manager_node`나 편집기로 연 같은 이름 파일은 "돌고 있는 주행 관제"로 세지 않는다 — Task 2 `test_is_exe_*`.
4. 서버 주소가 틀려 노드 목록이 오류 없이 빈 값으로 오면 막지 않되 서버 주소를 확인하라는 알림을 보인다(설계 5.3, 8장 7) — Task 3 `test_network_empty_notes`.
5. 작업 공간 · 저장소 경로에 공백이 있어도 셸 명령이 깨지지 않고, tmux 서버가 아예 없을 때(`list-panes -a` 실패) 세션 없음으로 본다 — Task 1 `test_shell_lines_quotes_paths`, Task 4 `test_pane_sessions_no_server`.

---

## 파일

| 파일 | 맡는 일 |
|---|---|
| `tools/run/fleet_launcher_core.py` (새) | 상수, 고른 값(`Choice`), 인자 · 셸 명령 만들기, 입력 검사, 설정 읽기 · 쓰기, 프로세스 · 상태 판정, 망 목록 판정, 화면 알림 글 |
| `tools/run/fleet_launcher_sys.py` (새) | 실행기 주입 `Probe`(tmux · ps · ss · ros2 CLI · stop_1cha.sh 호출), `observe` · `prechecks` |
| `tools/run/fleet_launcher.py` (새) | tkinter 창, 작업 스레드, 2초 상태 읽기 |
| `tools/run/test/test_fleet_launcher_core.py` (새) | core 시험 |
| `tools/run/test/test_fleet_launcher_sys.py` (새) | sys 시험(가짜 실행기 · 가짜 Probe) |
| `.github/workflows/ci.yml` | pytest 작업에 단계 하나 |
| `docs/CI_안내.md` | 4-2 명령 줄 하나, 검사 표의 묶음 수 7 → 8 |
| `docs/개발_규칙.md` | 실행 절에 "주행 관제 실행 창" 짧은 절 |

시험 명령(ROS 없이, 저장소 뿌리에서). 이 계획의 모든 "시험 실행"은 이 꼴이다:

```bash
cd /home/ane/dev_ws/roscamp-fleet-launcher
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=tools/run ~/venv/iponic/bin/python -m pytest tools/run/test -q
```

---

### Task 1: core — 고른 값 · 인자 · 셸 명령 · 입력 검사 · 설정

**Files:**
- Create: `tools/run/fleet_launcher_core.py`
- Test: `tools/run/test/test_fleet_launcher_core.py`

**Interfaces:**
- Produces:
  - 상수 `SESSION = "iponic-fleet"`, `WINDOW = "fleet"`, `ESTOP_PORT = 8100`, `NET_TIMEOUT_S = 15`, `START_TIMEOUT_S = 30`, `POLL_S = 2`, `SETTINGS_REL = ".config/iponic/fleet_launcher.json"`(홈 기준).
  - `@dataclass(frozen=True) class Choice: pode_mock: bool = True; phody_mock: bool = True; phony_mock: bool = True; server: str = ""`
  - `launch_args(c: Choice) -> dict[str, str]` — 키 `fake_robots` · `fake_arms`.
  - `check_server(text: str) -> tuple[str | None, str | None]` — (다듬은 값, 오류 글). 둘 중 하나만 None 아님.
  - `resolve_workspace(env: Mapping[str, str], home: Path) -> tuple[Path, str | None]` — (경로, 오류 글).
  - `shell_lines(repo: Path, ws: Path, c: Choice) -> list[str]` — tmux 셸에 보낼 세 줄.
  - `default_server(repo: Path) -> str` — `repo/tools/net/net_ds.sh`에서 `^DS_FLEET=(\S+)` 줄 값(뒤 주석 제외). 파일 · 줄이 없으면 `""`.
  - `load_settings(path: Path, default_server: str) -> Choice` — 파일이 없거나 서버 칸이 이상하면 서버는 `default_server`. `save_settings(path: Path, c: Choice) -> None`.

- [ ] **Step 1: 실패하는 시험을 쓴다**

시험 파일의 import는 파일 맨 위 한 묶음에 한 줄 한 문장으로 둔다(ruff `E401` · `E402` · `I001`). Task 2 · 3은 새 이름을 이 묶음의 `from fleet_launcher_core import (...)`에 더한다.

```python
import itertools
from pathlib import Path

import pytest

from fleet_launcher_core import (Choice, check_server, default_server, launch_args,
                                 load_settings, resolve_workspace, save_settings, shell_lines)

@pytest.mark.parametrize("pode,phody,phony", list(itertools.product([True, False], repeat=3)))
def test_launch_args_eight_combos(pode, phody, phony):
    a = launch_args(Choice(pode, phody, phony, "1.2.3.4:11811"))
    assert a["fake_robots"] == ("pode1 pode2 pode3" if pode else "none")
    arms = (["arm_left", "arm_right"] if phody else []) + (["arm_ship"] if phony else [])
    assert a["fake_arms"] == (" ".join(arms) or "none")
    assert set(a) == {"fake_robots", "fake_arms"}

def test_check_server_ok_and_trimmed():
    assert check_server(" 192.168.0.168:11811\n") == ("192.168.0.168:11811", None)
    assert check_server("10.0.0.1:1")[1] is None and check_server("10.0.0.1:65535")[1] is None

@pytest.mark.parametrize("bad", ["", "   ", "localhost:11811", "256.1.1.1:11811", "1.2.3:11811",
                                 "1.2.3.4", "1.2.3.4:0", "1.2.3.4:70000", "1.2.3.4:x",
                                 "1.2.3.4:11811,1.2.3.5:11811", "1.2.3.4:11811;1.2.3.5:11811"])
def test_check_server_rejects(bad):
    value, err = check_server(bad)
    assert value is None and err

def test_check_server_messages():
    assert "넣으세요" in check_server("")[1]
    assert "하나만" in check_server("1.2.3.4:1,1.2.3.5:1")[1]
    assert "IP:포트" in check_server("localhost:11811")[1]

def test_resolve_workspace(tmp_path):
    (tmp_path / "ws/install").mkdir(parents=True)
    (tmp_path / "ws/install/setup.bash").write_text("")
    assert resolve_workspace({"IPONIC_WS": str(tmp_path / "ws")}, tmp_path) == (tmp_path / "ws", None)
    path, err = resolve_workspace({}, tmp_path)          # 없으면 ~/iponic_ws
    assert path == tmp_path / "iponic_ws" and "빌드되지 않았습니다" in err and str(path) in err

def test_shell_lines(tmp_path):
    lines = shell_lines(Path("/r"), Path("/w"), Choice(True, False, True, "1.2.3.4:11811"))
    assert lines[0] == "cd /r"
    assert lines[1] == "export IPONIC_REPO=/r IPONIC_WS=/w FLEET_DS=1.2.3.4:11811"
    assert lines[2] == ("source tools/run/pane_env.sh ros real && ros2 launch iponic_bringup "
                        "estop_it.launch.py 'fake_robots:=pode1 pode2 pode3' fake_arms:=arm_ship")

def test_shell_lines_quotes_paths():
    lines = shell_lines(Path("/a b/r"), Path("/c d/w"), Choice(server="1.2.3.4:11811"))
    assert lines[0] == "cd '/a b/r'" and "IPONIC_WS='/c d/w'" in lines[1]

def test_settings_round_trip(tmp_path):
    p = tmp_path / "x/fleet_launcher.json"
    c = Choice(False, True, False, "1.2.3.4:11811")
    save_settings(p, c)
    assert load_settings(p, "9.9.9.9:11811") == c

def test_default_server(tmp_path):
    (tmp_path / "tools/net").mkdir(parents=True)
    (tmp_path / "tools/net/net_ds.sh").write_text("# x\nDS_FLEET=10.0.0.9:11811   # 0번\nDS_CENTRAL=\n")
    assert default_server(tmp_path) == "10.0.0.9:11811"
    assert default_server(tmp_path / "none") == ""

def test_default_server_real_file_is_valid():
    repo = Path(__file__).resolve().parents[3]
    assert check_server(default_server(repo))[1] is None

@pytest.mark.parametrize("text", [None, "not json", "[]", '{"pode": "real"}',
                                  '{"pode": 3, "phody": "x", "phony": null, "server": 5}'])
def test_load_settings_falls_back(tmp_path, text):
    p = tmp_path / "s.json"
    if text is not None:
        p.write_text(text)
    c = load_settings(p, "9.9.9.9:11811")
    assert isinstance(c, Choice) and isinstance(c.server, str)
    if text in (None, "not json", "[]", '{"pode": 3, "phody": "x", "phony": null, "server": 5}'):
        assert c == Choice(server="9.9.9.9:11811")
```

설정 파일 꼴: `{"pode": "mock"|"real", "phody": …, "phony": …, "server": "…"}`. 키 하나가 빠지거나 값이 이상하면 그 칸만 처음 값(목업 · 기본 주소 `default_server`)을 쓴다. 서버 칸은 저장한 글(문자열)을 그대로 돌려준다(검사는 [실행] 때).

- [ ] **Step 2: 시험이 실패하는지 본다** — 시험 명령. Expected: `ModuleNotFoundError: fleet_launcher_core`.

- [ ] **Step 3: `fleet_launcher_core.py`에 위 Interfaces를 만든다**

오류 글은 이대로 쓴다.
- 빈 칸: `디스커버리 서버 주소를 넣으세요(IP:포트)`
- 쉼표 · 세미콜론: `디스커버리 서버 주소는 하나만 넣습니다`
- 그 밖: `디스커버리 서버 주소는 IP:포트 모양이어야 합니다`
- 작업 공간: `주행 관제가 빌드되지 않았습니다({경로}에 install/setup.bash 없음)`

IPv4는 `ipaddress.IPv4Address`로 검사하고 네 칸 점 표기만 받는다. 셸 인용은 `shlex.quote`. `save_settings`는 부모 폴더를 만들고 UTF-8 JSON으로 쓴다.

- [ ] **Step 4: 시험 통과 확인** — 시험 명령. Expected: 모두 PASS. ruff: `~/.local/bin/uvx "ruff==0.17.6" check tools/run` → `All checks passed!`

- [ ] **Step 5: 커밋**

```bash
git add tools/run/fleet_launcher_core.py tools/run/test/test_fleet_launcher_core.py
git commit -m "feat(tools): 주행 관제 실행 창 판단 — 인자 · 서버 주소 · 설정"
```

---

### Task 2: core — 프로세스 · 상태 판정과 알림 글

**Files:**
- Modify: `tools/run/fleet_launcher_core.py`
- Test: `tools/run/test/test_fleet_launcher_core.py`

**Interfaces:**
- Consumes: Task 1 상수.
- Produces:
  - `@dataclass(frozen=True) class Proc: pid: int; ppid: int; args: str`
  - `parse_ps(text: str) -> list[Proc]` — `ps -eo pid=,ppid=,args=` 출력. 읽지 못하는 줄은 건너뜀.
  - `is_exe(args: str, exe: str) -> bool`
  - `descendants(roots: Iterable[int], procs: Sequence[Proc]) -> set[int]` — 뿌리 포함.
  - `owner_session(pid: int, procs: Sequence[Proc], pane_sessions: Mapping[int, str]) -> str | None` — 조상을 따라 올라가 처음 만난 tmux 창 셸의 세션 이름.
  - `@dataclass(frozen=True) class Observation: session: bool; fleet: bool; estop: bool`
  - `class Status(Enum): OFF = "꺼짐"; STARTING = "켜는 중"; ON = "켜짐"; STOPPING = "끄는 중"; FAULT = "이상"`
  - `status_from(obs: Observation, start_deadline: float | None, now: float) -> Status` — OFF · STARTING · ON · FAULT만 낸다(STOPPING은 창이 쥠).
  - `button_for(status: Status) -> tuple[str, bool]` — (글, 누를 수 있음).
  - `fault_text(obs: Observation) -> str`

- [ ] **Step 1: 실패하는 시험을 쓴다**

(아래 import 줄은 파일 위 묶음에 합친다.)

```python
from fleet_launcher_core import (Proc, parse_ps, is_exe, descendants, owner_session,
                                 Observation, Status, status_from, button_for, fault_text)

PS = """  1     0 /sbin/init
 100     1 tmux new-session -d -s iponic-fleet
 200   100 bash
 300   200 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch iponic_bringup estop_it.launch.py
 400   300 /usr/bin/python3 /home/u/iponic_ws/install/fleet_manager/lib/fleet_manager/fleet_manager_node --ros-args -r __node:=fleet_manager
 500   300 /home/u/iponic_ws/install/estop/lib/estop/estop_node --ros-args
 600   200 grep fleet_manager_node
garbage line
"""

def test_parse_ps_skips_garbage():
    procs = parse_ps(PS)
    assert [p.pid for p in procs] == [1, 100, 200, 300, 400, 500, 600]
    assert procs[4].ppid == 300 and procs[4].args.startswith("/usr/bin/python3 ")

def test_is_exe_interpreter_or_direct():
    assert is_exe("/usr/bin/python3 /x/lib/fleet_manager/fleet_manager_node --ros-args", "fleet_manager_node")
    assert is_exe("/x/lib/estop/estop_node --ros-args", "estop_node")
    assert is_exe("python3.12 /x/estop_node", "estop_node")

def test_is_exe_not_tools_mentioning_name():
    assert not is_exe("grep fleet_manager_node", "fleet_manager_node")
    assert not is_exe("vim /x/fleet_manager/fleet_manager_node", "fleet_manager_node")
    assert not is_exe("/usr/bin/python3 -m pytest fleet_manager_node", "fleet_manager_node")
    assert not is_exe("/x/fleet_manager_node_old", "fleet_manager_node")

def test_descendants_and_owner():
    procs = parse_ps(PS)
    assert descendants([200], procs) == {200, 300, 400, 500, 600}
    assert owner_session(400, procs, {200: "iponic-fleet"}) == "iponic-fleet"
    assert owner_session(400, procs, {}) is None

def test_descendants_survives_cycle():
    assert descendants([1], [Proc(1, 2, "a"), Proc(2, 1, "b")]) == {1, 2}

@pytest.mark.parametrize("obs,deadline,now,want", [
    (Observation(False, False, False), None, 0, Status.OFF),
    (Observation(False, True, True), 10, 0, Status.OFF),      # 세션 없으면 꺼짐
    (Observation(True, True, True), None, 0, Status.ON),
    (Observation(True, True, True), 10, 0, Status.ON),
    (Observation(True, False, True), 10, 5, Status.STARTING),
    (Observation(True, True, False), 10, 10, Status.FAULT),   # 기한이 되면 이상
    (Observation(True, False, False), None, 0, Status.FAULT),
])
def test_status_from(obs, deadline, now, want):
    assert status_from(obs, deadline, now) is want

def test_button_for():
    assert button_for(Status.OFF) == ("실행", True)
    assert button_for(Status.ON) == ("정지", True)
    assert button_for(Status.FAULT) == ("정지", True)
    assert button_for(Status.STARTING)[1] is False and button_for(Status.STOPPING)[1] is False

def test_fault_text():
    t = fault_text(Observation(True, False, True))
    assert t.startswith("주행 관제가 꺼졌습니다") and "tmux attach -t iponic-fleet" in t
    assert "정지하면 화면 로그가 지워집니다" in t and "~/.ros/log" in t
    assert fault_text(Observation(True, True, False)).startswith("비상정지가 꺼졌습니다")
    assert fault_text(Observation(True, False, False)).startswith("주행 관제와 비상정지가 꺼졌습니다")
    for t in (fault_text(Observation(True, a, b)) for a, b in [(False, True), (True, False)]):
        assert "fleet_manager" not in t and "estop" not in t   # 세션 이름 iponic-fleet은 쳐야 하므로 둠
```

- [ ] **Step 2: 시험이 실패하는지 본다** — Expected: `ImportError` (Proc 등 없음).

- [ ] **Step 3: Interfaces를 만든다**

`is_exe` 규칙: 인자를 공백으로 나눠 첫 칸의 basename이 `exe`이거나, 첫 칸의 basename이 `python`으로 시작하고 둘째 칸의 basename이 `exe`일 때만 참. `fault_text` 꼴: `{무엇이} 꺼졌습니다. 로그: tmux attach -t iponic-fleet · 정지하면 화면 로그가 지워집니다(~/.ros/log는 남음)`. 무엇이 = `주행 관제가` / `비상정지가` / `주행 관제와 비상정지가`. `descendants`는 방문 표시로 순환을 막는다.

- [ ] **Step 4: 시험 통과 · ruff 확인** — Task 1과 같은 명령. Expected: 모두 PASS, ruff 통과.

- [ ] **Step 5: 커밋**

```bash
git add tools/run/fleet_launcher_core.py tools/run/test/test_fleet_launcher_core.py
git commit -m "feat(tools): 주행 관제 실행 창 판단 — 프로세스 · 상태"
```

---

### Task 3: core — 망 목록 판정

**Files:**
- Modify: `tools/run/fleet_launcher_core.py`
- Test: `tools/run/test/test_fleet_launcher_core.py`

**Interfaces:**
- Consumes: `Choice`.
- Produces:
  - `ALWAYS_NODES: dict[str, str]` — `{"/fleet_manager": …, "/estop": …}` 노드 이름 → 알림 글.
  - `MOCK_ACTIONS: dict[str, tuple[str, ...]]` — `{"pode": ("/pode1/move_to", "/pode2/move_to", "/pode3/move_to"), "phody": ("/workcell/fill_basket",), "phony": ("/arm_ship/swap_basket",)}` (`sim/fake_robots`의 `fake_pode_node` · `fake_workcell_node` · `fake_arm_node`와 contract `move_to` · `fill_basket` · `swap_basket` 이름).
  - `parse_names(text: str) -> set[str]` — 한 줄에 이름 하나, `/`로 시작하는 줄만.
  - `action_names(services: set[str]) -> set[str]` — `…/_action/send_goal`에서 앞부분.
  - `network_verdict(nodes: set[str], services: set[str], c: Choice) -> tuple[list[str], list[str]]` — (막는 까닭, 알림).
  - `choice_notes(c: Choice) -> list[str]` — 고른 값만으로 정해지는 알림. 창이 고를 때마다 바로 보인다(설계 5.6).

- [ ] **Step 1: 실패하는 시험을 쓴다**

(아래 import 줄은 파일 위 묶음에 합친다.)

```python
from fleet_launcher_core import (Choice, ALWAYS_NODES, MOCK_ACTIONS, parse_names, action_names,
                                 network_verdict, choice_notes)

ALL_MOCK = Choice(True, True, True, "1.2.3.4:11811")
ALL_REAL = Choice(False, False, False, "1.2.3.4:11811")
BRIDGE = {"/service_bridge"}

def svc(*actions):
    return {f"{a}/_action/send_goal" for a in actions} | {"/x/get_parameters"}

def test_parse_and_actions():
    assert parse_names("/a\n\n  /b \nWARNING x\n") == {"/a", "/b"}
    assert action_names(svc("/pode1/move_to")) == {"/pode1/move_to"}

def test_network_clean_all_mock():
    assert network_verdict(BRIDGE, svc(), ALL_MOCK) == ([], [])

def test_network_empty_notes():
    blockers, notes = network_verdict(set(), set(), ALL_MOCK)
    assert blockers == [] and len(notes) == 1 and "아무것도 보이지 않습니다" in notes[0]

@pytest.mark.parametrize("node", ["/fleet_manager", "/estop"])
def test_network_always_blocks_even_all_real(node):
    blockers, _ = network_verdict(BRIDGE | {node}, svc(), ALL_REAL)
    assert blockers == [ALWAYS_NODES[node]]

@pytest.mark.parametrize("dev,action,label", [("pode", "/pode2/move_to", "Pode"),
                                              ("phody", "/workcell/fill_basket", "Phody"),
                                              ("phony", "/arm_ship/swap_basket", "Phony")])
def test_network_mock_name_taken(dev, action, label):
    blockers, _ = network_verdict(BRIDGE, svc(action), ALL_MOCK)
    assert len(blockers) == 1 and label in blockers[0] and "목업" in blockers[0]
    blockers, _ = network_verdict(BRIDGE, svc(action), ALL_REAL)   # 실물로 고르면 정상
    assert blockers == []

def test_network_real_notes():
    _, notes = network_verdict(BRIDGE, svc(), ALL_REAL)
    assert any("실물 Pode가 아직 망에 보이지 않습니다" in n for n in notes)
    assert not any("로봇 쪽 도킹" in n for n in notes)      # 고를 때 choice_notes로
    _, notes = network_verdict(BRIDGE, svc(*MOCK_ACTIONS["pode"]), ALL_REAL)
    assert not any("실물 Pode가 아직" in n for n in notes)

def test_choice_notes_docking():
    assert choice_notes(ALL_REAL) == ["실물 Pode는 로봇 쪽 도킹을 씁니다"]
    assert choice_notes(ALL_MOCK) == []

def test_network_texts_have_no_internal_names():
    blockers, notes = network_verdict(BRIDGE | set(ALWAYS_NODES),
                                      svc(*sum(MOCK_ACTIONS.values(), ())), ALL_MOCK)
    for t in blockers + notes:
        assert "fleet" not in t and "estop" not in t and "_action" not in t
```

- [ ] **Step 2: 시험이 실패하는지 본다** — Expected: `ImportError`.

- [ ] **Step 3: Interfaces를 만든다**

글은 이대로 쓴다.
- `/fleet_manager`: `망에 이미 주행 관제가 떠 있습니다(다른 PC일 수 있음). 먼저 그쪽을 끄세요`
- `/estop`: `망에 이미 비상정지가 떠 있습니다(다른 PC일 수 있음). 먼저 그쪽을 끄세요`
- 빈 노드 목록(알림, 막지 않음): `망에서 아무것도 보이지 않습니다. 디스커버리 서버 주소와 서버가 켜져 있는지 확인하세요` (이 알림 하나만 내고 나머지 판정은 하지 않음)
- 목업 이름 겹침: `망에 이미 {장치}가 보입니다. 목업으로 띄우면 이름이 겹칩니다. 실물로 고르거나 그 장치를 먼저 끄세요` (장치 = `Pode` · `Phody` · `Phony`)
- 실물인데 안 보임(알림, 막지 않음): `실물 {장치}가 아직 망에 보이지 않습니다(켜지면 붙습니다)` — 그 장치의 `MOCK_ACTIONS` 이름이 하나도 없을 때.
- `choice_notes`: Pode 실물이면 `실물 Pode는 로봇 쪽 도킹을 씁니다` 하나, 아니면 빈 목록.

- [ ] **Step 4: 시험 통과 · ruff 확인** — Expected: 모두 PASS.

- [ ] **Step 5: 커밋**

```bash
git add tools/run/fleet_launcher_core.py tools/run/test/test_fleet_launcher_core.py
git commit -m "feat(tools): 주행 관제 실행 창 판단 — 망 목록"
```

---

### Task 4: sys — 명령 실행 · 상태 읽기 · 실행 전 검사

**Files:**
- Create: `tools/run/fleet_launcher_sys.py`
- Test: `tools/run/test/test_fleet_launcher_sys.py`

**Interfaces:**
- Consumes: core 전부(Task 1 ~ 3).
- Produces:
  - `Runner = Callable[[list[str], float], subprocess.CompletedProcess[str]]` — 시간이 넘으면 `subprocess.TimeoutExpired`를 낸다.
  - `default_runner(cmd: list[str], timeout: float) -> subprocess.CompletedProcess[str]` — `capture_output=True, text=True, check=False`.
  - `class Probe(repo: Path, run: Runner = default_runner)` 메서드:
    - `session_exists() -> bool` — `["tmux", "has-session", "-t", "=iponic-fleet"]`, 반환 코드 0이면 참.
    - `pane_sessions() -> dict[int, str]` — `["tmux", "list-panes", "-a", "-F", "#{pane_pid} #{session_name}"]`, 실패하면 `{}`.
    - `procs() -> list[Proc]` — `["ps", "-eo", "pid=,ppid=,args="]`.
    - `port_busy(port: int) -> bool` — `["ss", "-ltnH", f"sport = :{port}"]` 출력에 빈 줄 아닌 줄이 있으면 참.
    - `network(ws: Path, server: str) -> tuple[set[str], set[str]] | None` — `["bash", "-c", script]` 하나, 시간 제한 `NET_TIMEOUT_S`. 시간 초과 · 반환 코드 0 아님 · 구분 줄 없음이면 None.
    - `start(lines: list[str]) -> None` — `["tmux", "new-session", "-d", "-s", SESSION, "-n", WINDOW, "-c", str(repo), "bash"]` 뒤 줄마다 `["tmux", "send-keys", "-t", f"={SESSION}:{WINDOW}", "-l", line]`와 `[… "send-keys", "-t", f"={SESSION}:{WINDOW}", "Enter"]`. 실패하면 `RuntimeError`(stderr 포함).
    - `stop() -> None` — `[str(repo / "tools/run/stop_1cha.sh"), SESSION]`, 시간 제한 60초.
  - `observe(p: Probe) -> Observation` — 세션 창 셸 PID(`pane_sessions`에서 세션이 `iponic-fleet`인 것)의 자손 중 `fleet_manager_node` · `estop_node`가 있는지.
  - `local_blockers(p: Probe) -> list[str]`
  - `prechecks(p: Probe, c: Choice, ws: Path) -> tuple[list[str], list[str]]` — (막는 까닭, 알림). 로컬 검사에 걸리면 망 검사를 하지 않는다.

`network` 스크립트(값은 `shlex.quote`):

```bash
cd <repo> && export IPONIC_REPO=<repo> IPONIC_WS=<ws> FLEET_DS=<server> &&
source tools/run/pane_env.sh super real >/dev/null &&
ros2 node list --no-daemon --spin-time 4 && echo ---SERVICES--- &&
ros2 service list --no-daemon --spin-time 4
```

- [ ] **Step 1: 실패하는 시험을 쓴다**

가짜 실행기는 명령 앞부분으로 답을 고르고 받은 명령을 적어 둔다.

```python
import subprocess
from pathlib import Path
from fleet_launcher_core import Choice, Observation, SESSION
from fleet_launcher_sys import Probe, observe, local_blockers, prechecks

PS = """ 200 100 bash
 300 200 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch iponic_bringup estop_it.launch.py
 400 300 /usr/bin/python3 /w/install/fleet_manager/lib/fleet_manager/fleet_manager_node
 500 300 /w/install/estop/lib/estop/estop_node
 900 800 bash
 910 900 /usr/bin/python3 /w/install/fleet_manager/lib/fleet_manager/fleet_manager_node
"""

class FakeRun:
    def __init__(self, answers):          # {첫 두 칸 튜플: (rc, stdout) 또는 예외}
        self.answers, self.calls = answers, []
    def __call__(self, cmd, timeout):
        self.calls.append((cmd, timeout))
        a = self.answers.get(tuple(cmd[:2]), (0, ""))
        if isinstance(a, BaseException):
            raise a
        return subprocess.CompletedProcess(cmd, a[0], a[1], "")

def probe(**answers):
    run = FakeRun({("tmux", "has-session"): (0, ""), ("ps", "-eo"): (0, PS),
                   ("tmux", "list-panes"): (0, "200 iponic-fleet\n900 iponic-fake\n"), **answers})
    return Probe(Path("/r"), run), run

def test_observe_on():
    assert observe(probe()[0]) == Observation(True, True, True)

def test_observe_ignores_other_session_fleet():
    p, _ = probe(**{("ps", "-eo"): (0, PS.replace(" 400 300", " 400 999"))})
    assert observe(p) == Observation(True, False, True)

def test_observe_no_session():
    p, _ = probe(**{("tmux", "has-session"): (1, "")})
    assert observe(p).session is False

def test_pane_sessions_no_server():
    p, _ = probe(**{("tmux", "list-panes"): (1, "")})
    assert p.pane_sessions() == {}

def test_local_blockers_names_other_session():
    p, _ = probe(**{("tmux", "has-session"): (1, ""),
                    ("tmux", "list-panes"): (0, "900 iponic-fake\n")})
    b = local_blockers(p)
    assert any("iponic-fake" in x and "주행 관제" in x for x in b)

def test_local_blockers_port():
    p, _ = probe(**{("tmux", "has-session"): (1, ""), ("ps", "-eo"): (0, ""),
                    ("ss", "-ltnH"): (0, "LISTEN 0 5 0.0.0.0:8100 0.0.0.0:*\n")})
    assert any("8100" in x for x in local_blockers(p))

def test_prechecks_skips_network_when_local_blocked():
    p, run = probe(**{("tmux", "has-session"): (1, "")})
    blockers, _ = prechecks(p, Choice(server="1.2.3.4:11811"), Path("/w"))
    assert blockers and not any(c[0][0] == "bash" for c in run.calls)

def test_prechecks_network_timeout_blocks():
    p, run = probe(**{("tmux", "has-session"): (1, ""), ("ps", "-eo"): (0, ""),
                      ("bash", "-c"): subprocess.TimeoutExpired("bash", 15)})
    blockers, _ = prechecks(p, Choice(server="1.2.3.4:11811"), Path("/w"))
    assert blockers == ["망의 노드 목록을 15초 안에 읽지 못했습니다. 디스커버리 서버 주소와 망을 확인하세요"]
    bash = [c for c in run.calls if c[0][0] == "bash"][0]
    assert bash[1] == 15 and "FLEET_DS=1.2.3.4:11811" in bash[0][2] and "--no-daemon" in bash[0][2]

def test_prechecks_session_exists():
    p, run = probe()
    blockers, _ = prechecks(p, Choice(server="1.2.3.4:11811"), Path("/w"))
    assert blockers == ["이미 실행 중입니다"]

def test_network_parses_two_lists():
    p, _ = probe(**{("bash", "-c"): (0, "/a\n/b\n---SERVICES---\n/p/_action/send_goal\n")})
    assert p.network(Path("/w"), "1.2.3.4:11811") == ({"/a", "/b"}, {"/p/_action/send_goal"})

def test_start_sends_literal_lines():
    p, run = probe()
    p.start(["cd /r", "echo 1"])
    cmds = [c[0] for c in run.calls]
    assert cmds[0][:4] == ["tmux", "new-session", "-d", "-s"] and SESSION in cmds[0] and cmds[0][-1] == "bash"
    assert ["tmux", "send-keys", "-t", f"={SESSION}:fleet", "-l", "cd /r"] in cmds
    assert cmds[-1] == ["tmux", "send-keys", "-t", f"={SESSION}:fleet", "Enter"]

def test_stop_calls_stop_script():
    p, run = probe()
    p.stop()
    assert run.calls[-1][0] == ["/r/tools/run/stop_1cha.sh", SESSION] and run.calls[-1][1] == 60
```

- [ ] **Step 2: 시험이 실패하는지 본다** — Expected: `ModuleNotFoundError: fleet_launcher_sys`.

- [ ] **Step 3: `fleet_launcher_sys.py`에 Interfaces를 만든다**

`local_blockers` 순서와 글:
1. 세션 있음 → `["이미 실행 중입니다"]`만 돌려주고 끝(`prechecks`도 그대로 돌려줌).
2. `fleet_manager_node` 프로세스마다: 주인 세션이 있으면 `이 PC에서 주행 관제가 이미 돌고 있습니다(tmux 세션 {세션}). 그 세션을 먼저 끄세요`, 없으면 `이 PC에서 주행 관제가 이미 돌고 있습니다(프로세스 {pid}). 먼저 끄세요`.
3. `estop_node` 프로세스: 같은 꼴로 `비상정지가 이미 돌고 있습니다`.
4. 포트: `비상정지 포트 8100을 다른 프로그램이 쓰고 있습니다`(2 · 3에서 이미 비상정지를 알렸으면 생략).

`prechecks`: 로컬이 깨끗하면 `network`; None이면 `망의 노드 목록을 15초 안에 읽지 못했습니다. 디스커버리 서버 주소와 망을 확인하세요`; 읽었으면 `network_verdict(nodes, services, c)`.

- [ ] **Step 4: 시험 통과 · ruff 확인** — Expected: 모두 PASS.

- [ ] **Step 5: 읽기만 하는 실제 확인** (실가동을 건드리지 않음)

```bash
cd /home/ane/dev_ws/roscamp-fleet-launcher
PYTHONPATH=tools/run /usr/bin/python3 -c '
from pathlib import Path; import fleet_launcher_sys as s
p = s.Probe(Path.cwd())
print(s.observe(p)); print(s.local_blockers(p))
r = p.network(Path.home()/"iponic_ws", "<그날 서버>")
print(None if r is None else (len(r[0]), sorted(r[0])[:8], "/fleet_manager" in r[0]))'
```

Expected: `Observation(session=False, fleet=False, estop=False)`. `local_blockers`에 `iponic-fake` 세션 이름이 든 주행 관제 알림. `network`는 None이 아니고 `/fleet_manager`가 참(iponic-fake의 관제가 망에 보임). 망이 None이면 `--spin-time`을 늘려 다시 보고(15초 안), 고친 값을 보고서에 적는다. `<그날 서버>`는 그날 쓰는 디스커버리 서버 주소로, 모르면 사용자에게 묻는다(기본 주소 `.252`와 다를 수 있음).

- [ ] **Step 6: 커밋**

```bash
git add tools/run/fleet_launcher_sys.py tools/run/test/test_fleet_launcher_sys.py
git commit -m "feat(tools): 주행 관제 실행 창 — 상태 읽기 · 실행 전 검사 · 켜고 끄기"
```

---

### Task 5: 창 · 안내 · CI

**Files:**
- Create: `tools/run/fleet_launcher.py`
- Modify: `.github/workflows/ci.yml` (pytest 작업, "estop 순수 시험" 단계 뒤)
- Modify: `docs/CI_안내.md` (4-2 검사 명령 블록, 검사 표 `pytest` 줄)
- Modify: `docs/개발_규칙.md` (`## 실행` 절 끝, `## 규칙` 앞)

**Interfaces:**
- Consumes: core · sys 전부.
- Produces: `main() -> None`, 실행 `python3 tools/run/fleet_launcher.py`(저장소 뿌리에서, 다른 곳에서 불러도 저장소 뿌리는 파일 위치로 정함).

- [ ] **Step 1: 창을 만든다** (설계 5.2 그림의 배치)

동작:
- 열 때: 설정을 `load_settings(경로, default_server(저장소 뿌리))`로 읽어 칸을 채우고 곧바로 상태를 한 번 읽는다. 세션이 있으면 고른 칸 · 서버 칸을 잠근다.
- 고른 값이 바뀔 때마다(열 때 포함) `choice_notes`를 알림 줄 아래 한 줄로 보인다.
- [실행]: `check_server` · `resolve_workspace` 오류면 알림 줄에 보이고 끝. 아니면 설정을 저장하고 STARTING, 작업 스레드에서 `prechecks` → 막히면 OFF로 되돌리고 까닭을 모두 알림 줄에(여러 줄), 아니면 `start(shell_lines(...))` 하고 `start_deadline = now + START_TIMEOUT_S`. 알림(notes)은 실행이 되어도 보인다.
- 2초마다 `observe` → `status_from` (STOPPING 동안은 덮지 않음). ON이 되면 기한을 지운다. FAULT면 `fault_text`.
- [정지]: STOPPING, 작업 스레드에서 `stop()`, 끝나면 바로 상태를 읽는다.
- tkinter 호출은 주 스레드에서만. 작업 스레드는 `queue.Queue`로 결과를 넘기고 창은 `after`로 꺼낸다. 주 스레드에서 0.2초 넘게 막는 호출을 하지 않는다(`observe`도 작업 스레드에서).
- 창을 닫아도 세션은 그대로 둔다.
- 색: 꺼짐 회색, 켜는 중 · 끄는 중 노랑, 켜짐 녹색, 이상 빨강. 창 제목 `주행 관제`.

- [ ] **Step 2: 화면 글 검사** — 내부 이름이 화면 글에 없는지:

```bash
grep -nE '"[^"]*(fleet_manager|estop_it|fake_robots|fake_arms|FLEET_DS)[^"]*"' tools/run/fleet_launcher.py
```

Expected: 출력 없음(명령 인자를 만드는 core 호출만 있음).

- [ ] **Step 3: CI 단계를 더한다** — `ci.yml`의 "estop 순수 시험" 단계 다음에:

```yaml
      - name: 주행 관제 실행 창 판단 (tools/run/test)
        if: ${{ !cancelled() && steps.deps.outcome == 'success' }}
        run: PYTHONPATH=tools/run python -m pytest tools/run/test -q
```

`docs/CI_안내.md`:
- 4-2 명령 블록의 estop 줄 다음에 `PYTHONPATH=tools/run python -m pytest tools/run/test -q        # 주행 관제 실행 창 판단`.
- 5장 검사 표 `pytest` 줄의 "7묶음"을 "8묶음"으로 하고 목록에 "주행 관제 실행 창 판단(`tools/run/test`)"을 더한다.
- "ROS 없는 시험" 행 설명의 확인 대상 목록에 "주행 관제 실행 창의 판단"을 더한다.
- 머리의 버전을 v1.2(오늘 날짜)로 올리고 끝 "변경 이력" 표에 한 행: `주행 관제 실행 창 판단 시험(tools/run/test)을 pytest 작업에 더함`.

- [ ] **Step 4: 안내를 더한다** — `docs/개발_규칙.md` `## 실행` 끝에 `### 주행 관제 실행 창 (주문·운영 관제 PC)` 절, 다섯 줄 안팎: 여는 명령, 무엇을 띄우는지(비상정지 노드 + 주행 관제 + 고른 목업, 세션 `iponic-fleet`), 로그 `tmux attach -t iponic-fleet`, 이 PC에 다른 주행 관제(예: `iponic-fake`)가 있으면 막힘, 실물 Pode 날 PC가 도킹을 받아야 하면(DOCK_STUB=1) 이 창이 아니라 명령으로 띄움. 설계 문서 경로를 단다.

- [ ] **Step 5: 시험 · ruff** — 시험 명령(ROS 없이) 전체 PASS, `~/.local/bin/uvx "ruff==0.17.6" check tools/run` 통과. ROS를 source한 셸에서도 한 번: `source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash && PYTHONPATH=tools/run python3 -m pytest tools/run/test -q` → PASS.

- [ ] **Step 6: 손 확인 (실가동을 건드리지 않는 것만)** — `/usr/bin/python3 tools/run/fleet_launcher.py`로 창을 연다(화면이 있는 세션에서. 없으면 사용자에게 맡김).
  - 처음: 상태 꺼짐 · 버튼 "실행", 칸은 설정 값(설정 파일이 없으면 모두 목업 · 서버는 기본 주소).
  - 서버 칸 빈 칸으로 [실행] → 빈 칸 알림, 아무것도 띄우지 않음.
  - 서버 칸을 그날 쓰는 서버 주소로 두고(모르면 사용자에게 묻는다) [실행] → 켜는 중을 거쳐 꺼짐, 알림에 `iponic-fake` 세션 이름. `tmux has-session -t =iponic-fleet` → 없음.
  - 창을 닫고 설정 파일에 고른 값이 남았는지 본다.

- [ ] **Step 7: 실제 켜고 끄기 — 사용자와 함께** (사용자가 `iponic-fake`를 내린 뒤에만. 구현자는 하지 않고 보고서에 "사용자 확인 대기"로 남긴다)
  - 모두 목업으로 [실행] → 30초 안에 켜짐 · "정지". `tmux attach -t iponic-fleet`에서 비상정지 노드와 관제 로그.
  - 창을 닫았다 다시 열면 켜짐 · 칸 잠김.
  - [정지] → 끄는 중 → 꺼짐 · "실행", 세션 없음.
  - 이상 확인: 켜진 상태에서 tmux 창에 Ctrl+C로 launch만 끄면 이상 · "정지"와 로그 안내 → [정지]로 정리.

- [ ] **Step 8: 커밋**

```bash
git add tools/run/fleet_launcher.py .github/workflows/ci.yml docs/CI_안내.md docs/개발_규칙.md
git commit -m "feat(tools): 주행 관제 실행 창, CI 시험 단계 · 실행 안내"
```

---

## 이 계획 밖

- 박정욱 님께 보낼 협의 문서(사람용 · AI용, "상황 | 제안"): 구현이 끝난 뒤 사용자와 따로(설계 6장). 둘 곳은 그때 사용자에게 묻는다.
- push · PR은 사용자가 요청할 때. PR에 `ci-ros` 라벨은 붙이지 않는다.

## 판 기록

| 판 | 내용 |
|---|---|
| v0.2 | 설계 v0.4 반영(12-18 사용자 결정): 서버 칸 기본 주소(`default_server`, `net_ds.sh`의 `DS_FLEET`), 빈 망 목록은 알림만(`test_network_empty_notes`). 규격 검토 반영: 손 확인의 서버는 그날 주소(고정 값 뺌), 오류 글의 주소 예 뺌, ruff E501은 꺼져 있음 |
| v0.1 | 처음 씀(12-18). 설계 v0.3을 다섯 작업으로. 계획에서 정한 것: 파일을 셋으로(판단 · 명령 실행 · 창), 망 검사는 `ros2 node list` · `ros2 service list`(`--no-daemon --spin-time 4`) 한 번의 bash로, 목업 이름표(`/podeN/move_to` · `/workcell/fill_basket` · `/arm_ship/swap_basket`), 시험 폴더 `tools/run/test/`, 안내는 `docs/개발_규칙.md` 실행 절. 커밋 전 규격 검토 반영: 시험 import를 파일 위 한 묶음으로, `docs/CI_안내.md` v1.2 · 이력 · "ROS 없는 시험" 행, 실물 Pode 도킹 알림은 고를 때 `choice_notes`로, 보내는 줄에 `IPONIC_REPO`도 붙임 |
