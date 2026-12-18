"""주행 관제 실행 창의 판단(fleet_launcher_core) 시험. ROS 없이 돈다.

설계: docs/superpowers/specs/2026-12-18-fleet-launcher-design.md
"""
import itertools
from pathlib import Path

import pytest
from fleet_launcher_core import (
    Choice,
    Observation,
    Proc,
    Status,
    button_for,
    check_server,
    default_server,
    descendants,
    fault_text,
    is_exe,
    launch_args,
    load_settings,
    owner_session,
    read_procs,
    resolve_workspace,
    save_settings,
    shell_command,
    status_from,
)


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


def test_shell_command():
    cmd = shell_command(Path("/r"), Path("/w"), Choice(True, False, True, "1.2.3.4:11811"))
    assert cmd == ("export IPONIC_REPO=/r IPONIC_WS=/w FLEET_DS=1.2.3.4:11811 FLEET_DOMAIN_ID=6 "
                   "FLEET_LOCAL=0 && source tools/run/pane_env.sh ros real && ros2 launch "
                   "iponic_bringup estop_it.launch.py 'fake_robots:=pode1 pode2 pode3' "
                   "fake_arms:=arm_ship")


def test_shell_command_quotes_paths():
    cmd = shell_command(Path("/a b/r"), Path("/c d/w"), Choice(server="1.2.3.4:11811"))
    assert "IPONIC_REPO='/a b/r'" in cmd and "IPONIC_WS='/c d/w'" in cmd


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
    if text == '{"pode": "real"}':
        assert c == Choice(pode_mock=False, server="9.9.9.9:11811")


FM = "/a b/ws/install/fleet_manager/lib/fleet_manager/fleet_manager_node"   # 공백 든 경로
TREE = [
    (1, 0, ["/sbin/init"]),
    (100, 1, ["tmux", "new-session", "-d"]),
    (200, 100, ["bash"]),
    (300, 200, ["/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "launch", "iponic_bringup",
                "estop_it.launch.py"]),
    (400, 300, ["/usr/bin/python3", FM, "--ros-args", "-r", "__node:=fleet_manager"]),
    (500, 300, ["/a b/ws/install/estop/lib/estop/estop_node", "--ros-args"]),
    (600, 200, ["grep", "fleet_manager_node"]),
]


def make_proc(root, pid, ppid, argv, comm="x"):
    d = root / str(pid)
    d.mkdir(parents=True)
    (d / "stat").write_text(f"{pid} ({comm}) S {ppid} 1 1 0 -1\n")
    (d / "cmdline").write_bytes(b"".join(a.encode() + b"\0" for a in argv))


def procs_of(tree):
    return [Proc(pid, ppid, tuple(argv)) for pid, ppid, argv in tree]


def test_read_procs(tmp_path):
    for pid, ppid, argv in TREE:
        make_proc(tmp_path, pid, ppid, argv)
    make_proc(tmp_path, 700, 2, [], comm="kworker/0:1 (x) y")   # 커널 스레드, 이름에 괄호 · 공백
    (tmp_path / "self").mkdir()                                  # 숫자 아닌 이름
    (tmp_path / "800").mkdir()                                   # stat 없음(사라진 프로세스)
    procs = {p.pid: p for p in read_procs(tmp_path)}
    assert set(procs) == {1, 100, 200, 300, 400, 500, 600, 700}
    assert procs[400].ppid == 300 and procs[400].argv[1] == FM
    assert procs[700] == Proc(700, 2, ())


def test_read_procs_missing_root_raises(tmp_path):
    with pytest.raises(OSError):
        read_procs(tmp_path / "nope")


def test_is_exe_interpreter_or_direct():
    assert is_exe(("/usr/bin/python3", FM, "--ros-args"), "fleet_manager_node")
    assert is_exe(("/x/lib/estop/estop_node", "--ros-args"), "estop_node")
    assert is_exe(("python3.12", "/x/estop_node"), "estop_node")


def test_is_exe_not_tools_mentioning_name():
    assert not is_exe(("grep", "fleet_manager_node"), "fleet_manager_node")
    assert not is_exe(("vim", FM), "fleet_manager_node")
    assert not is_exe(("/usr/bin/python3", "-m", "pytest", "fleet_manager_node"), "fleet_manager_node")
    assert not is_exe((FM + "_old",), "fleet_manager_node")
    assert not is_exe((), "fleet_manager_node")


def test_descendants_and_owner():
    procs = procs_of(TREE)
    assert descendants([200], procs) == {200, 300, 400, 500, 600}
    assert owner_session(400, procs, {200: "iponic-fleet"}) == "iponic-fleet"
    assert owner_session(400, procs, {}) is None


def test_descendants_survives_cycle():
    assert descendants([1], [Proc(1, 2, ("a",)), Proc(2, 1, ("b",))]) == {1, 2}


def test_owner_session_survives_cycle():
    assert owner_session(1, [Proc(1, 2, ("a",)), Proc(2, 1, ("b",))], {}) is None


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
