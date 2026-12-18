"""주행 관제 실행 창의 판단(fleet_launcher_core) 시험. ROS 없이 돈다.

설계: docs/superpowers/specs/2026-12-18-fleet-launcher-design.md
"""
import itertools
from pathlib import Path

import pytest
from fleet_launcher_core import (
    Choice,
    check_server,
    default_server,
    launch_args,
    load_settings,
    resolve_workspace,
    save_settings,
    shell_command,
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
