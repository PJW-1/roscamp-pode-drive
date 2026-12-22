"""도메인 · 상대 검사 시험. ROS 없이 돈다. 셸 스크립트는 아무 노드도 띄우기 전에 끝나는지 글로 본다."""

import os
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ros_link  # noqa: E402

HOST = "192.168.0.1"


@pytest.fixture
def nat(monkeypatch):
    monkeypatch.setattr(ros_link, "other_side", lambda: [HOST])


@pytest.mark.parametrize("domain", [0, 6, 42, 43, 87, 90, "", None, "088", " 88", "88;ls"])
def test_only_the_test_domains(domain):
    assert ros_link.link_problems(domain, HOST, [HOST])


def test_peer_must_be_the_other_side_of_this_pc():
    assert ros_link.link_problems(88, HOST, [HOST]) == ros_link.link_problems("88", HOST, [HOST]) == []
    assert ros_link.link_problems(88, "192.168.0.7", [HOST])
    assert ros_link.link_problems(88, HOST, [])  # WSL에 물어보지 못했거나 NAT가 아님


@pytest.mark.parametrize("mode, route, want", [
    ("nat", f"default via {HOST} dev eth0 proto kernel", [HOST]),
    ("mirrored", f"default via {HOST} dev eth0", []),
    ("nat", "", []),
    ("nat", f"default via {HOST} dev eth0\ndefault via 10.0.0.1 dev eth1", []),
])
def test_wsl_side_reads_the_default_route(monkeypatch, mode, route, want):
    monkeypatch.setattr(ros_link.os, "name", "posix")
    monkeypatch.setattr(ros_link.subprocess, "run", lambda command, **_: subprocess.CompletedProcess(
        command, 0, stdout=mode if "wslinfo" in command else route))
    assert ros_link.other_side() == want


def test_ros_env_clears_inherited_discovery(monkeypatch, tmp_path, nat):
    monkeypatch.setattr(os, "environ", {**os.environ, **dict.fromkeys(ros_link.INHERITED, "x")})
    ros_link.ros_env(tmp_path, HOST, 88)
    assert not set(ros_link.INHERITED) & set(os.environ) and os.environ["ROS_DOMAIN_ID"] == "88"


@pytest.mark.parametrize("domain, peer", [(6, HOST), (88, "192.168.0.7")])
def test_ros_env_refuses_before_writing(tmp_path, nat, domain, peer):
    with pytest.raises(SystemExit):
        ros_link.ros_env(tmp_path / "new", peer, domain)
    assert not (tmp_path / "new").exists()


def test_launch_accepts_only_this_runs_profile(tmp_path):
    xml = tmp_path / "fastdds_wsl.xml"
    env = ros_link.wsl_env(88, str(xml))
    assert ros_link.profile_problems(env, HOST, xml)  # 파일이 없음
    xml.write_text(ros_link.PROFILE.format(peer=HOST, transport="", use_transport=""), encoding="utf-8")
    assert ros_link.profile_problems(env, HOST, xml) == []
    assert ros_link.profile_problems(env, "192.168.0.7", xml)
    assert ros_link.profile_problems({**env, "FASTDDS_DEFAULT_PROFILES_FILE": "/other.xml"}, HOST, xml)
    assert ros_link.profile_problems({**env, "ROS_AUTOMATIC_DISCOVERY_RANGE": "SYSTEM_DEFAULT"}, HOST, xml)


@pytest.mark.parametrize("script", ["drive_check.sh", "nav_check.sh", "fleet_check.sh", "wsl_side.sh"])
def test_scripts_check_before_any_node(script):
    text = (HERE / script).read_text(encoding="utf-8")
    guard = text.index('LINK=$(python3 "$HERE/ros_link.py" "$PEER" "$DOMAIN" "$OUT/fastdds_wsl.xml") || {')
    assert guard < text.index("setup.bash\"" if "WS:-" in text else "source /opt") < text.index('eval "$LINK"')
    assert text.index('eval "$LINK"') < text.index("ros2 ") and "ROS_DOMAIN_ID=" not in text
