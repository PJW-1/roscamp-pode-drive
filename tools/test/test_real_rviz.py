"""실물 시험 RViz 설정: 로봇마다 토픽이 있고, 스크립트 문법이 맞다."""
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

KIT = Path(__file__).resolve().parents[2] / "tools" / "real_pode"
sys.path.insert(0, str(KIT))
import rviz_config  # noqa: E402

ROBOTS = ["pode1", "pode2", "pode3"]


def _topics(cfg):
    return {d["Topic"]["Value"]: d["Topic"] for d in cfg["Visualization Manager"]["Displays"]
            if "Topic" in d}


def test_overview_names_every_robot():
    cfg = yaml.safe_load(rviz_config.overview(ROBOTS))
    topics = _topics(cfg)
    for ns in ROBOTS:
        for t in ("amcl_pose", "received_global_plan", "particle_cloud"):
            assert f"/{ns}/{t}" in topics
    assert cfg["Visualization Manager"]["Global Options"]["Fixed Frame"] == "map"


def test_overview_map_is_transient_local():
    cfg = yaml.safe_load(rviz_config.overview(ROBOTS[:2]))
    assert _topics(cfg)["/pode1/map"]["Durability Policy"] == "Transient Local"
    assert "/pode3/amcl_pose" not in _topics(cfg)


def test_overview_default_has_no_mppi_paths():
    # 기본(RPP 판)은 그대로: received_global_plan만 켜고 plan은 끈다
    text = rviz_config.overview(ROBOTS)
    assert "plan_kept" not in text and "transformed_global_plan" not in text
    displays = yaml.safe_load(text)["Visualization Manager"]["Displays"]
    shown = {d["Name"]: d["Enabled"] for d in displays if d["Class"].endswith("/Path")}
    assert shown["pode1 received_global_plan"] and not shown["pode1 plan"]


def test_overview_mppi_adds_the_controller_paths_only():
    base = yaml.safe_load(rviz_config.overview(ROBOTS))["Visualization Manager"]["Displays"]
    cfg = yaml.safe_load(rviz_config.overview(ROBOTS, mppi=True))
    topics = _topics(cfg)
    for ns in ROBOTS:
        assert f"/{ns}/plan_kept" in topics and f"/{ns}/transformed_global_plan" in topics
    names = {d["Name"] for d in base}
    shown = cfg["Visualization Manager"]["Displays"]
    extra = [d for d in shown if d["Name"] not in names]
    assert len(extra) == 2 * len(ROBOTS) and all(d["Enabled"] for d in extra)
    assert [d for d in shown if d["Name"] in names] == base


def test_overview_cli_mppi_flag():
    out = subprocess.run([sys.executable, str(KIT / "rviz_config.py"), "overview", "--mppi", "pode1"],
                         capture_output=True, text=True, check=True).stdout
    assert "/pode1/plan_kept" in _topics(yaml.safe_load(out))


@pytest.mark.parametrize("ns", ROBOTS)
def test_per_robot_config(ns):
    text = rviz_config.per_robot(ns)
    topics = _topics(yaml.safe_load(text))
    assert f"/{ns}/map" in topics and f"/{ns}/scan" in topics
    assert f"/{ns}/local_costmap/published_footprint" in topics
    assert "<robot_namespace>" not in text
    assert topics[f"/{ns}/map"]["Durability Policy"] == "Transient Local"


def test_script_syntax_and_args():
    sh = KIT / "rviz_pc.sh"
    assert subprocess.run(["bash", "-n", str(sh)]).returncode == 0
    assert subprocess.run(["bash", str(sh)], capture_output=True, text=True).returncode == 2
    text = sh.read_text()
    # 통신 설정은 pc_env.sh(→ net.sh) 한곳에서 읽는다
    assert "pc_env.sh" in text and "SUPER=1" in text
    assert "ROS_DOMAIN_ID" not in text


def _run_stubbed(tmp_path, ws_setup, extra=None):
    """가짜 rviz2를 PATH 맨 앞에 두고 실제 스크립트를 돌려 호출 인자와 통신 변수를 읽는다."""
    bindir = tmp_path / "bin"
    bindir.mkdir()
    log = tmp_path / "calls.log"
    fake = bindir / "rviz2"
    # 빈 값과 없는 값을 가른다
    net = ("NET=${ROS_DOMAIN_ID-unset}|${RMW_IMPLEMENTATION-unset}|${ROS_DISCOVERY_SERVER-unset}"
           "|${ROS_SUPER_CLIENT-unset}")
    fake.write_text(f'#!/usr/bin/env bash\necho "MARK=${{STUB_MARK:-none}} {net} $*" >> {log}\n'
                    'exit 0\n')
    fake.chmod(0o755)
    ros = tmp_path / "ros_setup.bash"
    ros.write_text("")
    # 다른 도메인과 서버 값이 남은 셸에서 띄운다
    env = {"PATH": f"{bindir}:/usr/bin:/bin", "HOME": str(tmp_path), "ROS_SETUP": str(ros),
           "NAV2FLEET_WS_SETUP": str(ws_setup), "ROS_DOMAIN_ID": "6",
           "ROS_DISCOVERY_SERVER": "10.9.9.9:1", **(extra or {})}
    r = subprocess.run(["bash", str(KIT / "rviz_pc.sh"), "pode1", "pode2"], env=env,
                       capture_output=True, text=True, timeout=30)
    calls = log.read_text().splitlines() if log.exists() else []
    return r, calls


def _check_calls(calls, mark):
    assert len(calls) == 3
    assert all(c.startswith(f"MARK={mark} ") for c in calls)
    ov = [c for c in calls if "overview.rviz" in c]
    assert len(ov) == 1
    assert "-r /tf:=/pode1/tf -r /tf_static:=/pode1/tf_static" in ov[0]
    assert " -d " in ov[0] and ov[0].split(" -d ")[1].split()[0].endswith("/overview.rviz")
    for ns in ("pode1", "pode2"):
        per = [c for c in calls if f"/{ns}.rviz" in c]
        assert len(per) == 1
        assert f"-r /tf:=/{ns}/tf -r /tf_static:=/{ns}/tf_static" in per[0]


def test_launcher_with_overlay(tmp_path):
    ws = tmp_path / "ws_setup.bash"
    ws.write_text("export STUB_MARK=overlay\n")
    r, calls = _run_stubbed(tmp_path, ws)
    assert r.returncode == 0, r.stderr
    _check_calls(calls, "overlay")


def test_launcher_overlay_missing_is_skipped(tmp_path):
    r, calls = _run_stubbed(tmp_path, tmp_path / "nope.bash")
    assert r.returncode == 0, r.stderr
    _check_calls(calls, "none")


def test_launcher_rviz_is_super_client_of_the_server(tmp_path):
    r, calls = _run_stubbed(tmp_path, tmp_path / "nope.bash")
    assert r.returncode == 0, r.stderr
    assert len(calls) == 3
    assert all(" NET=6|rmw_fastrtps_cpp|192.168.0.252:11811|TRUE " in c for c in calls)


def test_launcher_off_is_multicast(tmp_path):
    r, calls = _run_stubbed(tmp_path, tmp_path / "nope.bash", {"DISCOVERY_SERVER": "off"})
    assert r.returncode == 0, r.stderr
    assert len(calls) == 3
    assert all(" NET=6|rmw_fastrtps_cpp|unset|unset " in c for c in calls)
