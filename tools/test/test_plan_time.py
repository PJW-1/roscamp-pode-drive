"""plan_time.py: v7 HALL 다리 만들기와 통계(ROS 없이)."""
import math
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "real_pode"))

import plan_time as pt  # noqa: E402

V7 = yaml.safe_load(pt.V7_MAP.read_text(encoding="utf-8"))


def test_v7_nav_links_give_25_legs_both_ways_except_leave_dock():
    legs = pt.legs(V7)
    names = [x["leg"] for x in legs]
    assert len(names) == len(set(names)) == 25
    assert "W->M_E" in names and "M_E->W" not in names
    for a, b in [("E-1", "E-2"), ("E-2", "E-3"), ("E-3", "Q2"), ("GAP_S", "Q2"), ("O_OUT", "O_IN")]:
        assert f"{a}->{b}" in names and f"{b}->{a}" in names


def test_leg_poses_come_from_the_node_table_and_yaw_from_yaw_deg_or_the_leg():
    nodes = V7["nodes"]
    by = {x["leg"]: x for x in pt.legs(V7)}
    leg = by["E-3->Q2"]
    assert (leg["sx"], leg["sy"]) == (nodes["E-3"]["x"], nodes["E-3"]["y"])
    assert math.isclose(leg["gyaw"], math.radians(nodes["Q2"]["yaw_deg"]))
    # yaw_deg가 없는 노드는 다리 방향
    assert "yaw_deg" not in nodes["O_OUT"]
    leg = by["O_OUT->O_IN"]
    want = math.atan2(nodes["O_IN"]["y"] - nodes["O_OUT"]["y"], nodes["O_IN"]["x"] - nodes["O_OUT"]["x"])
    assert math.isclose(leg["syaw"], want)


def test_percentile_is_linear_between_ranks():
    assert pt.percentile([1, 2, 3, 4, 5], 50) == 3
    assert math.isclose(pt.percentile([0, 10], 95), 9.5)
    assert math.isclose(pt.percentile(list(range(1, 21)), 95), 19.05)
    assert math.isnan(pt.percentile([], 50))


def test_path_length_and_summary_count_only_successful_calls():
    assert math.isclose(pt.path_length([(0, 0), (3, 4), (3, 5)]), 6.0)
    rows = [{"ok": True, "plan_ms": 10.0, "length_m": 1.0},
            {"ok": True, "plan_ms": 30.0, "length_m": 1.2},
            {"ok": False, "plan_ms": "", "length_m": ""}]
    s = pt.summarize(rows)
    assert (s["calls"], s["fail"]) == (3, 1)
    assert s["p50_ms"] == 20.0 and math.isclose(s["length_m"], 1.1)


def test_a_leg_stops_after_two_identical_failures_only():
    fail = {"ok": False, "error_code": 208, "error_msg": "no path"}
    other = {"ok": False, "error_code": 207, "error_msg": "timeout"}
    ok = {"ok": True, "error_code": 0, "error_msg": ""}
    assert pt.stop_leg([fail, dict(fail)])
    assert not pt.stop_leg([fail])
    assert not pt.stop_leg([fail, other])
    assert not pt.stop_leg([ok, fail])
    assert not pt.stop_leg([fail, fail, ok])


def test_help_runs_without_ros_on_the_path():
    run = subprocess.run([sys.executable, str(ROOT / "tools" / "real_pode" / "plan_time.py"), "-h"],
                         capture_output=True, text=True)
    assert run.returncode == 0 and "--repeat" in run.stdout
