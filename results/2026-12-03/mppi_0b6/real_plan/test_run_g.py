"""scripts/run_g.sh 미리 돌리기(DRY=1) 시험. 로봇 · ROS 없이 명령 순서만 본다.
  python3 -m pytest -q results/2026-12-03/mppi_0b6/real_plan/test_run_g.py
"""
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / "scripts" / "run_g.sh"
sys.path.insert(0, str(HERE.parents[3] / "tools" / "nav_bench"))
import metrics  # noqa: E402

CTLS = ["FollowPathMPPI", "FollowPathMPPI_G", "FollowPathGoal"]


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


def test_script_parses():
    assert subprocess.run(["bash", "-n", str(SCRIPT)]).returncode == 0


def test_dry_run_touches_nothing_and_exits_zero():
    before = sorted(p.name for p in HERE.iterdir())
    run, lines = _dry()
    assert run.returncode == 0, run.stdout + run.stderr
    assert sorted(p.name for p in HERE.iterdir()) == before  # runs/ · robot/를 만들지 않는다
    # 실제로 ssh · scp를 부르지 않는다(모든 원격 · PC 명령은 출력 줄이다)
    assert not [ln for ln in lines if ln.startswith("ssh ")]


def test_dry_run_legs_alternate_with_10_counted_legs_each_in_run_order():
    _, lines = _dry()
    legs = [re.match(r"구간 (\d+) 묶음 (\d+) (\S+) (\S+) -> ", ln) for ln in lines]
    legs = [m.groups() for m in legs if m]
    assert len(legs) == 31
    assert legs[0][2:] == ("FollowPathGoal", "start")
    counted = legs[1:]
    for ctl in CTLS:
        assert sum(1 for leg in counted if leg[2] == ctl) == 10
    blocks = [counted[i][2] for i in range(0, 30, 2)]
    want = [c for r in range(5) for c in metrics.run_order(r, CTLS)]
    assert blocks == want
    assert [leg[3] for leg in counted] == ["to_e3", "to_oout"] * 15
    sends = [ln for ln in lines if "ros2 action send_goal /pode2/navigate_to_pose" in ln]
    assert len(sends) == 31


def test_dry_run_selects_before_every_block_and_returns_to_rpp_at_the_end():
    _, lines = _dry()
    marks = [ln for ln in lines if ln.startswith("고름: ") or re.match(r"구간 \d+ 묶음", ln)]
    # 출발 구간 앞에 RPP, 묶음마다 두 구간 앞에 그 controller
    assert marks[0] == "고름: FollowPathGoal"
    for i in range(15):
        sel, a, b = marks[2 + 3 * i: 5 + 3 * i]
        ctl = sel.split(": ")[1]
        assert f" {ctl} to_e3 " in a and f" {ctl} to_oout " in b
    pubs = [ln for ln in lines if "/pode2/controller_selector" in ln]
    assert len(pubs) == 17 and "{data: FollowPathGoal}" in pubs[-1]


def test_dry_run_order_bag_start_rviz_drive_pause_stop_fetch():
    _, lines = _dry()

    def at(text):
        found = [i for i, ln in enumerate(lines) if text in ln]
        assert found, text
        return found[0]

    bag = at("BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start pode2 1203_g")
    start = at("MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708 0.12")
    rviz = at("RVIZ_MPPI=1 ")
    first = at("ros2 action send_goal")
    pause = at("{command: 1}")
    stop = at("./stop.sh")
    bag_stop = at("./bag_record.sh stop")
    fetch = at("scp -q -r pinky@192.168.0.201:nav2fleet_real/bags/1203_g")
    assert bag < start < rviz < first < pause < stop < bag_stop < fetch
    assert at("cpu_log.py") < start
    for ctl in ("FollowPathMPPI", "FollowPathMPPI_G"):
        assert any("timing_report.py" in ln and f"--controller {ctl} " in ln for ln in lines)
    assert any("g_valid.py" in ln for ln in lines) and any("real_legs.py" in ln for ln in lines)


def test_rviz_off_has_no_rviz_line_and_tag_is_used():
    _, lines = _dry(RVIZ="0", TAG="1204_g")
    assert not [ln for ln in lines if "rviz_pc.sh" in ln]
    assert any("bag_record.sh start pode2 1204_g" in ln for ln in lines)


def test_bad_values_are_refused():
    for extra in ({"DRY": "yes"}, {"RVIZ": "2"}, {"TAG": "a b"}):
        run, _ = _dry(**extra)
        assert run.returncode == 2
