"""judge.py · compare.py의 셈을 만든 궤적으로 본다(ROS 없이). python3 -m pytest test_gz_judge.py"""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare as cp  # noqa: E402
import judge as jd  # noqa: E402


def drive(*points, t0=0.0, speed=0.1, hz=20):
    """점들을 잇는 일정 속도 궤적."""
    out, t = [(t0, *points[0], 0.0)], t0
    for a, b in zip(points, points[1:], strict=False):
        n = max(1, round(math.dist(a, b) / speed * hz))
        for k in range(1, n + 1):
            t += 1 / hz
            out.append((t, a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, 0.0))
    return out


def rest(track, seconds, hz=20):
    t, x, y, yaw = track[-1]
    return track + [(t + k / hz, x, y, yaw) for k in range(1, round(seconds * hz) + 1)]


def test_poly_dist():
    a = jd.rect(0, 0, 1, 1)
    assert jd.poly_dist(a, jd.rect(1.5, 0, 2, 1)) == pytest.approx(0.5)
    assert jd.poly_dist(a, jd.rect(2, 2, 3, 3)) == pytest.approx(math.sqrt(2))
    assert jd.poly_dist(a, jd.rect(0.4, -1, 0.6, 2)) == 0.0  # 십자로 겹침: 꼭짓점은 서로 밖


def test_touch_counts_episodes_not_samples():
    body = jd.rect(-0.05, -0.05, 0.05, 0.05)
    box = jd.rect(0.5, -0.1, 0.6, 0.1)
    there = drive((0, 0), (0.46, 0), (0.3, 0), (0.46, 0), (0, 0))
    low, hits = jd.touch(body, there, [box])
    assert low == 0.0 and len(hits) == 2
    low, hits = jd.touch(body, drive((0, 0), (0.4, 0)), [box])
    assert low == pytest.approx(0.05, abs=3e-3) and hits == []


def test_touch_pair():
    body = jd.rect(-0.05, -0.05, 0.05, 0.05)
    low, hits = jd.touch_pair(body, drive((0, 0), (1, 0)), drive((1, 0), (0, 0)))
    assert low == 0.0 and len(hits) == 1
    low, hits = jd.touch_pair(body, drive((0, 0), (1, 0)), drive((1, 0.2), (0, 0.2)))
    assert low == pytest.approx(0.1, abs=1e-3) and hits == []


def test_speed_and_stops():
    track = drive((0, 0), (0.5, 0))
    track = rest(track, 4.0)
    track += drive((0.5, 0), (1.0, 0), t0=track[-1][0])[1:]
    slow = jd.held(jd.speeds(track), 0.0, 99.0, lambda r: r[1] < jd.STOPPED)
    assert len(slow) == 1 and jd.total(slow) == pytest.approx(4.0, abs=0.4)


def order(t, robot, *ends):
    return {"t": t, "out": "MoveOrderCmd", "robot": robot, "base": [{"end_node": e} for e in ends[:1]], "horizon": [{"end_node": e} for e in ends[1:]]}


def test_trips():
    dock = lambda t, d: {"t": t, "out": "DockCmd", "robot": "pode1", "dock_id": d}  # noqa: E731
    rows = [order(1, "pode1", "E-3", "Q2"), order(5, "pode1", "Q1", "W_F"), dock(9, "WORK"), order(20, "pode1", "O_X"), dock(40, "OUTBOUND"),
            order(50, "pode1", "O_OUT", "E-2"), dock(60, "P-2"), order(70, "pode1", "E-2", "Q2"), order(1, "pode3", "E-1")]
    got = [(leg["frm"], leg["to"], leg["t0"], leg["t1"], leg["done"]) for leg in jd.trips_of(rows, 99)]
    assert got == [("start", "WORK", 1, 9, True), ("WORK", "OUTBOUND", 20, 40, True), ("OUTBOUND", "P-2", 50, 60, True), ("P-2", "WORK", 70, 99, False)]


def test_express():
    assert jd.used_express(drive((1.8, 0.84), (1.7, 0.882), (0.66, 0.882)))
    assert not jd.used_express(drive((1.8, 0.6), (1.645, 0.55), (0.46, 0.62)))
    assert not jd.used_express(drive((0.6, 0.882), (0.8, 0.882), (0.6, 0.882)))  # 끝만 들어갔다 나옴


def test_return_drive():
    south = drive((0.38, 0.24), (1.66, 0.15))
    assert jd.return_drive(south)[::2] == ("south", False)
    middle = drive((0.2, 0.62), (1.6, 0.6), (1.66, 0.15))
    assert jd.return_drive(middle)[::2] == ("middle", False)
    through = drive((0.2, 0.62), (1.13, 0.6), (1.14, 0.2), (1.66, 0.15))
    assert jd.return_drive(through)[::2] == ("middle", True)
    turned = drive((0.6, 0.6), (0.85, 0.6), (0.6, 0.6), (0.6, 0.2), (1.66, 0.15))
    assert jd.return_drive(turned)[0] == "south" and jd.return_drive(turned)[3] == ["middle", "south"]


def test_chosen():
    events = [(5, "pode1", "AISLE_CHOSEN", "middle: 21.0 s, south 24.0 s"), (8, "pode1", "AISLE_CHANGED", "south after a block"),
              (9, "pode2", "AISLE_CHOSEN", "middle"), (30, "pode1", "AISLE_CHOSEN", "middle")]
    assert jd.chosen(events, "pode1", 0, 20) == ("south", 1)
    assert jd.chosen(events, "pode1", 0, 6) == ("middle", 0)
    assert jd.chosen(events, "pode2", 10, 20) == ("", 0)


def test_caps():
    trips = [{"robot": "pode1", "t1": 30.0}]
    points = [(10, 0.08), (11, 0.08), (12, 0.06), (13.5, 0.0), (28.5, 0.07), (29.5, 0.07), (40, 0.05), (41, 0.05), (60, 0.05)]
    got = [(c["t0"], c["t1"]) for c in jd.caps_of(points, trips, "pode1")]
    assert got == [(10, 13.5), (28.5, 30.0), (40, 44.0), (60, 63.0)]  # 풀림, 다리 끝, 다시 오지 않음 둘
    rows = jd.speeds(drive((0, 0), (0.6, 0), t0=10.0, speed=0.06))
    cap, speed, over = jd.follow({"t0": 10, "t1": 15, "steps": [(10, 0.06)]}, rows)
    assert cap == pytest.approx(0.06) and speed == pytest.approx(0.06, abs=1e-3) and over == 0.0


def live(limit):
    out = []
    for r in jd.ROBOTS:
        plugin = "nav2_navfn_planner::NavfnPlanner" if r == "pode3" else "nav2_smac_planner::SmacPlanner2D"
        checker = "Simple" if r == "pode3" else "Pose"
        out += [f"{r} pode_fsm:fleet_speed_limit Boolean value is: {limit} ", f"{r} pode_fsm:early_yield Boolean value is: True ",
                f"{r} pode_fsm:amcl_refresh Boolean value is: True ", f"{r} planner_server:GridBased.plugin String value is: {plugin} ",
                f"{r} controller_server:progress_checker.plugin String value is: nav2_controller::{checker}ProgressChecker ",
                f"{r} controller_server:progress_checker.movement_time_allowance Double value is: 3.0 "]
    return "\n".join(out)


def test_live_values():
    assert jd.live_problems(live(True), True) == []
    assert len(jd.live_problems(live(False), True)) == 3
    assert len(jd.live_problems("pode1 pode_fsm:fleet_speed_limit Parameter not set. ", False)) == 16


def fake(root, name, valid=True, **change):
    base = {key: 1.0 for key, _, _ in cp.ROWS} | {"valid": valid, "why": [] if valid else ["rtf"], "shipped": 6, "all_shipped": True, "robot_contacts": 0,
                                                 "isolated": [], "aisle_agree": "2/3", "caps": []}
    (root / name).mkdir(exist_ok=True)
    (root / name / "verdict.json").write_text(json.dumps(base | change))


def test_compare(tmp_path):
    for k, (a, b) in enumerate(((60, 40), (62, 42), (64, 44)), 1):
        fake(tmp_path, f"off_{k}", wait_s=a, express_share=0.5, orders_per_min=1.0 + k / 100)
        fake(tmp_path, f"on_{k}", valid=k != 2, wait_s=b, orders_per_min=1.0 + k / 100)
    fake(tmp_path, "on_2b", wait_s=42, orders_per_min=1.02)
    runs, bad = cp.pick(tmp_path)
    assert bad == ["on_2: rtf"] and [v["wait_s"] for v in runs["on"].values()] == [40, 42, 44]
    assert cp.stats([60, 62, 64], [40, 42, 44]) == pytest.approx((62, 42, -20, math.sqrt(8 / 3)))
    assert [ok for _, ok, _ in cp.verdict(runs)] == [True] * 5
    assert "모두 됨, 나아짐은 됨" in cp.report(tmp_path)
    (tmp_path / "on_3/verdict.json").write_text(json.dumps(json.loads((tmp_path / "on_3/verdict.json").read_text()) | {"robot_contacts": 1}))
    assert "안 된 것이 있음" in cp.report(tmp_path)


def test_small_drop_is_not_a_gain(tmp_path):
    """줄었어도 표준오차의 2배 안이면 나아졌다고 하지 않는다."""
    for k, (a, b) in enumerate(((60, 59), (70, 71), (80, 77)), 1):
        fake(tmp_path, f"off_{k}", wait_s=a, orders_per_min=1.0 + k / 100)
        fake(tmp_path, f"on_{k}", wait_s=b, orders_per_min=1.0 + k / 100)
    assert cp.verdict(cp.pick(tmp_path)[0])[3][1] is None
    assert "나아짐은 말할 수 없음" in cp.report(tmp_path)


def test_more_dock_stops_with_the_switches_on_is_not_a_pass(tmp_path):
    for k, (a, b) in enumerate(((60, 40), (62, 42), (64, 44)), 1):
        fake(tmp_path, f"off_{k}", wait_s=a, orders_per_min=1.0 + k / 100)
        fake(tmp_path, f"on_{k}", wait_s=b, orders_per_min=1.0 + k / 100)
    fake(tmp_path, "off_1", valid=False, dock_stop=True, wait_s=60)
    fake(tmp_path, "off_1c", wait_s=60, orders_per_min=1.01)
    assert cp.dock_stops(tmp_path) == [1, 0] and 1 in cp.pick(tmp_path)[0]["off"]
    assert "모두 됨, 나아짐은 됨" in cp.report(tmp_path)
    for name in ("on_1", "on_2"):
        fake(tmp_path, name, valid=False, dock_stop=True, wait_s=40)
        fake(tmp_path, name + "b", wait_s=41, orders_per_min=1.01)
    assert cp.dock_stops(tmp_path) == [1, 2] and "안 된 것이 있음" in cp.report(tmp_path)


def test_dock_stops_counts_only_run_folders_and_does_not_need_a_verdict(tmp_path):
    for name in ("off_10", "off_1_backup", "off_1.old"):
        fake(tmp_path, name, valid=False, dock_stop=True)
    (tmp_path / "on_2b").mkdir()  # 판정기가 죽은 판: 끝 줄만 남는다
    (tmp_path / "on_2b" / "meta.txt").write_text("on_2b cell on layout 2\nend: DOCKSTOP pode1 2026-12-28T01:46:06+09:00\n")
    fake(tmp_path, "on_2", valid=False, dock_stop=True)
    assert cp.dock_stops(tmp_path) == [0, 2]


def test_express_share_already_full_is_a_fail(tmp_path):
    for k in (1, 2, 3):
        fake(tmp_path, f"off_{k}", express_share=1.0)
        fake(tmp_path, f"on_{k}", express_share=1.0)
    name, ok, why = cp.verdict(cp.pick(tmp_path)[0])[-1]
    assert name.startswith("급행 스위치") and ok is False and "늘 수 없음" in why


def test_a_memory_stop_is_not_a_valid_run(tmp_path):
    (tmp_path / "meta.txt").write_text("off_1 cell off layout 1\nend: MEMSTOP 1700 MB 2026-12-28T01:46:06+09:00\n")
    assert "MEMSTOP 1700 MB" in jd.problems(tmp_path, {}, None, {}, 0.99)
    (tmp_path / "meta.txt").write_text("off_1 cell off layout 1\nend: MEMSTOP 150 MB swap 2026-12-28T01:46:06+09:00\n")
    assert "MEMSTOP 150 MB" in jd.problems(tmp_path, {}, None, {}, 0.99)
    (tmp_path / "meta.txt").write_text("off_1 cell off layout 1\nend: finished 2026-12-28T01:46:06+09:00\n")
    assert not any("MEMSTOP" in w or "finished" in w for w in jd.problems(tmp_path, {}, None, {}, 0.99))


def moves(*times, robot="pode1"):
    return [{"t": t, "out": "MoveOrderCmd", "robot": robot, "base": [{"end_node": "W_F"}]} for t in times]


def test_a_run_with_no_transport_command_for_180_s_is_stalled():
    tick = [{"t": 290.0, "in": "tick", "args": []}]
    sold = [{"t": 100.0 + k, "out": "ReportOrderCmd", "order_id": f"R-00{k}", "status": "SHIPPED"} for k in range(1, 7)]
    assert jd.stalled([*moves(20, 100), *tick]) == 100.0
    assert jd.stalled([*moves(20, 115), *tick]) is None  # 175 s
    assert jd.stalled([*moves(20, 100), *moves(200, robot="pode3"), *tick]) == 100.0  # 청소 로봇은 세지 않는다
    assert jd.stalled([*moves(20, 100), *sold, *tick]) is None  # 다 출고했고 청소만 남았다
    assert jd.stalled(tick) is None  # 아직 아무도 떠나지 않았다


def test_an_isolated_robot_does_not_wait():
    rows = [*moves(20), {"t": 60.0, "out": "EventOut", "robot": "pode1", "code": "ROBOT_ISOLATED", "detail": "NAV_ABORTED; holds ['HALL']"},
            *moves(70, robot="pode2")]
    legs = {leg["robot"]: leg for leg in jd.trips_of(rows, 300.0)}
    assert legs["pode1"]["t1"] == 60.0 and not legs["pode1"]["done"] and legs["pode2"]["t1"] == 300.0
