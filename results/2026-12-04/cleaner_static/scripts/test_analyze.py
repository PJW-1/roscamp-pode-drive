"""판정 · 장면 스크립트를 가짜 입력으로 시험한다(Gazebo 없이). python3 -m pytest test_analyze.py"""
import math
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze  # noqa: E402
import board_mover  # noqa: E402
import scenes  # noqa: E402

CRITERIA = HERE.parents[3] / "docs" / "cleaner_static_obstacle_criteria_2026-12-03.md"


# ---- 장면은 기준 문서의 숫자와 같다 ----
def test_scenes_match_the_criteria():
    text = CRITERIA.read_text(encoding="utf-8")
    written = {"line": "(1.413, 0.638)", "wide": "(0.375, 0.488)", "edge": "(1.30, 0.086)",
               "r2": "(1.45, 0.15)"}
    for key, s in scenes.SCENES.items():
        assert written[key] in text, key
        assert s.xy == tuple(float(v) for v in written[key].strip("()").split(", ")), key
    assert scenes.BOX_HALF == 0.04 and scenes.CYLINDER_R == 0.05
    judged = sum(n for g, n in scenes.COUNTS.items() if g != "ref_off")
    assert judged == 23
    assert scenes.board_of("g8b_2").watch == "progress"
    assert scenes.board_of("ref_off_1").manager is False


def test_the_scenario_loads():
    pytest.importorskip("fake_robots")
    from fake_robots.scenario import load_scenario
    s = load_scenario(HERE / "v7_cleaner_alone.yaml")
    assert list(s.robots) == ["pode3"] and not s.orders


def test_the_mover_plan_and_object_gap():
    lines = board_mover.plan("g2_1")
    assert any("static_box" in x and "(1.413, 0.638)" in x for x in lines)
    assert any("remove it 5.0 s" in x for x in lines)
    assert not any("remove" in x for x in board_mover.plan("g1_1"))
    r2 = scenes.SCENES["r2"]
    assert board_mover.object_gap(r2, 1.45, 0.25) == pytest.approx(0.05)
    box = scenes.SCENES["line"]
    assert board_mover.object_gap(box, 1.413, 0.638) == 0.0
    assert board_mover.object_gap(box, 1.413 + 0.14, 0.638) == pytest.approx(0.10)
    out = subprocess.run([sys.executable, str(HERE / "board_mover.py"), "--run", "g8a_1", "--dry-run"],
                         capture_output=True, text=True, check=True).stdout
    assert "cylinder r 0.05" in out and "edge 1" in out


# ---- 몸 틈 ----
def test_body_gap_to_a_box_ahead():
    pytest.importorskip("fleet_core")
    obj = {"shape": "box", "xy": (1.0, 0.5)}
    # 몸 앞면 x + 0.040, 상자 면 0.96
    gap, inside = analyze.object_gap(obj, 0.90, 0.5, 0.0)
    assert gap == pytest.approx(0.96 - 0.94, abs=1e-3) and not inside
    gap, inside = analyze.object_gap(obj, 0.95, 0.5, 0.0)
    assert gap < 0
    cyl = {"shape": "cylinder", "xy": (1.0, 0.5)}
    gap, _ = analyze.object_gap(cyl, 0.90, 0.5, 0.0)
    assert gap == pytest.approx(1.0 - 0.94 - 0.05, abs=1e-3)


def test_sim_clock_and_rtf():
    pairs = [(10.0, 0.0), (12.0, 1.8), (14.0, 3.6)]
    clock = analyze.SimClock(pairs)
    assert clock(11.0) == pytest.approx(0.9)
    assert analyze.rtf(pairs) == pytest.approx(0.9)


# ---- 가짜 판 ----
def _truth_line(t0, t1, x0, x1, y, dt=0.1):
    n = int(round((t1 - t0) / dt))
    return [(t0 + i * dt, x0 + (x1 - x0) * i / n, y, 0.0) for i in range(n + 1)]


def _events_lap(done, deferred=(), extra=()):
    ev = [(1.0, "CLEAN_LAP_START", "pode3", "lap 1, 14 lines (0 gaps)")]
    t = 2.0
    for k in done:
        ev.append((t, "CLEAN_LINE_DONE", "pode3", f"line {k} ({len(ev)}/14)"))
        t += 1
    for k in deferred:
        ev.append((t, "CLEAN_LINE_DEFERRED", "pode3", f"line {k} (1): obstacle"))
        t += 1
    ev += list(extra)
    ev.append((500.0, "CLEAN_LAP_DONE", "pode3", "lap 1 in 499.0 s: ..."))
    ev.append((520.0, "CLEAN_LAPS_END", "pode3", "1 laps done, stays at P-1"))
    return sorted(ev)


def _mover(xy, t=5.0):
    return [{"t": t, "ev": "place", "ok": True}, {"t": t + 1, "ev": "model", "x": xy[0], "y": xy[1]}]


def _g1(contact=False, false_alert=False, line6_done=False):
    pytest.importorskip("fleet_core")
    box = scenes.SCENES["line"].xy
    # 줄 6을 동쪽으로 와서 상자 앞(몸 앞면과 상자 면 3 cm)에서 선다
    stop_x = box[0] - 0.04 - 0.03 - 0.04 + (0.05 if contact else 0.0)
    truth = {"pode3": _truth_line(100, 110, 1.163, stop_x, box[1])
             + _truth_line(110.1, 125, stop_x, stop_x, box[1])}
    alert = [(121.0, "CLEAN_OBSTACLE", "pode3",
              f"line 6: obstacle at ({box[0] - 0.04:.2f}, {box[1]:.2f}) for 10 s, deferred (1)")]
    if false_alert:
        alert.append((300.0, "CLEAN_OBSTACLE", "pode3", "line 2: obstacle at (0.30, 0.49) for 10 s"))
    done = [k for k in range(14) if k != 6 or line6_done]
    ev = _events_lap(done, () if line6_done else (6,), alert)
    pairs = [(t + 50.0, t) for t, *_ in truth["pode3"]]
    return analyze.facts_of("g1_1", truth, [], [(120.0, True, False, False)], [], ev,
                            _mover(box), pairs)


def test_a_good_g1_run_passes():
    f = _g1()
    assert analyze.discard(f) == []
    v = analyze.judge(f)
    assert v["pass"], v
    assert f["object_alerts"] == 1 and f["object_min_gap"] == pytest.approx(0.03, abs=2e-3)


@pytest.mark.parametrize("kw, failed", [({"contact": True}, "contact_0"),
                                        ({"false_alert": True}, "false_alerts_0"),
                                        ({"line6_done": True}, "deferred_lines")])
def test_a_bad_g1_run_fails_the_right_check(kw, failed):
    v = analyze.judge(_g1(**kw))
    assert not v["pass"] and not v["checks"][failed]


def test_slow_or_objectless_runs_are_discarded():
    f = _g1()
    f["rtf"] = 0.85
    assert analyze.discard(f)
    f = _g1()
    f["object"]["model_seen"] = False
    assert analyze.discard(f)


def _g8b(no_progress_at=None, sent_after=False, edge_done=False):
    pytest.importorskip("fleet_core")
    cyl = scenes.SCENES["r2"].xy
    stand = (1.38, 0.083)
    truth = {"pode3": _truth_line(200, 210, 1.20, stand[0], stand[1])
             + _truth_line(210.1, 240, stand[0], stand[0], stand[1])}
    odom = [(t, 0.12) for t in [200 + 0.1 * i for i in range(400)]]
    watch = [(200.0, False, False, False)]
    ev = _events_lap(range(14), extra=[(150.0, "CLEAN_SENT", "pode3", "edge 1 to clean_edge_1")])
    if no_progress_at is not None:
        watch += [(no_progress_at - 1.0, False, True, False), (no_progress_at, False, True, True)]
        ev.append((no_progress_at + 0.2, "CLEAN_NO_PROGRESS", "pode3", "edge 1: at (1.38, 0.08)"))
        if sent_after:
            ev.append((no_progress_at + 5, "CLEAN_SENT", "pode3", "edge 2 to clean_edge_2"))
    if edge_done:
        ev.append((260.0, "CLEAN_EDGE_LEG_DONE", "pode3", "edge 1 (2/4)"))
    pairs = [(t, t) for t, *_ in truth["pode3"]]
    return analyze.facts_of("g8b_1", truth, odom, sorted(watch), [], sorted(ev), _mover(cyl, 190),
                            pairs)


def test_g8b_catches_the_wedge_in_time():
    f = _g8b(no_progress_at=214.0)
    assert f["stuck_onset"] == pytest.approx(210.1, abs=0.15)
    assert analyze.discard(f) == []
    assert analyze.judge(f)["pass"], analyze.judge(f)


@pytest.mark.parametrize("kw, failed", [({"no_progress_at": 217.0}, "no_progress_within_5s"),
                                        ({"no_progress_at": 214.0, "sent_after": True},
                                         "no_sent_after_no_progress"),
                                        ({"no_progress_at": 214.0, "edge_done": True},
                                         "edge1_not_done")])
def test_g8b_failures(kw, failed):
    v = analyze.judge(_g8b(**kw))
    assert not v["pass"] and not v["checks"][failed]


def test_g8b_without_a_wedge_is_rerun():
    f = _g8b(no_progress_at=214.0)
    f["stuck_onset"] = None
    assert any("wedge" in w for w in analyze.discard(f))


def test_rising_edges_and_still_spans():
    assert analyze.rising([(0, False), (1, True), (2, True), (3, False), (4, True)]) == [1, 4]
    sp = [(t / 10, 0.0 if 10 <= t <= 30 else 0.1) for t in range(50)]
    assert analyze.still_spans(sp) == [(1.0, 3.0)]
    assert math.isclose(analyze.point_object_gap({"shape": "box", "xy": (0, 0)}, (0.14, 0)), 0.10)
