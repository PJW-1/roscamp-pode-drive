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


# ---- 빠진 기록은 합격이 아니라 판정 못 함이다 ----
def _g6(robots=("pode1", "pode2", "pode3")):
    pytest.importorskip("fleet_core")
    tracks = {"pode1": (0.12, 0.20), "pode2": (0.38, 0.20), "pode3": (1.20, 0.638)}
    truth = {r: _truth_line(100, 110, x, x + 0.2, y) for r, (x, y) in tracks.items() if r in robots}
    ev = [(120.0 + i, "ORDER_SHIPPED", "pode1", f"order {i}") for i in range(8)]
    pairs = [(t, t) for t, *_ in truth.get("pode3", [])]
    return analyze.facts_of("g6_1", truth, [], [(100.0, False, False, False)],
                            [(100.0, "MOVING")], sorted(ev), [], pairs)


def test_a_g6_run_with_every_robot_recorded_passes():
    v = analyze.judge(_g6())
    assert v["pass"] and v["verdict"] == "pass", v


def test_a_missing_transport_truth_is_undetermined_not_a_pass():
    f = _g6(robots=("pode1", "pode3"))
    assert f["contact"]["pode2"] is None and f["truth_missing"] == ["pode2"]
    v = analyze.judge(f)
    assert v["checks"]["contact_0"] is None
    assert not v["pass"] and v["verdict"] == "undetermined"


# 2회차 검토: 참 자세가 빠진 운반 로봇 곁의 알림은 헛 알림으로 세지 않고 판정 못 함
def test_an_alert_near_a_transport_without_truth_is_undetermined_not_a_failure():
    f = _g6(robots=("pode1", "pode3"))
    f2 = analyze.facts_of("g6_1", {r: v for r, v in _g6_truth(("pode1", "pode3")).items()}, [],
                          [(100.0, False, False, False)], [(100.0, "MOVING")],
                          sorted([(120.0 + i, "ORDER_SHIPPED", "pode1", f"order {i}") for i in range(8)]
                                 + [(105.0, "CLEAN_OBSTACLE", "pode3",
                                     "line 3: obstacle at (0.40, 0.20), deferred (1)")]),
                          [], [(t, t) for t, *_ in _g6_truth(("pode1", "pode3"))["pode3"]])
    assert f["truth_missing"] == f2["truth_missing"] == ["pode2"]
    assert f2["false_alerts_far_from_transports"] is None
    v = analyze.judge(f2)
    assert v["checks"]["false_alerts_far_from_transports_0"] is None
    assert not v["pass"] and v["verdict"] == "undetermined"


def _g6_truth(robots):
    tracks = {"pode1": (0.12, 0.20), "pode2": (0.38, 0.20), "pode3": (1.20, 0.638)}
    return {r: _truth_line(100, 110, x, x + 0.2, y) for r, (x, y) in tracks.items() if r in robots}


def _g5(watch=True, states=True):
    pytest.importorskip("fleet_core")
    truth = {"pode3": _truth_line(100, 110, 1.20, 1.40, 0.638)}
    edges = [(400.0 + k, "CLEAN_EDGE_LEG_DONE", "pode3", f"edge {k} ({k + 1}/4)") for k in range(4)]
    ev = _events_lap(range(14), extra=edges)
    pairs = [(t, t) for t, *_ in truth["pode3"]]
    return analyze.facts_of("g5_1", truth, [], [(100.0, False, False, False)] if watch else [],
                            [(100.0, "MOVING")] if states else [], ev, [], pairs)


def test_a_good_g5_run_passes():
    v = analyze.judge(_g5())
    assert v["pass"] and v["verdict"] == "pass", v


@pytest.mark.parametrize("kw, unknown", [
    ({"watch": False}, {"detections_0", "suspects_0", "no_progress_0"}),
    ({"states": False}, {"blocked_reports_0"})])
def test_missing_watch_or_state_samples_are_undetermined(kw, unknown):
    v = analyze.judge(_g5(**kw))
    assert {k for k, x in v["checks"].items() if x is None} == unknown
    assert not v["pass"] and v["verdict"] == "undetermined"


def test_a_failed_check_wins_over_a_missing_record():
    f = _g6(robots=("pode1", "pode3"))
    f["shipped"] = 7
    v = analyze.judge(f)
    assert v["verdict"] == "fail" and not v["pass"]


# ---- G7 "상자 앞에서 섬": 그 정지 구간의 상자 최소 틈이 감지 앞 거리(0.30 m) 안 ----
def _g7_stop(gap):
    pytest.importorskip("fleet_core")
    box = scenes.SCENES["edge"].xy
    # 가장자리 선을 동쪽으로 와서 몸 앞면과 상자 면 사이 gap에 선다
    stop_x = box[0] - 0.04 - gap - 0.04
    truth = {"pode3": _truth_line(100, 110, stop_x - 0.5, stop_x, box[1])
             + _truth_line(110.1, 125, stop_x, stop_x, box[1])}
    pairs = [(t, t) for t, *_ in truth["pode3"]]
    return analyze.facts_of("g7_1", truth, [], [(100.0, False, False, False)], [],
                            _events_lap(range(14)), _mover(box, 90.0), pairs)


@pytest.mark.parametrize("gap, want", [(0.03, True), (0.29, True), (0.50, False)])
def test_g7_stopping_before_the_box_needs_the_box_within_the_look_distance(gap, want):
    assert _g7_stop(gap)["stopped_before_object"] is want


# ---- run_boards.sh: 분석 오류면 멈추고, 끝에서 판정을 돌려 남긴다 ----
def _boards(tmp_path, check_rc, judge_rc=0):
    """run_boards.sh의 판 돌리기 · 판정만 대역 one · analyze로 돌린다(Gazebo 없이)."""
    script = f"""
RUN_BOARDS_LIB=1 source "{HERE / 'run_boards.sh'}"
R="{tmp_path}"
one() {{ mkdir -p "$R/$1"; echo "$1" >> "$R/ran.txt"; }}
analyze() {{
  if [ "$1" = --check ]; then
    n=$(basename "$2"); echo "{{\\"run\\": \\"$n\\"}}"
    for kv in {check_rc}; do [ "${{kv%%=*}}" = "$n" ] && return "${{kv#*=}}"; done
    return 0
  fi
  echo "$*" > "$R/judged.txt"; return {judge_rc}
}}
boards g5_1 g5_2 g5_3
echo "rc=$?"
"""
    run = subprocess.run(["bash", "-c", script], capture_output=True, text=True, timeout=60)
    ran = (tmp_path / "ran.txt").read_text().split() if (tmp_path / "ran.txt").exists() else []
    judged = (tmp_path / "judged.txt").read_text() if (tmp_path / "judged.txt").exists() else None
    rc = int(run.stdout.strip().rsplit("rc=", 1)[-1]) if "rc=" in run.stdout else None
    return run, rc, ran, judged


def test_boards_judge_every_run_at_the_end(tmp_path):
    run, rc, ran, judged = _boards(tmp_path, "")
    assert ran == ["g5_1", "g5_2", "g5_3"], run.stdout + run.stderr
    assert rc == 0
    assert judged is not None and "--json" in judged
    assert all(f"{tmp_path}/g5_{i}" in judged for i in (1, 2, 3))


def test_boards_report_a_failed_judgement(tmp_path):
    run, rc, ran, judged = _boards(tmp_path, "", judge_rc=4)
    assert rc == 4 and judged is not None


def test_boards_stop_on_an_analysis_error_and_still_judge_what_ran(tmp_path):
    run, rc, ran, judged = _boards(tmp_path, "g5_2=1")
    assert ran == ["g5_1", "g5_2"], run.stdout + run.stderr
    assert rc == 1
    assert "analyze --check failed" in run.stdout
    assert judged is not None and f"{tmp_path}/g5_1" in judged


def test_boards_rerun_a_discarded_run(tmp_path):
    run, rc, ran, judged = _boards(tmp_path, "g5_2=3")
    assert ran == ["g5_1", "g5_2", "g5_2", "g5_2", "g5_3"], run.stdout + run.stderr
    assert rc == 3


def test_rising_edges_and_still_spans():
    assert analyze.rising([(0, False), (1, True), (2, True), (3, False), (4, True)]) == [1, 4]
    sp = [(t / 10, 0.0 if 10 <= t <= 30 else 0.1) for t in range(50)]
    assert analyze.still_spans(sp) == [(1.0, 3.0)]
    assert math.isclose(analyze.point_object_gap({"shape": "box", "xy": (0, 0)}, (0.14, 0)), 0.10)
