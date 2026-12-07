"""v2 판정 · 장면 · 판 돌리기 스크립트를 가짜 입력으로 시험한다(Gazebo 없이).

    PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider test_analyze.py      # Windows
    python3 -m pytest -q test_analyze.py                                     # WSL

v2 사건 문구는 손으로 쓰지 않고 pc/fleet_core/fleet_core/traffic/zone/cleaning.py의 f-string을 그대로 그려 쓴다
(Phrases). 그래서 관제 쪽 문구가 바뀌면 analyze.py의 정규식이 그 문구를 못 읽어 시험이 깨진다.
"""
import ast
import math
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
# Windows에서도 fleet_core · fake_robots를 저장소에서 읽는다(설치된 것이 있으면 그것이 앞선다)
for p in (REPO / "pc" / "fleet_core", REPO / "sim" / "fake_robots"):
    if str(p) not in sys.path:
        sys.path.append(str(p))
import analyze  # noqa: E402
import board_mover  # noqa: E402
import scenes  # noqa: E402

CRITERIA = REPO / "docs" / "cleaner_static_v2_gz_criteria_2026-12-05.md"
CRITERIA_RERUN = REPO / "docs" / "cleaner_static_v2_gz_rerun_criteria_2026-12-05.md"
CRITERIA_1203 = REPO / "docs" / "cleaner_static_obstacle_criteria_2026-12-03.md"
BASH = shutil.which("bash") or "bash"  # Windows: Git bash(System32의 WSL bash가 아니라)
CLEANING = REPO / "pc" / "fleet_core" / "fleet_core" / "traffic" / "zone" / "cleaning.py"


# ---- cleaning.py의 f-string을 그대로 그린다 ----
class Phrases:
    def __init__(self, text: str):
        self.text = text
        self.tree = ast.parse(text)

    def _code(self, func: str, needle: str):
        fn = [n for n in ast.walk(self.tree) if isinstance(n, ast.FunctionDef) and n.name == func]
        assert len(fn) == 1, f"no function {func} in cleaning.py"
        hits = [n for n in ast.walk(fn[0]) if isinstance(n, ast.JoinedStr)
                and needle in (ast.get_source_segment(self.text, n) or "")]
        assert len(hits) == 1, f"{func}: {len(hits)} f-strings contain {needle!r}"
        return compile(ast.Expression(hits[0]), str(CLEANING), "eval")

    def render(self, func: str, needle: str, /, **ns) -> str:
        return eval(self._code(func, needle), {"__builtins__": __builtins__, **ns})  # noqa: S307

    @staticmethod
    def why(p):
        return f"obstacle at ({p[0]:.2f}, {p[1]:.2f}) for 5 s"

    def skip_rest(self, k, p, cells):
        cut, b = (1.120, 0.638), (1.420, 0.638)
        place = self.render("_clean_skip_rest", "m of the line", s=0.25, span=0.55, cut=cut, b=b)
        return self.render("_clean_skip_rest", "skips the rest", what=f"line {k}", why=self.why(p),
                           place=place, rest=NS(cells=cells))

    def retry_failed_line(self, n, of, p, cells):
        what = self.render("_clean_skip_rest", "(retry of", k=n, retry=NS(what=of))
        place = self.render("_clean_skip_rest", "m of the line", s=0.0, span=0.30, cut=(1.12, 0.638),
                            b=(1.42, 0.638))
        return self.render("_clean_skip_rest", "retry failed (", what=what, why=self.why(p),
                           place=place, rest=NS(cells=cells))

    def edge_first(self, k, p, cells, here=(1.19, 0.086)):
        return self.render("_edge_skip_rest", "retries once when the edge legs", k=k, why=self.why(p),
                           rest=NS(cells=cells), here=here)

    def edge_retry_failed(self, k, p, cells):
        return self.render("_edge_skip_rest", "gives up", k=k, why=self.why(p), rest=NS(cells=cells))

    def retry(self, pairs):
        names = [self.render("_clean_retry_rests", "as line", rest=NS(what=w), n=n) for w, n in pairs]
        return self.render("_clean_retry_rests", "parts", job=NS(lap=1), names=names)

    def lap_done(self, left=None, lost=(), covered=0.9):
        if left is None:
            note = ""
        else:
            names = self.render("_lost_note", "r.what", job=NS(lost=[NS(what=w) for w in lost]))
            if not lost:
                names = ""  # cleaning.py: job.lost가 비면 이름 줄을 붙이지 않는다
            note = self.render("_lost_note", "obstacles left", cells=left, names=names)
        me = NS(_clock=lambda: 120.0, _edge_note=lambda j: "", _lost_note=lambda j: note)
        job = NS(lap=1, lap_since=3.0, done=list(range(12)), segs=list(range(16)), skipped=[], gaps=[],
                 parts=[])
        return self.render("_clean_lap_report", "covered", self=me, job=job, deferred=1,
                           plan=NS(covered=lambda segs: covered), where="at P-1")

    def line_done(self, k, n=1):
        return self.render("_clean_leg_done", "line {leg.line}", leg=NS(line=k),
                           job=NS(done=[0] * n, segs=[0] * 14))

    def edge_done(self, k, n=1):
        return self.render("_clean_leg_done", "edge {leg.line}", leg=NS(line=k),
                           job=NS(edge_done=[0] * n), self=NS(_clean_plan=NS(edges=[0] * 4)))

    def sent(self, kind, k):
        return self.render("_clean_send", "holds", what=f"{kind} {k}",
                           leg=NS(target=f"clean_{kind}_{k}", nodes=("S1",)))

    def edge_deferred(self, k, why):
        return self.render("_edge_defer", "({count}): {why}", k=k, count=1, why=why)


P = Phrases(CLEANING.read_text(encoding="utf-8"))


def test_v2_patterns_match_the_f_strings_in_cleaning_py():
    m = analyze.SKIP_REST.match(P.skip_rest(6, (1.37, 0.64), 52))
    assert m and m.groups() == ("6", "52")
    m = analyze.RETRY_FAILED_LINE.match(P.retry_failed_line(14, "line 6", (1.37, 0.64), 50))
    assert m and m.groups() == ("14", "line 6", "50")
    m = analyze.RETRY_FAILED_EDGE.match(P.edge_retry_failed(1, (1.25, 0.09), 40))
    assert m and m.groups() == ("1", "40")
    assert not analyze.RETRY_FAILED_EDGE.match(P.edge_first(1, (1.25, 0.09), 40))
    assert not analyze.SKIP_REST.match(P.retry_failed_line(14, "line 6", (1.37, 0.64), 50))
    m = analyze.RETRY.match(P.retry([("line 1", 14), ("line 2", 15)]))
    assert m and analyze.RETRY_ITEM.findall(m.group(1)) == [("line 1", "14"), ("line 2", "15")]
    left = P.lap_done(175, ["line 14 (retry of line 6)", "line 15 (retry of line 7)", "edge 1"], 0.867)
    m = analyze.LEFT.search(left)
    assert m and m.group(1) == "175"
    assert analyze.LEFT_ITEM.findall(m.group(2)) == ["line 14 (retry of line 6)",
                                                     "line 15 (retry of line 7)", "edge 1"]
    assert analyze.COVERED.search(left).group(1) == "0.867"
    m = analyze.LEFT.search(P.lap_done(0))
    assert m and m.group(1) == "0" and m.group(2) is None
    assert analyze.LEFT.search(P.lap_done(None)) is None
    assert analyze.WHAT.match(P.line_done(14)).groups() == ("line", "14")
    assert analyze.WHAT.match(P.edge_done(1)).groups() == ("edge", "1")
    assert analyze.WHAT.match(P.sent("line", 14)).groups() == ("line", "14")
    assert analyze.WHAT.match(P.edge_deferred(1, "x")).groups() == ("edge", "1")
    assert analyze.AT.search(P.skip_rest(6, (1.37, 0.64), 52)).groups() == ("1.37", "0.64")


def test_changing_the_wording_in_cleaning_py_breaks_the_patterns():
    text = CLEANING.read_text(encoding="utf-8")
    changed = Phrases(text.replace("cells left, retries once at the end of the lap",
                                   "cells left, will retry at the end of the lap"))
    assert not analyze.SKIP_REST.match(changed.skip_rest(6, (1.37, 0.64), 52))
    changed = Phrases(text.replace("obstacles left {cells} cells uncovered{names}",
                                   "obstacles left {cells} cells{names}"))
    assert analyze.LEFT.search(changed.lap_done(10, ["line 14 (retry of line 6)"])) is None
    with pytest.raises(AssertionError):
        Phrases(text.replace("skips the rest", "leaves the rest")).skip_rest(6, (1.0, 0.5), 3)


# ---- 장면 · 판 이름은 기준 문서와 같다 ----
def test_scenes_match_the_criteria():
    old, new = (CRITERIA_1203.read_text(encoding="utf-8"), CRITERIA.read_text(encoding="utf-8"))
    written = {"line": "(1.413, 0.638)", "wide": "(0.375, 0.488)", "edge": "(1.30, 0.086)",
               "r2": "(1.45, 0.15)"}
    for key, s in scenes.SCENES.items():
        assert written[key] in old, key
        assert s.xy == tuple(float(v) for v in written[key].strip("()").split(", ")), key
    # 12-06 v3 판(조정자 지시. 기준 문서 docs/cleaner_static_v3_gz_criteria_2026-12-06.md는 조정자가 쓴다):
    # V5 한 판만 앞 단계, 순서 V5 -> V3 -> V7 -> V2 -> V1 -> V8b 13판, 여유 V6 한 판
    assert scenes.COUNTS == {"v5": 1, "v8b": 1, "v1": 3, "v2": 2, "v3": 3, "v7": 3, "v6": 1}
    assert scenes.ORDER == ["v5", "v3", "v7", "v2", "v1", "v8b"] and scenes.GATES == ("v5",)
    assert scenes.runs_of(scenes.ORDER) == ["v5_1", "v3_1", "v3_2", "v3_3", "v7_1", "v7_2", "v7_3",
                                            "v2_1", "v2_2", "v1_1", "v1_2", "v1_3", "v8b_1"]
    assert scenes.SPARE == ["v6"] and scenes.runs_of(scenes.SPARE) == ["v6_1"]
    rerun = CRITERIA_RERUN.read_text(encoding="utf-8")
    assert "앞 단계 멈춤은 V5에만" in rerun and "0.02 m" in rerun
    assert f"{analyze.WEDGE_GAP_M} m" in rerun
    assert scenes.board_of("v8b_1").watch == "progress"  # 감지 끔(detect: false), 12-04 G8b와 같은 길
    assert {g: b.edge_every for g, b in scenes.GROUPS.items() if b.edge_every} == {
        "v5": 1, "v8b": 1, "v7": 1}
    assert scenes.MANAGER == {"clean_static_obstacle": "true", "clean_obstacle_skip_rest": "true",
                              "clean_obstacle_wait_s": "5.0", "clean_max_laps": "1"}
    assert f"`nav_overrides:={scenes.NAV_OVERRIDES}`" in new
    assert "progress_mode: match" in new and scenes.PROGRESS_MODE == "match"
    for bad in ("v5_4", "v9_1", "g5_1", "v5_0", "v5"):
        with pytest.raises(KeyError):
            scenes.board_of(bad)


def test_the_scenario_loads():
    pytest.importorskip("fleet_core")
    pytest.importorskip("fake_robots")
    from fake_robots.scenario import load_scenario
    s = load_scenario(HERE / "v7_cleaner_alone.yaml")
    assert list(s.robots) == ["pode3"] and not s.orders


def test_the_mover_plan_and_object_gap():
    lines = board_mover.plan("v2_1")
    assert any("static_box" in x and "(1.413, 0.638)" in x for x in lines)
    assert any("remove it 5.0 s" in x for x in lines)
    assert not any("remove" in x for x in board_mover.plan("v1_1"))
    r2 = scenes.SCENES["r2"]
    assert board_mover.object_gap(r2, 1.45, 0.25) == pytest.approx(0.05)
    out = subprocess.run([sys.executable, str(HERE / "board_mover.py"), "--run", "v8b_1", "--dry-run"],
                         capture_output=True, text=True, check=True, encoding="utf-8").stdout
    assert "cylinder r 0.05" in out and "edge 1" in out and "cleaner_static_watch progress" in out


def test_sim_clock_and_rtf():
    pairs = [(10.0, 0.0), (12.0, 1.8), (14.0, 3.6)]
    assert analyze.SimClock(pairs)(11.0) == pytest.approx(0.9)
    assert analyze.rtf(pairs) == pytest.approx(0.9)


def test_rising_edges_and_still_spans():
    assert analyze.rising([(0, False), (1, True), (2, True), (3, False), (4, True)]) == [1, 4]
    sp = [(t / 10, 0.0 if 10 <= t <= 30 else 0.1) for t in range(50)]
    assert analyze.still_spans(sp) == [(1.0, 3.0)]
    assert math.isclose(analyze.point_object_gap({"shape": "box", "xy": (0, 0)}, (0.14, 0)), 0.10)


# ---- 가짜 판 ----
def _truth_line(t0, t1, x0, x1, y, dt=0.1):
    n = int(round((t1 - t0) / dt))
    return [(t0 + i * dt, x0 + (x1 - x0) * i / n, y, 0.0) for i in range(n + 1)]


def _stop_before(xy, gap, t_stop=110.0, t_end=125.0):
    """동쪽으로 와서 몸 앞면과 물체 서쪽 면 사이 gap에 선다(몸 앞면 = 중심 + 0.04 m)."""
    stop_x = xy[0] - scenes.BOX_HALF - gap - 0.04
    return {"pode3": _truth_line(t_stop - 10, t_stop, stop_x - 0.10, stop_x, xy[1])
            + _truth_line(t_stop + 0.1, t_end, stop_x, stop_x, xy[1])}


def _lap(done, extra=(), left=None, lost=(), laps_end=520.0):
    ev = [(1.0, "CLEAN_LAP_START", "pode3", "lap 1, 14 lines (0 gaps)")]
    for i, k in enumerate(done):
        ev.append((2.0 + i, "CLEAN_LINE_DONE", "pode3", P.line_done(k, i + 1)))
    ev += list(extra)
    ev.append((500.0, "CLEAN_LAP_DONE", "pode3", P.lap_done(left, lost)))
    if laps_end is not None:
        ev.append((laps_end, "CLEAN_LAPS_END", "pode3", "1 laps done, stays at P-1"))
    return sorted(ev)


def _put_after(events, first, then):
    """같은 시각 사건의 기록 차례를 정한다: then(시각, 코드)을 first(시각, 코드) 바로 뒤로 옮긴다.
    _lap은 (시각, 코드) 순으로 정렬하므로, 관제가 낸 차례를 흉내 낼 때 쓴다."""
    ev = list(events)
    item = ev.pop(next(i for i, e in enumerate(ev) if tuple(e[:2]) == then))
    ev.insert(next(i for i, e in enumerate(ev) if tuple(e[:2]) == first) + 1, item)
    return ev


def _mover(xy, t=5.0, removed=None):
    out = [{"t": t, "ev": "place", "ok": True}, {"t": t + 1, "ev": "model", "x": xy[0], "y": xy[1]}]
    if removed is not None:
        out.append({"t": removed, "ev": "remove", "ok": True})
    return out


def _facts(run, truth, events, mover, watch=None, states=None, odom=()):
    pairs = [(t + 50.0, t) for t, *_ in truth.get("pode3", [])]
    return analyze.facts_of(run, truth, list(odom),
                            [(100.0, False, False, False)] if watch is None else watch,
                            [(100.0, "MOVING")] if states is None else states, events, mover, pairs)


def _boxed(run, scene, rest_lines, done, *, gap=0.03, retries=1, sent=True, failed=None,
           left_lost=None, false_alert=False, np_event=False, stuck=False, laps_end=520.0,
           no_rest=False, far_alerts=False, events_off=False, model_dx=0.0, model=True,
           place_t=5.0, sent_at=None, reorder=None):
    """V1 · V3 꼴: 상자가 그대로라 rest_lines가 남긴 부분이 되고 다시 시도도 막힌다.

    sent_at: 첫 다시 시도 줄을 보낸 시각(기본은 다시 시도 사건 1 s 뒤). 관제는 다시 시도 사건과 같은 시각에 보낸다."""
    pytest.importorskip("fleet_core")
    box = scenes.SCENES[scene].xy
    hit = (box[0] + 0.3, box[1] + 0.3) if far_alerts else (box[0] - 0.04, box[1])
    retry_of = [(f"line {k}", analyze.LINES + i) for i, k in enumerate(rest_lines)]
    failed = rest_lines if failed is None else failed
    extra = []
    for i, k in enumerate(rest_lines):
        d = (P.edge_deferred(k, "x").replace("edge", "line") if no_rest
             else P.skip_rest(k, hit, 52))
        extra.append((120.0 + i, "CLEAN_OBSTACLE", "pode3", d))
    for j in range(retries):
        extra.append((300.0 + 50 * j, "CLEAN_OBSTACLE_RETRY", "pode3", P.retry(retry_of)))
    for i, (_, n) in enumerate(retry_of):
        if sent:
            extra.append(((301.0 if sent_at is None else sent_at) + i, "CLEAN_SENT", "pode3", P.sent("line", n)))
    for i, (what, n) in enumerate(retry_of):
        if int(what.split()[1]) in failed:
            extra.append((320.0 + i, "CLEAN_OBSTACLE", "pode3", P.retry_failed_line(n, what, hit, 50)))
    if false_alert:
        extra.append((200.0, "CLEAN_OBSTACLE", "pode3", P.skip_rest(9, (0.30, 0.20), 30)))
    if np_event:
        extra.append((210.0, "CLEAN_NO_PROGRESS", "pode3", "line 9: at (0.30, 0.20)"))
    if stuck:
        extra.append((220.0, "CLEAN_STUCK", "pode3", "line 9"))
    lost = [f"line {n} (retry of {w})" for w, n in retry_of] if left_lost is None else left_lost
    events = _lap(done, extra, left=100, lost=lost, laps_end=laps_end)
    if events_off:
        events = []
    if reorder is not None:
        events = reorder(events)
    mover = (_mover((box[0] + model_dx, box[1]), place_t) if model
             else [{"t": place_t, "ev": "place", "ok": True}])
    return _facts(run, _stop_before(box, gap), events, mover, watch=[(118.0, True, False, False)])


def _v1(**kw):
    line6_done = kw.pop("line6_done", False)
    skip = kw.pop("skip_done", set())
    done = [k for k in range(14) if (k != 6 or line6_done) and k not in skip]
    return _boxed("v1_1", "line", [6], done, **kw)


def _v3(**kw):
    also = kw.pop("also_done", set())
    done = [k for k in range(14) if k not in (1, 2) or k in also]
    return _boxed("v3_1", "wide", [1, 2], done, **kw)


def test_rerun_a_retry_line_sent_at_the_same_instant_as_the_retry_event_counts_as_sent():
    # 12-05 오후 재판 v1_1: CLEAN_OBSTACLE_RETRY와 CLEAN_SENT line 14가 모두 122.5 s였다
    f = _v1(sent_at=300.0)
    assert f["retry_sent"] == [14]
    v = analyze.judge(f)
    assert v["checks"]["line6_retry_sent"] is True and v["verdict"] == "pass", v


def test_rerun_v3_retry_lines_sent_at_the_same_instant_as_the_retry_event_count_as_sent():
    f = _v3(sent_at=300.0)
    assert f["retry_sent"] == [14, 15]
    v = analyze.judge(f)
    assert v["checks"]["line1_retry_sent"] is True and v["checks"]["line2_retry_sent"] is True, v


def test_rerun_a_retry_line_sent_before_the_retry_event_does_not_count():
    f = _v1(sent_at=299.9)
    assert f["retry_sent"] == []
    assert analyze.judge(f)["checks"]["line6_retry_sent"] is False


def test_rerun_a_retry_line_sent_at_the_same_instant_but_recorded_before_the_retry_event_does_not_count():
    # Codex(G6 결과 검토): 같은 시각이면 기록 차례로 앞뒤를 가린다
    f = _v1(sent_at=300.0, reorder=lambda ev: _put_after(ev, (300.0, "CLEAN_SENT"),
                                                         (300.0, "CLEAN_OBSTACLE_RETRY")))
    assert f["retry_sent"] == []
    assert analyze.judge(f)["checks"]["line6_retry_sent"] is False


def _failed(v):
    return {k for k, x in v["checks"].items() if x is False}


def test_a_good_v1_run_passes():
    f = _v1()
    assert analyze.discard(f) == []
    v = analyze.judge(f)
    assert v["verdict"] == "pass", v
    assert f["rests"][0]["line"] == 6 and f["rests"][0]["cells"] == 52
    assert f["retries"] == 1 and f["retry_of"] == {"14": "line 6"} and f["retry_sent"] == [14]
    assert f["retry_failed"][0]["of"] == "line 6" and f["cells_left"] == 100
    assert f["covered"] == 0.9 and f["object_min_gap"] == pytest.approx(0.03, abs=2e-3)


@pytest.mark.parametrize("kw, failed", [
    ({"gap": -0.01}, "contact_0"),
    ({"gap": 0.007}, "object_gap_ge_10mm"),
    ({"false_alert": True}, "false_alerts_0"),
    ({"far_alerts": True}, "object_alerts_ge_1"),
    ({"skip_done": {3}}, "other_lines_done"),
    ({"line6_done": True}, "line6_not_done"),
    ({"no_rest": True}, "line6_rest_alert"),
    ({"retries": 2}, "retries_1"),
    ({"retries": 0}, "retries_1"),
    ({"sent": False}, "line6_retry_sent"),
    ({"failed": []}, "line6_retry_failed"),
    ({"left_lost": ["line 15 (retry of line 7)"]}, "line6_retry_in_left"),
    ({"np_event": True}, "no_progress_0"),
    ({"stuck": True}, "clean_stuck_0"),
    ({"laps_end": 950.0}, "laps_end_in_15_min"),
    ({"laps_end": None}, "laps_end_in_15_min")])
def test_a_bad_v1_run_fails_the_right_check(kw, failed):
    v = analyze.judge(_v1(**kw))
    assert v["verdict"] == "fail" and failed in _failed(v), v


def test_line7_may_be_left_in_v1():
    v = analyze.judge(_v1(skip_done={7}))
    assert v["verdict"] == "pass", v


def test_a_v1_run_without_fleet_events_is_undetermined():
    f = _v1(events_off=True)
    assert f["events_missing"]
    v = analyze.judge(f)
    assert v["verdict"] == "undetermined" and v["checks"]["retries_1"] is None
    assert v["checks"]["contact_0"] is True  # 참 자세로 세는 항목은 그대로 판정한다


def test_a_v1_run_whose_lap_note_has_no_left_cells_is_undetermined():
    f = _v1()
    f["left_names"] = None  # 바퀴 끝 덧붙임 없음(관제 v2가 꺼져 있었음)
    v = analyze.judge(f)
    assert v["checks"]["line6_retry_in_left"] is None and v["verdict"] == "undetermined"


def test_a_good_v3_run_passes():
    f = _v3()
    v = analyze.judge(f)
    assert v["verdict"] == "pass", v
    assert f["retry_of"] == {"14": "line 1", "15": "line 2"}


@pytest.mark.parametrize("kw, failed", [
    ({"also_done": {2}}, "line2_not_done"),
    ({"failed": [2]}, "line1_retry_failed"),
    ({"left_lost": ["line 14 (retry of line 1)"]}, "line2_retry_in_left"),
    ({"sent": False}, "line1_retry_sent"),
    ({"retries": 2}, "retries_1"),
    ({"gap": -0.01}, "contact_0")])
def test_a_bad_v3_run_fails_the_right_check(kw, failed):
    v = analyze.judge(_v3(**kw))
    assert v["verdict"] == "fail" and failed in _failed(v), v


def _v2(*, retry_done=True, failed=False, left=0, rest=True, note=True, line6_done=False,
        retry_done_at=330.0, reorder=None):
    pytest.importorskip("fleet_core")
    box = scenes.SCENES["line"].xy
    hit = (box[0] - 0.04, box[1])
    done = [k for k in range(14) if k != 6 or line6_done]
    extra = [(301.0, "CLEAN_SENT", "pode3", P.sent("line", 14))]
    if retry_done:
        # 다시 시도 줄은 다시 시도 사건(300 s)과 보냄(301 s) 뒤에 끝낸다
        extra.append((retry_done_at, "CLEAN_LINE_DONE", "pode3", P.line_done(14, 14)))
    if rest:
        extra += [(120.0, "CLEAN_OBSTACLE", "pode3", P.skip_rest(6, hit, 52)),
                  (300.0, "CLEAN_OBSTACLE_RETRY", "pode3", P.retry([("line 6", 14)]))]
    else:
        extra.append((120.0, "CLEAN_OBSTACLE", "pode3", P.edge_deferred(6, "x").replace("edge", "line")
                      + f" at ({hit[0]:.2f}, {hit[1]:.2f})"))
    if failed:
        extra.append((320.0, "CLEAN_OBSTACLE", "pode3", P.retry_failed_line(14, "line 6", hit, 50)))
    events = _lap(done, extra, left=left if note else None,
                  lost=["line 14 (retry of line 6)"] if left else ())
    if reorder is not None:
        events = reorder(events)
    return _facts("v2_1", _stop_before(box, 0.03), events, _mover(box, removed=126.0))


def test_rerun_a_retry_line_done_at_the_retry_event_instant_before_it_was_sent_does_not_count():
    # Codex(G6 결과 검토): 다시 시도 사건 300 s, 보냄 301 s, 끝냄 300 s(사건 뒤 차례)는 끝낸 것으로 세지 않는다
    f = _v2(retry_done_at=300.0, reorder=lambda ev: _put_after(ev, (300.0, "CLEAN_OBSTACLE_RETRY"),
                                                               (300.0, "CLEAN_LINE_DONE")))
    assert f["retry_done_after"] == []
    assert analyze.judge(f)["verdict"] == "fail"


def test_rerun_a_retry_line_done_at_the_retry_event_instant_in_sorted_order_does_not_count():
    f = _v2(retry_done_at=300.0)
    assert f["retry_done_after"] == []
    assert analyze.judge(f)["verdict"] == "fail"


def test_a_good_v2_run_passes():
    f = _v2()
    v = analyze.judge(f)
    assert v["verdict"] == "pass", v
    assert f["object"]["removed"] == 126.0 and f["retry_lines_done"] == [14]
    assert 14 not in f["lines_done"]  # 다시 시도 줄은 끝낸 줄과 따로 센다


@pytest.mark.parametrize("kw, failed", [
    ({"failed": True}, "retry_failed_0"),
    ({"left": 30}, "cells_left_0"),
    ({"retry_done": False}, "lines_done_or_retried"),
    ({"rest": False}, "line6_rest_alert")])
def test_a_bad_v2_run_fails_the_right_check(kw, failed):
    v = analyze.judge(_v2(**kw))
    assert v["verdict"] == "fail" and failed in _failed(v), v


def test_a_v2_retry_line_done_before_the_retry_event_does_not_count():
    # 검토 6: 다시 시도 줄의 끝냄은 다시 시도 사건 뒤여야 한다
    v = analyze.judge(_v2(retry_done_at=250.0))
    assert v["verdict"] == "fail" and "lines_done_or_retried" in _failed(v), v


def test_a_v2_run_without_the_left_note_is_undetermined():
    v = analyze.judge(_v2(note=False))
    assert v["checks"]["cells_left_0"] is None and v["verdict"] == "undetermined"


def _v5(watch=True, states=True, suspect=False, laps_end=520.0, edges=range(4), np_flag=False):
    pytest.importorskip("fleet_core")
    truth = {"pode3": _truth_line(100, 110, 1.20, 1.40, 0.638)}
    ev = _lap(range(14), [(400.0 + k, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(k, k + 1))
                          for k in edges], left=0, laps_end=laps_end)
    w = [(100.0, False, False, False)]
    if suspect:
        w += [(150.0, False, True, False), (151.0, False, False, False)]
    if np_flag:
        w += [(160.0, False, True, True)]
    return _facts("v5_1", truth, ev, [], watch=w if watch else [],
                  states=[(100.0, "MOVING")] if states else [])


def test_a_good_v5_run_passes():
    f = _v5()
    assert analyze.judge(f)["verdict"] == "pass"
    assert f["suspect_first"] is None


@pytest.mark.parametrize("kw, failed", [({"suspect": True}, "suspects_0"),
                                        ({"np_flag": True}, "no_progress_0"),
                                        ({"edges": (0, 1, 3)}, "edges_4_of_4"),
                                        ({"laps_end": 901.0}, "laps_end_in_15_min")])
def test_a_bad_v5_run_fails_the_right_check(kw, failed):
    f = _v5(**kw)
    v = analyze.judge(f)
    assert v["verdict"] == "fail" and failed in _failed(v), v
    if kw.get("suspect"):
        assert f["suspect_first"] == 150.0  # 의심 시각(적기만)


@pytest.mark.parametrize("kw, unknown", [
    ({"watch": False}, {"detections_0", "suspects_0", "no_progress_0"}),
    ({"states": False}, {"blocked_reports_0"})])
def test_missing_watch_or_state_samples_are_undetermined(kw, unknown):
    v = analyze.judge(_v5(**kw))
    assert {k for k, x in v["checks"].items() if x is None} == unknown
    assert v["verdict"] == "undetermined"


def _v7(*, resends=1, resend_early=False, failed_cells=38, deferred=True, gap=0.03, back_at=122.0,
        failed_at=165.0, extra=(), reorder=None):
    pytest.importorskip("fleet_core")
    box = scenes.SCENES["edge"].xy
    hit = (box[0] - 0.04, box[1])
    ev = [(100.0, "CLEAN_SENT", "pode3", P.sent("edge", 0)),
          (105.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(0, 1)),
          (106.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)),
          (121.0, "CLEAN_OBSTACLE", "pode3", P.edge_first(1, hit, 40)),
          (130.0, "CLEAN_SENT", "pode3", P.sent("edge", 2)),
          (140.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(2, 2)),
          (141.0, "CLEAN_SENT", "pode3", P.sent("edge", 3)),
          (150.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(3, 3)), *extra]
    if deferred:
        ev.append((121.1, "CLEAN_LINE_DEFERRED", "pode3", P.edge_deferred(1, P.why(hit))))
    if back_at is not None:
        ev.append((back_at, "CLEAN_EDGE_BACK", "pode3", "backs off the edge to (1.088, 0.138)"))
    for j in range(resends):
        ev.append(((135.0 if resend_early else 151.0) + 20 * j, "CLEAN_SENT", "pode3",
                   P.sent("edge", 1)))
    if failed_cells is not None:
        ev.append((failed_at, "CLEAN_OBSTACLE", "pode3", P.edge_retry_failed(1, hit, failed_cells)))
    events = _lap(range(14), ev, left=failed_cells or 0, lost=["edge 1"])
    if reorder is not None:
        events = reorder(events)
    return _facts("v7_1", _stop_before(box, gap, t_stop=120.0, t_end=126.0), events,
                  _mover(box, 90.0))


def test_rerun_an_edge_back_at_the_same_instant_right_after_the_deferral_counts():
    # 재판 v7_1: CLEAN_LINE_DEFERRED edge 1과 CLEAN_EDGE_BACK이 모두 134.804 s(미룸 뒤 차례)였다
    f = _v7(back_at=121.1, reorder=lambda ev: _put_after(ev, (121.1, "CLEAN_LINE_DEFERRED"),
                                                         (121.1, "CLEAN_EDGE_BACK")))
    assert f["edge_back_after_defer"] == 1
    assert analyze.judge(f)["verdict"] == "pass", analyze.judge(f)


def test_rerun_an_edge_back_at_the_same_instant_recorded_before_the_deferral_does_not_count():
    f = _v7(back_at=121.1)  # 정렬하면 CLEAN_EDGE_BACK이 CLEAN_LINE_DEFERRED 앞
    assert f["edge_back_after_defer"] == 0


def test_a_good_v7_run_passes():
    f = _v7()
    v = analyze.judge(f)
    assert v["verdict"] == "pass", v
    assert f["edge1_resends"] == 1 and f["retry_failed"][0]["of"] == "edge 1"
    assert f["left_names"] == ["edge 1"]


@pytest.mark.parametrize("kw, failed", [
    ({"resends": 0, "failed_cells": None}, "edge1_resent_once_after_queue"),
    ({"failed_cells": 0}, "edge1_retry_failed_cells_gt_0"),
    ({"failed_cells": None}, "edge1_retry_failed"),
    ({"deferred": False}, "edge1_deferred"),
    ({"gap": 0.50}, "stopped_before_object"),
    ({"back_at": None}, "backed_off_if_on_edge"),
    # 검토 8: edge 1을 미루기 전의 후진은 세지 않는다
    ({"back_at": 115.0}, "backed_off_if_on_edge"),
    # 검토 7: retry failed는 다시 보낸 뒤여야 한다
    ({"failed_at": 145.0}, "edge1_retry_failed_after_resend")])
def test_a_bad_v7_run_fails_the_right_check(kw, failed):
    v = analyze.judge(_v7(**kw))
    assert v["verdict"] == "fail" and failed in _failed(v), v


def test_v7_two_refills_of_edge1_fail():
    # 다른 까닭(경로 불가)으로 한 번 더 미뤄져 큐가 빈 뒤 또 보냄: 다시 보냄 2번
    v = analyze.judge(_v7(failed_at=185.0, extra=[
        (160.0, "CLEAN_LINE_DEFERRED", "pode3",
         P.edge_deferred(1, "the joined edge path does not pass the sweep")),
        (161.0, "CLEAN_SENT", "pode3", P.sent("edge", 1))]))
    assert v["checks"]["edge1_resent_once_after_queue"] is False, v


def test_v7_a_resend_while_other_legs_are_queued_is_undetermined():
    # 검토 7: 큐에 다른 다리가 남은 채 edge 1을 다시 보냄은 사건으로 설명되지 않는다
    v = analyze.judge(_v7(resend_early=True))
    assert v["checks"]["edge1_resent_once_after_queue"] is None, v
    assert v["verdict"] == "undetermined"


def test_v7_every_leg_of_a_refilled_batch_counts_as_sent_after_the_queue_emptied():
    # 2회차 검토 3: edge 0 · 1이 함께 기다리다 빈 큐에 다시 들어가면, 0을 끝낸 뒤 보내는 1도 다시 보냄이다
    box = scenes.SCENES["edge"].xy
    hit = (box[0] - 0.04, box[1])
    ev = [(100.0, "CLEAN_SENT", "pode3", P.sent("edge", 0)),
          (101.0, "CLEAN_LINE_DEFERRED", "pode3", P.edge_deferred(0, "path")),
          (102.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)),
          (121.0, "CLEAN_OBSTACLE", "pode3", P.edge_first(1, hit, 40)),
          (121.1, "CLEAN_LINE_DEFERRED", "pode3", P.edge_deferred(1, P.why(hit))),
          (122.0, "CLEAN_EDGE_BACK", "pode3", "backs off the edge to (1.088, 0.138)"),
          (130.0, "CLEAN_SENT", "pode3", P.sent("edge", 2)),
          (140.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(2, 1)),
          (141.0, "CLEAN_SENT", "pode3", P.sent("edge", 3)),
          (150.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(3, 2)),
          (151.0, "CLEAN_SENT", "pode3", P.sent("edge", 0)),  # 빈 큐에 [0, 1]을 다시 넣음
          (160.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(0, 3)),
          (161.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)),  # 같은 묶음의 둘째
          (175.0, "CLEAN_OBSTACLE", "pode3", P.edge_retry_failed(1, hit, 38))]
    f = _facts("v7_1", _stop_before(box, 0.03, t_stop=120.0, t_end=126.0),
               _lap(range(14), ev, left=38, lost=["edge 1"]), _mover(box, 90.0))
    assert f["edge1_resends"] == 1 and f["edge1_resend_after_queue"] is True
    assert analyze.judge(f)["verdict"] == "pass", analyze.judge(f)


def test_v7_stopping_before_the_box_uses_the_recorded_model_pose():
    # 2회차 검토 6: 놓을 점이 아니라 모델 자세로. 모델이 0.30 m 동쪽이면 틈 0.33 m(감지 앞 거리 0.30 m 밖)에서 선 것이다
    f = _v7()
    assert f["stopped_before_object"] is True
    box = scenes.SCENES["edge"].xy
    ev = [e for e in _lap(range(14))]
    g = _facts("v7_1", _stop_before(box, 0.03, t_stop=120.0, t_end=126.0), ev,
               _mover((box[0] + 0.30, box[1]), 90.0))
    assert g["stopped_before_object"] is False
    h = _facts("v7_1", _stop_before(box, 0.03, t_stop=120.0, t_end=126.0), ev,
               [{"t": 90.0, "ev": "place", "ok": True}])
    assert h["stopped_before_object"] is None


def test_the_object_gap_is_compared_before_rounding():
    # 2회차 검토 7: 9.96 mm는 반올림하면 10.0 mm지만 불합격이다
    front = max(px for px, _ in analyze.footprint())
    f = _v1(gap=0.00996 - 0.04 + front)
    assert f["object_min_gap"] == pytest.approx(0.00996, abs=1e-6)
    v = analyze.judge(f)
    assert v["checks"]["object_gap_ge_10mm"] is False
    f["object_min_gap"] = 0.010
    assert analyze.judge(f)["checks"]["object_gap_ge_10mm"] is True


def test_v7_a_requeued_leg_sent_again_is_not_a_second_resend():
    # 비키기(CLEAN_YIELD)로 거둔 다리는 큐 맨 앞에 다시 들어가 같은 다리로 다시 보내진다
    v = analyze.judge(_v7(failed_at=175.0, extra=[
        (155.0, "CLEAN_YIELD", "pode3", "backs off the edge to (1.088, 0.138) for pode1: x"),
        (156.0, "CLEAN_SENT", "pode3", "yield to tuck, holds []"),
        (160.0, "CLEAN_SENT", "pode3", P.sent("edge", 1))]))
    assert v["verdict"] == "pass", v


def _v8b(no_progress_at=None, sent_after=False, edge_done=False, cyl_err=0.0, dip=False,
         still_end=240.0, odom=None, extra=()):
    pytest.importorskip("fleet_core")
    cyl = scenes.SCENES["r2"].xy
    stand = (1.38, 0.083)
    truth = {"pode3": _truth_line(200, 210, 1.20, stand[0], stand[1])
             + _truth_line(210.1, still_end, stand[0], stand[0], stand[1])}
    if still_end < 240.0:  # 정지 뒤 다시 움직임
        truth["pode3"] += _truth_line(still_end + 0.1, 240, stand[0], stand[0] - 1.0, stand[1])
    odom = [(200 + 0.1 * i, 0.12) for i in range(400)] if odom is None else odom
    if dip:
        # 정지 구간의 첫 1 s 창(210.1~211.1 s) 안 표본 하나만 문턱 밑: 평균은 문턱 위
        odom = [(t, 0.0 if abs(t - 210.5) < 1e-6 else v) for t, v in odom]
    watch = [(200.0, False, False, False)]
    ev = [(150.0, "CLEAN_SENT", "pode3", P.sent("edge", 1))]
    if no_progress_at is not None:
        watch += [(no_progress_at - 1.0, False, True, False), (no_progress_at, False, True, True)]
        ev.append((no_progress_at + 0.2, "CLEAN_NO_PROGRESS", "pode3", "edge 1: at (1.38, 0.08)"))
        if sent_after:
            ev.append((no_progress_at + 5, "CLEAN_SENT", "pode3", P.sent("edge", 2)))
    if edge_done:
        ev.append((260.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(1, 2)))
    ev += list(extra)
    mover = _mover((cyl[0] + cyl_err, cyl[1]), 190)
    pairs = [(t, t) for t, *_ in truth["pode3"]]
    return analyze.facts_of("v8b_1", truth, odom, sorted(watch), [(200.0, "MOVING")],
                            _lap(range(14), ev, left=0), mover, pairs)


def test_rerun_a_send_at_the_same_instant_right_after_no_progress_counts():
    # Codex(G6 결과 검토): 진행 없음과 같은 시각이라도 그 뒤 차례로 보낸 명령은 센다
    t = 211.5 + 0.2  # _v8b가 CLEAN_NO_PROGRESS를 내는 시각
    f = _v8b(no_progress_at=211.5, extra=[(t, "CLEAN_SENT", "pode3", P.sent("edge", 2))])
    assert f["sent_after_no_progress"] == 1
    assert analyze.judge(f)["checks"]["no_sent_after_no_progress"] is False


def test_rerun_a_send_at_the_same_instant_recorded_before_no_progress_does_not_count():
    t = 211.5 + 0.2
    events = _put_after(_lap(range(14), [(150.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)),
                                         (t, "CLEAN_NO_PROGRESS", "pode3", "edge 1: at (1.38, 0.08)"),
                                         (t, "CLEAN_SENT", "pode3", P.sent("edge", 2))], left=0),
                        (t, "CLEAN_SENT"), (t, "CLEAN_NO_PROGRESS"))
    assert [c for tt, c, *_ in events if tt == t] == ["CLEAN_SENT", "CLEAN_NO_PROGRESS"]
    assert analyze.count_after(events, "CLEAN_NO_PROGRESS", "CLEAN_SENT") == 0


def test_v8b_catches_the_wedge_in_time():
    f = _v8b(no_progress_at=214.0)
    assert f["stuck_onset"] == pytest.approx(210.1, abs=0.15)
    assert f["suspect_after_onset"] == pytest.approx(213.0 - f["stuck_onset"])
    assert analyze.discard(f) == []
    assert analyze.judge(f)["verdict"] == "pass", analyze.judge(f)


@pytest.mark.parametrize("kw, failed", [({"no_progress_at": 217.0}, "no_progress_within_5s"),
                                        ({"no_progress_at": 214.0, "sent_after": True},
                                         "no_sent_after_no_progress"),
                                        ({"no_progress_at": 214.0, "edge_done": True},
                                         "edge1_not_done"),
                                        ({}, "clean_no_progress_1")])
def test_v8b_failures(kw, failed):
    v = analyze.judge(_v8b(**kw))
    assert v["verdict"] == "fail" and failed in _failed(v), v


def test_v8b_reads_the_robot_stuck_alert_without_a_static_watch_flag():
    # 12-07 사용자 지시(G9 재판): 로봇이 NO_PROGRESS로 goal을 끝내 관제가 낸 CLEAN_NO_PROGRESS도 끼임 알림으로 읽는다
    # (12-07 새벽 v8b_1: 끼임 0.444 s 뒤 CLEAN_NO_PROGRESS, static_watch no_progress 참 표본 없음)
    f = _v8b(extra=[(210.1 + 0.444, "CLEAN_NO_PROGRESS", "pode3", "edge 1: at (1.38, 0.08)")])
    assert f["no_progress_after_onset"] is None
    assert f["clean_no_progress_after_onset"] == pytest.approx(0.444, abs=0.15)
    assert f["stuck_alert_after_onset"] == f["clean_no_progress_after_onset"]
    v = analyze.judge(f)
    assert v["checks"]["no_progress_within_5s"] is True and v["verdict"] == "pass", v


@pytest.mark.parametrize("at", [205.0, 216.0])
def test_v8b_a_robot_stuck_alert_before_the_wedge_or_late_does_not_count(at):
    f = _v8b(extra=[(at, "CLEAN_NO_PROGRESS", "pode3", "edge 1: at (1.38, 0.08)")])
    assert analyze.judge(f)["checks"]["no_progress_within_5s"] is False


def test_v8b_the_earlier_of_the_two_alerts_counts():
    # static_watch no_progress(214.0)보다 CLEAN_NO_PROGRESS(211.0)가 이르면 그 시각
    f = _v8b(no_progress_at=214.0, extra=[(211.0, "CLEAN_NO_PROGRESS", "pode3", "edge 1: x")])
    assert f["stuck_alert_after_onset"] == pytest.approx(211.0 - f["stuck_onset"])


def test_v8b_without_a_wedge_is_rerun():
    f = _v8b(no_progress_at=214.0)
    f["stuck_onset"] = None
    assert any("wedge" in w for w in analyze.discard(f))


def test_slow_runs_and_off_or_missing_object_poses_are_discarded():
    f = _v1()
    f["rtf"] = 0.85
    assert analyze.discard(f)
    f = _v1()
    f["object"]["model_seen"] = False
    assert analyze.discard(f)
    # 원기둥도 놓을 점에서 0.01 m 넘게 다르면 버린다(기준 1.2절)
    assert any("pose" in w for w in analyze.discard(_v8b(no_progress_at=214.0, cyl_err=0.02)))
    assert analyze.discard(_v8b(no_progress_at=214.0, cyl_err=0.005)) == []


def _v6(robots=("pode1", "pode2", "pode3"), extra=()):
    pytest.importorskip("fleet_core")
    tracks = {"pode1": (0.12, 0.20), "pode2": (0.38, 0.20), "pode3": (1.20, 0.638)}
    truth = {r: _truth_line(100, 110, x, x + 0.2, y) for r, (x, y) in tracks.items() if r in robots}
    ev = [(120.0 + i, "ORDER_SHIPPED", "pode1", f"order {i}") for i in range(8)]
    ev += [(5.0, "CLEAN_LAP_START", "pode3", "lap 1, 14 lines (0 gaps)"), *extra]
    pairs = [(t, t) for t, *_ in truth.get("pode3", [])]
    return analyze.facts_of("v6_1", truth, [], [(100.0, False, False, False)],
                            [(100.0, "MOVING")], sorted(ev), [], pairs)


def test_a_v6_run_with_every_robot_recorded_passes():
    assert analyze.judge(_v6())["verdict"] == "pass"


def test_a_missing_transport_truth_is_undetermined_not_a_pass():
    f = _v6(robots=("pode1", "pode3"))
    assert f["contact"]["pode2"] is None and f["truth_missing"] == ["pode2"]
    v = analyze.judge(f)
    assert v["checks"]["contact_0"] is None and v["verdict"] == "undetermined"


def test_a_failed_check_wins_over_a_missing_record():
    f = _v6(robots=("pode1", "pode3"))
    f["shipped"] = 7
    assert analyze.judge(f)["verdict"] == "fail"


def test_an_alert_far_from_transports_fails_v6():
    v = analyze.judge(_v6(extra=[(105.0, "CLEAN_OBSTACLE", "pode3",
                                  P.skip_rest(3, (1.80, 0.90), 20))]))
    assert v["verdict"] == "fail" and "false_alerts_far_from_transports_0" in _failed(v)


# ---- run_boards.sh: 순서대로 돌리고, 앞 단계(V5 · V8b)가 합격이 아니면 다음 묶음을 띄우지 않는다 ----
def _posix(p):
    return Path(p).as_posix()


def _boards(tmp_path, runs, check_rc="", gate_rc="", judge_rc=0, paramstop="", pre=None, discards=()):
    """run_boards.sh의 판 돌리기 · 판정만 대역 one · analyze로 돌린다(Gazebo 없이).
    check_rc · gate_rc: '판=끝 코드' 목록(--check, 판 하나 판정).
    pre: 앞서 돈 판 폴더 {이름: gate.rc 값(None이면 파일 없음)}, discards: 앞서 버린 판 폴더 이름."""
    for name, grc in (pre or {}).items():
        (tmp_path / name).mkdir()
        if isinstance(grc, str) and grc.startswith("P"):  # "P0": PARAMSTOP 표식 + gate.rc 0
            (tmp_path / name / "PARAMSTOP").touch()
            grc = grc[1:] or None
        if grc is not None:
            (tmp_path / name / "gate.rc").write_text(f"{grc}\n")
    for name in discards:
        (tmp_path / name).mkdir()
    script = f"""
PY="{_posix(sys.executable)}"; RUN_BOARDS_LIB=1; source "{_posix(HERE / 'run_boards.sh')}"
R="{_posix(tmp_path)}"
one() {{ mkdir -p "$R/$1"; echo "$1" >> "$R/ran.txt"
  for x in {paramstop}; do [ "$x" = "$1" ] && touch "$R/$1/PARAMSTOP"; done; return 0; }}
lookup() {{ for kv in $2; do [ "${{kv%%=*}}" = "$1" ] && return "${{kv#*=}}"; done; return 0; }}
analyze() {{
  if [ "$1" = --check ]; then n=$(basename "$2"); echo "{{\\"run\\": \\"$n\\"}}"; lookup "$n" "{check_rc}"; return; fi
  case " $* " in *" --json "*) echo "$*" > "$R/judged.txt"; return {judge_rc} ;; esac
  n=$(basename "$1"); echo "$n" >> "$R/gated.txt"; lookup "$n" "{gate_rc}"
}}
boards {' '.join(runs)}
echo "rc=$?"
"""
    run = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=120)
    read = (lambda name: (tmp_path / name).read_text().split() if (tmp_path / name).exists() else [])
    judged = (tmp_path / "judged.txt").read_text() if (tmp_path / "judged.txt").exists() else None
    rc = int(run.stdout.strip().rsplit("rc=", 1)[-1]) if "rc=" in run.stdout else None
    return run, rc, read("ran.txt"), read("gated.txt"), judged


ALL = scenes.runs_of(scenes.ORDER)
GATES_PASSED = {n: 0 for n in scenes.runs_of(scenes.GATES)}  # 앞서 돈 V5 · V8b 판이 모두 합격


def test_boards_run_every_board_in_order_and_judge_at_the_end(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ALL)
    assert ran == ALL and len(ran) == 13, run.stdout + run.stderr
    # 앞 단계 판은 돈 자리에서 판정하고, 묶음이 바뀔 때마다 원자료에서 다시 판정한다
    assert gated[:2] == ["v5_1", "v5_1"]
    assert set(gated) == set(scenes.runs_of(scenes.GATES))
    assert rc == 0 and judged is not None and "--json" in judged
    assert all(f"{_posix(tmp_path)}/{n}" in judged for n in ALL)


@pytest.mark.parametrize("bad, last", [("v5_1", "v5_1")])
def test_boards_stop_after_a_gate_group_with_a_failed_or_undetermined_run(tmp_path, bad, last):
    run, rc, ran, gated, judged = _boards(tmp_path, ALL, gate_rc=f"{bad}=4")
    assert ran == ALL[:ALL.index(last) + 1], run.stdout + run.stderr  # 그 묶음은 마치고 다음 묶음은 안 띄움
    assert rc == 5 and "stage stop" in run.stdout
    assert judged is not None and f"{_posix(tmp_path)}/{bad}" in judged


def test_boards_stop_when_a_gate_run_is_discarded_three_times(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ALL[:7], check_rc="v5_1=3")
    assert ran == ["v5_1", "v5_1", "v5_1"], run.stdout + run.stderr
    assert rc == 5 and "no run (three discards)" in run.stdout


def test_boards_go_on_after_a_failed_box_run(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ALL, judge_rc=4)
    assert ran == ALL and rc == 4


def test_boards_rerun_a_discarded_run(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_1", "v1_2"], check_rc="v1_1=3",
                                          pre=GATES_PASSED)
    assert ran == ["v1_1", "v1_1", "v1_1", "v1_2"], run.stdout + run.stderr
    assert rc == 3


def test_boards_stop_on_an_analysis_error_and_still_judge_what_ran(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_1", "v1_2", "v1_3"], check_rc="v1_2=1",
                                          pre=GATES_PASSED)
    assert ran == ["v1_1", "v1_2"] and rc == 1, run.stdout + run.stderr
    assert "analyze --check failed" in run.stdout
    assert judged is not None and f"{_posix(tmp_path)}/v1_1" in judged


def test_boards_stop_when_the_stall_settings_are_not_in_effect(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v5_1", "v3_1"], paramstop="v5_1")
    assert ran == ["v5_1"] and rc == 1 and "nav params" in run.stdout, run.stdout + run.stderr


def test_params_copy_sets_the_manager_values(tmp_path):
    out = tmp_path / "p.yaml"
    script = (f'PY="{_posix(sys.executable)}"; RUN_BOARDS_LIB=1; source "{_posix(HERE / "run_boards.sh")}"; '
              f'write_params "{_posix(out)}" 1; echo "rc=$?"')
    run = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60)
    assert "rc=0" in run.stdout, run.stdout + run.stderr
    got = {line.split(":")[0]: line.split(":")[1].split("#")[0].strip()
           for line in out.read_text(encoding="utf-8").splitlines()
           if line.startswith(("clean_static_obstacle:", "clean_obstacle_skip_rest:",
                               "clean_obstacle_wait_s:", "clean_max_laps:", "clean_edge_every:"))}
    assert got == {"clean_static_obstacle": "true", "clean_obstacle_skip_rest": "true",
                   "clean_obstacle_wait_s": "5.0", "clean_max_laps": "1", "clean_edge_every": "1"}
    import yaml
    data = yaml.safe_load(out.read_text(encoding="utf-8"))
    assert data["clean_obstacle_wait_s"] == 5.0 and data["clean_obstacle_skip_rest"] is True


def test_the_script_refuses_to_start_without_the_stall_file_or_with_a_bad_name(tmp_path):
    # 저장소 뿌리가 tmp_path인 사본: sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml이 없다
    copy = tmp_path / "results" / "d" / "x" / "scripts"
    shutil.copytree(HERE, copy, ignore=shutil.ignore_patterns("__pycache__"))
    env_py = f'PY="{_posix(sys.executable)}" RUNS_DIR="{_posix(tmp_path / "runs")}"'
    run = subprocess.run([BASH, "-c", f'{env_py} bash "{_posix(copy / "run_boards.sh")}" v5_1'],
                         capture_output=True, text=True, timeout=60)
    assert run.returncode == 2 and "no nav_overrides file" in run.stdout, run.stdout + run.stderr
    run = subprocess.run([BASH, "-c", f'{env_py} bash "{_posix(copy / "run_boards.sh")}" v5_2'],
                         capture_output=True, text=True, timeout=60)
    assert run.returncode == 2 and "bad run name" in run.stdout


# ---- 1회차 검토 고침(3 · 4 · 5) ----
def test_v8b_wedge_needs_every_odom_sample_above_the_threshold():
    # 1회차 검토 3: 그 1 s 내내 odom 0.03 m/s 이상(평균이 아니다). 2회차 검토 4: 정지 구간 안 어느 1 s
    # 창이든 되므로, 문턱 밑 표본(210.5 s)을 넘긴 첫 창(210.6 s)이 끼임 시작이다
    # 재판 기준 2절 2번: 창 시작 후보를 0.01 s 격자로 넓혀, 문턱 밑 표본(210.5 s) 바로 뒤 격자 점이 시작
    f = _v8b(no_progress_at=214.0, dip=True)
    assert f["stuck_onset_odom"] == pytest.approx(210.51, abs=1e-6)


def test_v8b_wedge_is_found_in_any_one_second_window_of_the_still_span():
    # 2회차 검토 4: 정지 첫 2 s는 odom이 0(바퀴도 섬), 그 뒤 헛돎이면 헛돎 시작이 끼임 시작.
    # 재판 기준 2절 2번(0.01 s 격자): 마지막 0 표본(212.0 s) 바로 뒤 격자 점 212.01 s가 시작
    odom = [(200 + 0.1 * i, 0.0 if 210.0 <= 200 + 0.1 * i < 212.05 else 0.12) for i in range(400)]
    f = _v8b(no_progress_at=216.0, odom=odom)
    assert f["stuck_onset_odom"] == pytest.approx(212.01, abs=1e-6)


def test_v8b_wedge_needs_dense_odom_samples():
    # 2회차 검토 5: 표본 간격 0.25 s 넘음(0.5 s마다)이면 그 창은 쓰지 않는다
    sparse = [(200 + 0.5 * i, 0.12) for i in range(80)]
    assert _v8b(no_progress_at=214.0, odom=sparse)["stuck_onset_odom"] is None
    # 한 표본만 있는 창도 쓰지 않는다
    one = [(t, v) for t, v in [(200 + 0.1 * i, 0.12) for i in range(400)] if t < 210.0] + [(210.5, 0.12)]
    assert _v8b(no_progress_at=214.0, odom=one)["stuck_onset_odom"] is None


def test_v8b_wedge_window_with_a_gap_in_odom_is_not_used():
    # 정지 210.1~211.4 s: 창 시작은 210.1~210.4 s. odom이 210.5~210.8 s 사이 비면(0.3 s) 어느 창도 못 쓴다
    odom = [(200 + 0.1 * i, 0.12) for i in range(400) if not 210.45 < 200 + 0.1 * i < 210.85]
    f = _v8b(no_progress_at=214.0, odom=odom, still_end=211.4)
    assert f["stuck_onset_odom"] is None
    dense = [(200 + 0.1 * i, 0.12) for i in range(400)]
    assert _v8b(no_progress_at=214.0, odom=dense, still_end=211.4)["stuck_onset_odom"] == pytest.approx(
        210.1, abs=1e-6)


def test_object_gap_uses_the_recorded_model_pose():
    # 검토 4: 상자 몸 틈은 Gazebo가 알린 모델 자세로 잰다(놓을 점이 아니라)
    f = _v1(model_dx=0.008)
    assert f["object_min_gap"] == pytest.approx(0.038, abs=2e-3)


def test_without_a_model_pose_contact_and_gap_are_undetermined():
    f = _v1(model=False)
    assert f["object_min_gap"] is None and f["contact"]["pode3"] is None
    v = analyze.judge(f)
    assert v["checks"]["contact_0"] is None and v["checks"]["object_gap_ge_10mm"] is None


def test_the_pose_error_is_compared_before_rounding():
    f = _v8b(no_progress_at=214.0, cyl_err=0.0100004)
    assert any("pose" in w for w in analyze.discard(f))


def test_no_truth_while_the_object_stands_is_undetermined_not_a_failure():
    # 검토 5: 물체가 놓인 동안 참 자세가 없으면 최소 틈을 모른다
    f = _v1(place_t=200.0)
    assert f["object_min_gap"] is None
    assert analyze.judge(f)["checks"]["object_gap_ge_10mm"] is None


# ---- 1회차 검토 고침(1 · 2): 앞 단계와 다시 돌기 횟수는 판 폴더 전체에서 본다 ----
def test_a_box_run_alone_does_not_start_before_v5_and_v8b_have_passed(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_2"])
    assert ran == [] and rc == 5 and "stage stop" in run.stdout, run.stdout + run.stderr


def test_a_box_run_alone_starts_when_v5_and_v8b_passed_earlier(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_2"], pre=GATES_PASSED)
    assert ran == ["v1_2"] and rc == 0, run.stdout + run.stderr


def test_v8b_alone_needs_v5_to_have_passed(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v8b_1"])
    assert ran == [] and rc == 5, run.stdout + run.stderr
    other = tmp_path / "with_v5"
    other.mkdir()
    run, rc, ran, gated, judged = _boards(other, ["v8b_1"], pre={n: 0 for n in scenes.runs_of(["v5"])})
    assert ran == ["v8b_1"] and rc == 0, run.stdout + run.stderr


def test_spare_runs_judge_an_earlier_gate_run_without_a_record_and_stop_on_it(tmp_path):
    pre = dict(GATES_PASSED, v5_1=None)  # 판정 기록이 없는 앞선 판: 그 자리에서 판정한다
    run, rc, ran, gated, judged = _boards(tmp_path, ["v6_1"], gate_rc="v5_1=4", pre=pre)
    assert gated == ["v5_1"] and ran == [] and rc == 5, run.stdout + run.stderr
    assert (tmp_path / "v5_1" / "gate.rc").read_text().strip() == "4"


def test_rerun_count_includes_runs_discarded_by_earlier_calls(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_1"], check_rc="v1_1=3", pre=GATES_PASSED,
                                          discards=["v1_1.discard_010101_1", "v1_1.discard_010202_2"])
    assert ran == ["v1_1"] and rc == 3 and "no run (three discards)" in run.stdout, run.stdout


def test_a_run_ending_before_the_stall_settings_were_read_is_stopped(tmp_path):
    # 검토 2: launch나 mover가 값 확인 전에 끝나도 PARAMSTOP
    script = f"""
PY="{_posix(sys.executable)}"; RUN_BOARDS_LIB=1; source "{_posix(HERE / 'run_boards.sh')}"
R="{_posix(tmp_path)}"
start_run() {{ sleep 1 & lpid=$!; bpid=""; mpid=$lpid; }}
check_nav() {{ return 2; }}
one v5_1; echo "one=$?"
"""
    run = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=120)
    assert "one=0" in run.stdout, run.stdout + run.stderr
    assert (tmp_path / "v5_1" / "PARAMSTOP").exists(), run.stdout + run.stderr


# ---- 2회차 검토 고침(1 · 2): 앞 단계는 매번 원자료에서, PARAMSTOP 판은 합격이 아니고 다시 돈다 ----
def test_gates_are_judged_again_from_the_raw_data_not_from_a_stored_record(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_2"], gate_rc="v5_1=4", pre=GATES_PASSED)
    assert ran == [] and rc == 5 and "v5_1" in gated, run.stdout + run.stderr
    assert (tmp_path / "v5_1" / "gate.rc").read_text().strip() == "4"  # 기록은 새 판정으로


def test_a_gate_run_stopped_by_paramstop_does_not_pass_a_later_call(tmp_path):
    pre = dict(GATES_PASSED, v5_1="P0")  # 원자료 판정은 우연히 합격이어도
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_2"], pre=pre)
    assert ran == [] and rc == 5 and "v5_1" in run.stdout, run.stdout + run.stderr


def test_a_run_stopped_by_paramstop_is_rerun_and_counted_as_an_attempt(tmp_path):
    run, rc, ran, gated, judged = _boards(tmp_path, ["v5_1"], pre={"v5_1": "P"},
                                          discards=["v5_1.discard_010101_1"])
    assert ran == ["v5_1"] and rc == 0, run.stdout + run.stderr
    assert len(list(tmp_path.glob("v5_1.discard_*"))) == 2  # 앞서 버린 판 + PARAMSTOP 판
    run, rc, ran, gated, judged = _boards(_fresh(tmp_path, "y"), ["v5_1"],
                                          pre={"v5_1": "P"},
                                          discards=["v5_1.discard_010101_1", "v5_1.discard_010202_2"])
    assert ran == [] and rc == 3 and "three discards" in run.stdout, run.stdout + run.stderr


def _fresh(tmp_path, name):
    d = tmp_path / name
    d.mkdir()
    return d


def test_the_script_accepts_a_paramstop_folder_for_a_rerun(tmp_path):
    # 따로 부르는 길: PARAMSTOP 판 폴더는 "이미 있음"으로 거절하지 않는다(다음 거절은 끼임 판정 파일 없음)
    copy = tmp_path / "results" / "d" / "x" / "scripts"
    shutil.copytree(HERE, copy, ignore=shutil.ignore_patterns("__pycache__"))
    runs = tmp_path / "runs"
    (runs / "v5_1").mkdir(parents=True)
    (runs / "v5_1" / "PARAMSTOP").touch()
    (runs / "v3_1").mkdir()
    env_py = f'PY="{_posix(sys.executable)}" RUNS_DIR="{_posix(runs)}"'
    run = subprocess.run([BASH, "-c", f'{env_py} bash "{_posix(copy / "run_boards.sh")}" v5_1'],
                         capture_output=True, text=True, timeout=60)
    assert run.returncode == 2 and "no nav_overrides file" in run.stdout, run.stdout + run.stderr
    run = subprocess.run([BASH, "-c", f'{env_py} bash "{_posix(copy / "run_boards.sh")}" v3_1'],
                         capture_output=True, text=True, timeout=60)
    assert run.returncode == 2 and "run folder exists" in run.stdout, run.stdout + run.stderr


# ---- 재판 기준(docs/cleaner_static_v2_gz_rerun_criteria_2026-12-05.md) 1 · 2 · 3절 ----

def _v8b_custom(truth_pode3, odom=None, no_progress_at=214.0, mover=None, extra=()):
    pytest.importorskip("fleet_core")
    cyl = scenes.SCENES["r2"].xy
    odom = [(100 + 0.1 * i, 0.12) for i in range(1400)] if odom is None else odom
    watch = [(100.0, False, False, False), (no_progress_at - 1.0, False, True, False),
             (no_progress_at, False, True, True)]
    ev = [(150.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)),
          (no_progress_at + 0.2, "CLEAN_NO_PROGRESS", "pode3", "edge 1: at (1.38, 0.08)"), *extra]
    truth = {"pode3": truth_pode3}
    pairs = [(t, t) for t, *_ in truth["pode3"]]
    return analyze.facts_of("v8b_1", truth, odom, watch, [(100.0, "MOVING")],
                            _lap(range(14), ev, left=0), _mover(cyl, 190) if mover is None else mover,
                            pairs)


def test_rerun_wedge_is_a_stop_within_2cm_of_the_cylinder_even_with_the_wheels_stopped():
    # 1절: 바퀴가 섰어도(odom 0) 원기둥 몸 틈 0.02 m 안 정지면 끼임. odom 정의(적기만)는 없음
    odom = [(200 + 0.1 * i, 0.12 if 200 + 0.1 * i < 210.0 else 0.0) for i in range(400)]
    f = _v8b(no_progress_at=211.5, odom=odom)
    assert f["stuck_onset"] == pytest.approx(210.1, abs=1e-6)
    assert f["stuck_onset_odom"] is None
    assert analyze.discard(f) == []
    assert analyze.judge(f)["verdict"] == "pass", analyze.judge(f)


def test_rerun_a_stop_farther_than_2cm_is_not_a_wedge():
    # 1.35 m에 서면 원기둥 몸 틈 0.021 m(> 0.02): 끼임이 아니고, 끼임 없음으로 버린다
    far = _truth_line(200, 210, 1.20, 1.35, 0.083) + _truth_line(210.1, 240, 1.35, 1.35, 0.083)
    f = _v8b_custom(far)
    assert f["stuck_onset"] is None
    assert any("wedge" in w for w in analyze.discard(f))


def test_rerun_a_far_stop_before_the_cylinder_stop_is_skipped():
    # 먼저 떨어진 자리(1.20 m)에서 2 s 서고, 그 뒤 원기둥 앞(1.37 m, 틈 2 mm)에서 선다
    seq = (_truth_line(195, 200, 1.10, 1.20, 0.083) + _truth_line(200.1, 202, 1.20, 1.20, 0.083)
           + _truth_line(202.1, 208, 1.20, 1.37, 0.083) + _truth_line(208.1, 240, 1.37, 1.37, 0.083))
    f = _v8b_custom(seq, no_progress_at=210.0)
    # 끼임 시작은 원기둥 앞 정지 구간의 시작 표본과 정확히 같다(Codex 1회차: 허용 오차를 표본 하나보다 작게).
    # 그 표본은 참 속도 계산(0.1 s 앞 표본과 견줌)의 부동소수점 때문에 208.1이나 208.2 s다
    spans = analyze.still_spans(analyze.speeds(seq), 190.0)
    assert len(spans) == 2 and spans[0][0] < 203.0
    assert f["stuck_onset"] == spans[1][0] and 208.05 < spans[1][0] < 208.25
    assert analyze.judge(f)["verdict"] == "pass", analyze.judge(f)


def test_rerun_wedge_onset_is_when_the_gap_first_drops_inside_2cm_in_a_still_span():
    # 정지 구간 안에서 아주 느리게(0.005 m/s 밑) 원기둥으로 다가가 0.02 m 안에 드는 때가 끼임 시작
    creep = [(210.1 + 0.1 * i, 1.345 + 0.0004 * i, 0.083, 0.0) for i in range(300)]
    seq = _truth_line(200, 210, 1.20, 1.345, 0.083) + creep
    f = _v8b_custom(seq, no_progress_at=214.0)
    t_in = next(t for t, x, y, yaw in creep
                if analyze.object_gap({"shape": "cylinder", "xy": scenes.SCENES["r2"].xy}, x, y, yaw)[0]
                <= analyze.WEDGE_GAP_M)
    assert t_in > 210.1
    assert f["stuck_onset"] == pytest.approx(t_in, abs=1e-6)


def test_rerun_a_short_stop_inside_2cm_is_not_a_wedge():
    # 원기둥 앞 정지가 1 s를 못 채우고 다시 움직이면 끼임이 아니다
    seq = (_truth_line(200, 210, 1.20, 1.37, 0.083) + _truth_line(210.1, 210.9, 1.37, 1.37, 0.083)
           + _truth_line(211.0, 220, 1.37, 1.00, 0.083))
    assert _v8b_custom(seq)["stuck_onset"] is None


def test_rerun_odom_wedge_windows_use_a_fine_grid():
    # 2절 2번: odom 0.2 s 간격, 문턱 밑 표본 210.5 s, 정지 210.1 ~ 211.65 s. 유효한 창 시작은
    # (210.5, 210.65]뿐이고 그 안에 odom 표본이 없다: 12-05 후보(구간 시작 · 표본 시각)로는 못 찾는다
    shifted = [(round(200.1 + 0.2 * i, 6), 0.0 if abs(200.1 + 0.2 * i - 210.5) < 1e-6 else 0.12)
               for i in range(200)]
    f = _v8b(no_progress_at=214.0, odom=shifted, still_end=211.65)
    assert f["stuck_onset_odom"] == pytest.approx(210.51, abs=1e-6)


def test_rerun_edge1_end_counts_only_after_edge1_was_sent():
    # 2절 1번: edge 1을 보내기(150 s) 전에 끝점 옆을 지난 것은 예외가 아니다
    pytest.importorskip("fleet_core")
    from fleet_core import coverage
    end = coverage.make_plan(analyze.site()).edges[1][-1]
    before = _truth_line(100, 101, end[0] - 0.01, end[0] + 0.01, end[1])
    seq = before + _truth_line(200, 210, 1.20, 1.37, 0.083) + _truth_line(210.1, 240, 1.37, 1.37, 0.083)
    done = [(260.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(1, 2))]
    f = _v8b_custom(seq, extra=done)
    assert f["edge1_end_reached"] is False
    v = analyze.judge(f)
    assert v["verdict"] == "fail" and "edge1_not_done" in _failed(v), v
    # 보낸 뒤에 끝점에 닿았으면 예외(edge 1 끝냄도 합격)
    after = _truth_line(200, 201, end[0] - 0.01, end[0] + 0.01, end[1])
    seq2 = after + _truth_line(202, 210, 1.20, 1.37, 0.083) + _truth_line(210.1, 240, 1.37, 1.37, 0.083)
    f2 = _v8b_custom(seq2, extra=done)
    assert f2["edge1_end_reached"] is True
    assert analyze.judge(f2)["checks"]["edge1_not_done"] is True


def test_rerun_placed_time_falls_back_to_the_first_model_record():
    # 1절: 놓기 응답이 모두 ok: false여도 모델 자세 기록이 있으면 첫 놓기 시도 뒤 첫 기록 시각이 놓인 시각
    cyl = scenes.SCENES["r2"].xy
    mover = [{"t": 185.0, "ev": "place", "ok": False}, {"t": 186.0, "ev": "model", "x": cyl[0], "y": cyl[1]},
             {"t": 190.0, "ev": "place", "ok": False}, {"t": 191.0, "ev": "model", "x": cyl[0], "y": cyl[1]},
             {"t": 230.0, "ev": "remove", "ok": True}]
    seq = _truth_line(200, 210, 1.20, 1.37, 0.083) + _truth_line(210.1, 240, 1.37, 1.37, 0.083)
    f = _v8b_custom(seq, mover=mover)
    assert f["object"]["placed"] == 186.0 and f["object"]["placed_from_model"] is True
    assert f["object"]["removed"] == 230.0
    assert f["stuck_onset"] == pytest.approx(210.1, abs=1e-6)
    # ok: true가 있으면 그 시각(모델 기록보다 앞서도)
    mover_ok = [{"t": 185.0, "ev": "place", "ok": True}, {"t": 186.0, "ev": "model", "x": cyl[0], "y": cyl[1]}]
    g = _v8b_custom(seq, mover=mover_ok)
    assert g["object"]["placed"] == 185.0 and g["object"]["placed_from_model"] is False
    # 놓기 시도 전의 모델 기록은 쓰지 않는다
    early = [{"t": 180.0, "ev": "model", "x": cyl[0], "y": cyl[1]}, {"t": 185.0, "ev": "place", "ok": False}]
    assert _v8b_custom(seq, mover=early)["object"]["placed"] is None


def test_rerun_object_gap_is_shown_in_mm():
    # 2절 4번
    f = _v8b(no_progress_at=214.0)
    row = analyze.shown(f)
    assert row["object_min_gap_mm"] == pytest.approx(f["object_min_gap"] * 1000, abs=0.051)


def test_rerun_v8b_is_not_a_gate(tmp_path):
    # 3절: V8b가 불합격이어도 V1 이후를 돈다(앞 단계는 V5만)
    run, rc, ran, gated, judged = _boards(tmp_path, ALL, gate_rc="v8b_1=4")
    assert ran == ALL, run.stdout + run.stderr
    assert "v8b_1" not in gated


def test_rerun_judge_all_skips_paramstop_folders_as_undetermined(tmp_path):
    # 2절 3번: 끝 판정에서 PARAMSTOP 판 폴더는 판정하지 않고 판정 못 함(끝 코드 4)
    (tmp_path / "v1_1").mkdir()
    (tmp_path / "v1_2").mkdir()
    (tmp_path / "v1_2" / "PARAMSTOP").touch()
    script = f"""
PY="{_posix(sys.executable)}"; RUN_BOARDS_LIB=1; source "{_posix(HERE / 'run_boards.sh')}"
R="{_posix(tmp_path)}"
analyze() {{ echo "$*" > "$R/judged.txt"; return 0; }}
judge_all v1_1 v1_2 v1_3; echo "rc=$?"
"""
    run = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60)
    judged = (tmp_path / "judged.txt").read_text()
    assert f"{_posix(tmp_path)}/v1_1" in judged and "v1_2" not in judged, run.stdout + run.stderr
    assert "rc=4" in run.stdout and "v1_2: stopped by PARAMSTOP" in run.stdout
    # PARAMSTOP 판만 있으면 판정할 것은 없어도 판정 못 함
    (tmp_path / "v1_1" / "PARAMSTOP").touch()
    run = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60)
    assert "rc=4" in run.stdout, run.stdout + run.stderr


def test_rerun_discard_folder_names_carry_the_date(tmp_path):
    import re
    run, rc, ran, gated, judged = _boards(tmp_path, ["v1_1"], check_rc="v1_1=3", pre=GATES_PASSED)
    names = sorted(p.name for p in tmp_path.glob("v1_1.discard_*"))
    assert len(names) == 3 and all(re.fullmatch(r"v1_1\.discard_\d{4}_\d{6}_\d", n) for n in names), names
    run, rc, ran, gated, judged = _boards(_fresh(tmp_path, "z"), ["v5_1"], pre={"v5_1": "P"})
    names = [p.name for p in (tmp_path / "z").glob("v5_1.discard_*")]
    assert len(names) == 1 and re.fullmatch(r"v5_1\.discard_\d{4}_\d{6}_paramstop", names[0]), names


# ---- 재판 판정 도구 Codex 1회차 고침 ----

def test_rerun_edge1_end_at_the_same_instant_as_the_send_does_not_count():
    # "보낸 뒤": CLEAN_SENT edge 1과 같은 시각의 표본만 끝점에 있으면 예외가 아니다
    pytest.importorskip("fleet_core")
    from fleet_core import coverage
    end = coverage.make_plan(analyze.site()).edges[1][-1]
    seq = [(150.0, end[0], end[1], 0.0)] + _truth_line(200, 210, 1.20, 1.37, 0.083)         + _truth_line(210.1, 240, 1.37, 1.37, 0.083)
    f = _v8b_custom(seq)
    assert f["edge1_sent"] == 150.0 and f["edge1_end_reached"] is False


def test_rerun_model_records_before_the_first_place_try_are_ignored():
    # 놓기 시도 전 모델 기록(다른 자리)은 물체 자세 · 자세 오차에 넣지 않는다
    cyl = scenes.SCENES["r2"].xy
    mover = [{"t": 100.0, "ev": "model", "x": cyl[0] + 0.05, "y": cyl[1]},
             {"t": 185.0, "ev": "place", "ok": True}, {"t": 186.0, "ev": "model", "x": cyl[0], "y": cyl[1]}]
    seq = _truth_line(200, 210, 1.20, 1.37, 0.083) + _truth_line(210.1, 240, 1.37, 1.37, 0.083)
    f = _v8b_custom(seq, mover=mover)
    assert f["object"]["model_xy"] == cyl and f["object"]["model_err"] == 0.0
    assert analyze.discard(f) == []


def test_rerun_model_records_without_any_place_try_are_discarded():
    # Codex 2회차: 놓기 시도가 하나도 없으면 모델 기록이 있어도 이 판의 물체가 아니다 -> 자세 기록 없음으로 버림
    cyl = scenes.SCENES["r2"].xy
    mover = [{"t": 186.0, "ev": "model", "x": cyl[0], "y": cyl[1]}]
    seq = _truth_line(200, 210, 1.20, 1.37, 0.083) + _truth_line(210.1, 240, 1.37, 1.37, 0.083)
    f = _v8b_custom(seq, mover=mover)
    assert f["object"]["placed"] is None and f["object"]["model_seen"] is False
    assert any("object pose" in w for w in analyze.discard(f))


def test_rerun_model_records_all_before_the_place_try_are_discarded():
    cyl = scenes.SCENES["r2"].xy
    mover = [{"t": 180.0, "ev": "model", "x": cyl[0], "y": cyl[1]},
             {"t": 185.0, "ev": "place", "ok": False}]
    seq = _truth_line(200, 210, 1.20, 1.37, 0.083) + _truth_line(210.1, 240, 1.37, 1.37, 0.083)
    f = _v8b_custom(seq, mover=mover)
    assert f["object"]["placed"] is None and f["object"]["model_seen"] is False
    assert any("object pose" in w for w in analyze.discard(f))


# ---- 12-06(TT-75 v3) 판정 도구 고침 ----
def _models(xy, t0, t1):
    """board_mover 꼴: t0부터 t1까지 1 s마다 모델 자세 기록."""
    n = int(round(t1 - t0))
    return [{"t": round(t0 + i, 3), "ev": "model", "x": xy[0], "y": xy[1]} for i in range(n + 1)]


def _v2_removal(mover, run="v2_2"):
    """V2 꼴 판: 상자 자리에서 먼 곳을 돌다(10~60 s) 치운 뒤(110~125 s) 상자 자리를 지난다."""
    pytest.importorskip("fleet_core")
    box = scenes.SCENES["line"].xy
    truth = {"pode3": _truth_line(10, 60, 0.30, 0.60, 0.30)
             + _truth_line(110, 125, box[0] - 0.2, box[0] + 0.2, box[1])}
    return _facts(run, truth, _lap(range(14)), mover)


def test_v3tool_all_failed_removals_use_the_time_the_model_records_stopped():
    # 12-05 재판 v2_2: 치우기 22번 모두 ok: false(63.152 s부터 5 s마다), 모델 기록은 63.1 s에서 끊김
    box = scenes.SCENES["line"].xy
    tries = [{"t": 63.152 + 5 * i, "ev": "remove", "ok": False} for i in range(21)]
    mover = ([{"t": 7.652, "ev": "place", "ok": True}] + _models(box, 8.1, 63.1) + tries
             + [{"t": 163.208, "ev": "end"}, {"t": 163.208, "ev": "remove", "ok": False}])
    f = _v2_removal(mover)
    assert f["object"]["removed"] == 63.1 and f["object"]["removed_from_model"] is True
    # 치운 뒤 그 자리를 지난 것은 접촉이 아니다
    assert f["contact"]["pode3"] is False and f["object_min_gap"] > 0.1


def test_v3tool_an_ok_removal_keeps_the_response_time():
    # 12-05 재판 v2_1: ok: true 64.352 s, 모델 기록은 64.2 s에서 끊김 -> 응답 시각 그대로
    box = scenes.SCENES["line"].xy
    mover = ([{"t": 7.852, "ev": "place", "ok": True}] + _models(box, 8.2, 64.2)
             + [{"t": 64.352, "ev": "remove", "ok": True}, {"t": 157.552, "ev": "end"}])
    f = _v2_removal(mover, "v2_1")
    assert f["object"]["removed"] == 64.352 and f["object"]["removed_from_model"] is False


def test_v3tool_model_records_that_stopped_before_the_first_removal_try_are_not_a_removal():
    # 첫 치우기 시도보다 1 s 넘게 앞서 끊긴 기록은 자세 기록이 빠진 것이다(치움 아님): 판 끝까지 있다고 본다
    box = scenes.SCENES["line"].xy
    mover = ([{"t": 7.652, "ev": "place", "ok": True}] + _models(box, 8.1, 61.1)
             + [{"t": 63.152, "ev": "remove", "ok": False}, {"t": 163.2, "ev": "end"}])
    f = _v2_removal(mover)
    assert f["object"]["removed"] is None and f["object"]["removed_from_model"] is False
    assert f["contact"]["pode3"] is True


def test_v3tool_a_record_gap_that_does_not_last_to_the_end_is_not_a_removal():
    box = scenes.SCENES["line"].xy
    # 끊김이 판 끝까지 3 s 밑(끝 직전에 치우기 시도)
    mover = ([{"t": 7.652, "ev": "place", "ok": True}] + _models(box, 8.1, 161.1)
             + [{"t": 161.2, "ev": "remove", "ok": False}, {"t": 163.2, "ev": "end"}])
    f = _v2_removal(mover)
    assert f["object"]["removed"] is None
    # 치우기 시도가 없으면 끊겨도 치움이 아니다
    mover = [{"t": 7.652, "ev": "place", "ok": True}] + _models(box, 8.1, 63.1) + [
        {"t": 163.2, "ev": "end"}]
    assert _v2_removal(mover)["object"]["removed"] is None


def test_v3tool_the_first_lap_ends_at_the_lap_done_record_not_its_time():
    # 남은 지적 (1): 첫 CLEAN_LAP_DONE과 같은 시각이지만 앞 차례인 끝냄은 첫 바퀴다
    pytest.importorskip("fleet_core")
    ev = _lap(range(13), [(500.0, "CLEAN_LINE_DONE", "pode3", P.line_done(13, 14))], left=0)
    truth = {"pode3": _truth_line(100, 110, 1.20, 1.40, 0.638)}
    after = _facts("v5_1", truth, ev, [])  # 정렬하면 CLEAN_LAP_DONE이 앞(뒤 차례 끝냄은 세지 않음)
    assert 13 not in after["lines_done"]
    before = _facts("v5_1", truth, _put_after(ev, (500.0, "CLEAN_LINE_DONE"),
                                              (500.0, "CLEAN_LAP_DONE")), [])
    assert 13 in before["lines_done"]


def test_v3tool_the_first_lap_bounds_retry_records_by_record_order():
    pytest.importorskip("fleet_core")
    hit = (1.37, 0.64)
    extra = [(120.0, "CLEAN_OBSTACLE", "pode3", P.skip_rest(6, hit, 52)),
             (300.0, "CLEAN_OBSTACLE_RETRY", "pode3", P.retry([("line 6", 14)])),
             (300.0, "CLEAN_SENT", "pode3", P.sent("line", 14)),
             (500.0, "CLEAN_OBSTACLE", "pode3", P.retry_failed_line(14, "line 6", hit, 50))]
    ev = _put_after(_lap(range(14), extra, left=50, lost=["line 14 (retry of line 6)"]),
                    (300.0, "CLEAN_OBSTACLE_RETRY"), (300.0, "CLEAN_SENT"))
    truth = {"pode3": _truth_line(100, 110, 1.20, 1.40, 0.638)}
    f = _facts("v5_1", truth, ev, [])
    assert f["retry_failed"] == []  # 정렬하면 CLEAN_LAP_DONE 뒤
    g = _facts("v5_1", truth, _put_after(ev, (500.0, "CLEAN_OBSTACLE"), (500.0, "CLEAN_LAP_DONE")),
               [])
    assert [x["of"] for x in g["retry_failed"]] == ["line 6"]


def test_v3tool_v7_retry_failed_at_the_resend_instant_but_recorded_after_counts():
    # 남은 지적 (2): 다시 보냄과 같은 시각이면 기록 차례로
    f = _v7(failed_at=151.0, reorder=lambda ev: _put_after(ev, (151.0, "CLEAN_SENT"),
                                                           (151.0, "CLEAN_OBSTACLE")))
    v = analyze.judge(f)
    assert v["checks"]["edge1_retry_failed_after_resend"] is True, v
    g = _v7(failed_at=151.0)  # 정렬하면 CLEAN_OBSTACLE이 CLEAN_SENT 앞
    assert analyze.judge(g)["checks"]["edge1_retry_failed_after_resend"] is False


def test_v3tool_v7_back_off_and_resend_after_the_first_lap_do_not_count():
    # 남은 지적 (3): 첫 CLEAN_LAP_DONE(500 s) 뒤의 후진 · 다시 보냄은 세지 않는다
    f = _v7(back_at=None, extra=[(510.0, "CLEAN_EDGE_BACK", "pode3",
                                  "backs off the edge to (1.088, 0.138)")])
    assert f["edge_back_after_defer"] == 0
    assert analyze.judge(f)["checks"]["backed_off_if_on_edge"] is False
    g = _v7(resends=0, failed_cells=None, extra=[(510.0, "CLEAN_SENT", "pode3", P.sent("edge", 1))])
    assert g["edge1_resends"] == 0


# ---- 관제 v3 문구 ----
def _body_skip(k, q, part, cells, a=(0.638, 0.588), b=(0.138, 0.588)):
    why = P.render("_body_refusal", "within the body gap", q=q, safe=0.076, part=part)
    place = P.render("_clean_body_skip", "a[0]", a=a, b=b)
    return P.render("_clean_body_skip", "skips the line", what=f"line {k}", why=why, place=place,
                    rest=NS(cells=cells))


def _given_up(k, tries, cells, why="the way back does not pass the sweep", here=(1.142, 0.092)):
    return P.render("_edge_back_failed", "goes on with the next leg", k=k,
                    job=NS(edge_back_tries=tries), why=why, here=here, rest=NS(cells=cells))


def test_v3tool_patterns_match_the_v3_f_strings_in_cleaning_py():
    for part in ("the line", "the way to its start"):
        m = analyze.BODY_SKIP.match(_body_skip(3, (0.42, 0.52), part, 82))
        assert m and m.groups() == ("3", "82")
    assert analyze.AT.search(_body_skip(3, (0.42, 0.52), "the line", 82)).groups() == ("0.42", "0.52")
    assert not analyze.SKIP_REST.match(_body_skip(3, (0.42, 0.52), "the line", 82))
    m = analyze.GIVEN_UP.match(_given_up(1, 3, 88))
    assert m and m.groups() == ("1", "3", "88")
    assert analyze.GIVEN_UP.match(_given_up(1, 3, 88, why="NAV_ABORTED"))
    text = CLEANING.read_text(encoding="utf-8")
    changed = Phrases(text.replace("goes on with the next leg", "goes on"))
    assert not analyze.GIVEN_UP.match(changed.render(
        "_edge_back_failed", "goes on", k=1, job=NS(edge_back_tries=3), why="x", here=(1.0, 0.1),
        rest=NS(cells=3)))


def test_v3tool_a_line_left_by_the_body_check_counts_as_a_rest_alert():
    # 관제 v3: 미룬 줄 2를 다시 보낼 때 몸 틈 안이라 보내지 않고 남긴 부분으로 둔다
    body = _body_skip(2, (0.42, 0.52), "the line", 116, a=(0.138, 0.488), b=(0.613, 0.488))
    f = _v3(reorder=lambda ev: [(t, c, s, body if d.startswith("line 2:") else d)
                                for t, c, s, d in ev])
    assert [r["line"] for r in f["rests"]] == [1, 2] and f["rests"][1]["body"] is True
    v = analyze.judge(f)
    assert v["checks"]["line2_rest_alert"] is True and v["verdict"] == "pass", v


def _v7_gave_up(*, tries=3, stuck=3, cells=88, sent_after=False, give_before_defer=False,
                lost=("edge 1",), extra=()):
    """관제 v3 V7: edge 1을 미룬 뒤 물러나기가 tries번 거절되어 edge 1을 포기하고 edge 2 · 3을 끝낸다."""
    pytest.importorskip("fleet_core")
    box = scenes.SCENES["edge"].xy
    hit = (box[0] - 0.04, box[1])
    refused = "cannot back off the edge: the way back does not pass the sweep, stands still"
    give_t = 119.0 if give_before_defer else 131.0
    ev = [(100.0, "CLEAN_SENT", "pode3", P.sent("edge", 0)),
          (105.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(0, 1)),
          (106.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)),
          (121.0, "CLEAN_OBSTACLE", "pode3", P.edge_first(1, hit, cells)),
          (121.1, "CLEAN_LINE_DEFERRED", "pode3", P.edge_deferred(1, P.why(hit))),
          *[(121.1 + 5 * j, "CLEAN_STUCK", "pode3", f"{refused} ({j + 1} times)")
            for j in range(stuck)],
          (give_t, "CLEAN_EDGE_BACK_GIVEN_UP", "pode3", _given_up(1, tries, cells)),
          (131.2, "CLEAN_SENT", "pode3", P.sent("edge", 2)),
          (140.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(2, 2)),
          (141.0, "CLEAN_SENT", "pode3", P.sent("edge", 3)),
          (150.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(3, 3))]
    if sent_after:
        ev.append((160.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)))
    ev += list(extra)
    return _facts("v7_2", _stop_before(box, 0.03, t_stop=120.0, t_end=126.0),
                  _lap(range(14), ev, left=cells, lost=list(lost)), _mover(box, 90.0))


def test_v3tool_a_v7_run_that_gives_up_edge1_after_the_back_off_limit_passes():
    f = _v7_gave_up()
    [g] = f["edge_back_given_up"]
    assert (g["edge"], g["tries"], g["cells"], g["t"]) == (1, 3, 88, 131.0)
    assert f["edge1_given_up_after_defer"] is True and f["edge1_sent_after_give_up"] == 0
    v = analyze.judge(f)
    assert v["verdict"] == "pass", v
    # 포기 길에서는 물러남 · 다시 보냄 · retry failed 항목 대신 포기 항목을 본다
    assert {"edge1_back_given_up_after_defer", "clean_stuck_le_give_up_tries",
            "edge1_given_up_cells_gt_0", "edge1_in_left",
            "edge1_not_sent_after_give_up"} <= set(v["checks"])
    assert not {"backed_off_if_on_edge", "clean_stuck_le_1", "edge1_resent_once_after_queue",
                "edge1_retry_failed", "edge1_retry_failed_after_resend",
                "edge1_retry_failed_cells_gt_0"} & set(v["checks"])
    # 옛 길(포기 없음)은 옛 항목 그대로
    assert "clean_stuck_le_1" in analyze.judge(_v7())["checks"]


@pytest.mark.parametrize("kw, failed", [
    ({"stuck": 4}, "clean_stuck_le_give_up_tries"),
    ({"cells": 0}, "edge1_given_up_cells_gt_0"),
    ({"lost": ()}, "edge1_in_left"),
    ({"sent_after": True}, "edge1_not_sent_after_give_up"),
    ({"give_before_defer": True}, "edge1_back_given_up_after_defer")])
def test_v3tool_a_bad_v7_give_up_run_fails_the_right_check(kw, failed):
    v = analyze.judge(_v7_gave_up(**kw))
    assert v["verdict"] == "fail" and failed in _failed(v), v


def _stranded_text(k=1, here=(1.142, 0.092)):
    return P.render("_edge_stranded", "without passing the sweep check", k=k, here=here)


def test_v3tool_after_give_up_the_time_until_the_next_send_is_how_long_it_stood():
    f = _v7_gave_up()
    assert f["edge1_left_after_give_up"] is True and f["edge1_stranded"] is False
    assert f["edge1_stood_after_give_up_s"] == pytest.approx(0.2)
    assert _v7()["edge1_stood_after_give_up_s"] is None


def test_v3tool_a_v7_run_stranded_after_give_up_is_judged_by_the_existing_checks():
    # 관제 v3 (b): 포기한 뒤 벗어나는 첫 구간이 쓸기 검사를 못 지나 판 끝까지 서 있었다. 통과 길은 없다
    pytest.importorskip("fleet_core")
    box = scenes.SCENES["edge"].xy
    hit = (box[0] - 0.04, box[1])
    refused = "cannot back off the edge: the way back does not pass the sweep, stands still"
    ev = [(1.0, "CLEAN_LAP_START", "pode3", "lap 1, 14 lines (0 gaps)"),
          *[(2.0 + i, "CLEAN_LINE_DONE", "pode3", P.line_done(k, i + 1)) for i, k in enumerate(range(14))],
          (100.0, "CLEAN_SENT", "pode3", P.sent("edge", 0)),
          (105.0, "CLEAN_EDGE_LEG_DONE", "pode3", P.edge_done(0, 1)),
          (106.0, "CLEAN_SENT", "pode3", P.sent("edge", 1)),
          (121.0, "CLEAN_OBSTACLE", "pode3", P.edge_first(1, hit, 88)),
          (121.1, "CLEAN_LINE_DEFERRED", "pode3", P.edge_deferred(1, P.why(hit))),
          *[(121.1 + 5 * j, "CLEAN_STUCK", "pode3", f"{refused} ({j + 1} times)") for j in range(3)],
          (131.0, "CLEAN_EDGE_BACK_GIVEN_UP", "pode3", _given_up(1, 3, 88)),
          (131.1, "CLEAN_EDGE_STRANDED", "pode3", _stranded_text()),
          (900.0, "CLEAN_WAIT", "pode3", "last record of the run")]
    f = _facts("v7_2", _stop_before(box, 0.03, t_stop=120.0, t_end=126.0), ev, _mover(box, 90.0))
    assert f["edge1_stranded"] is True and f["edge1_left_after_give_up"] is False
    assert f["edge1_stood_after_give_up_s"] == pytest.approx(769.0)
    v = analyze.judge(f)
    assert v["verdict"] == "fail" and "laps_end_in_15_min" in _failed(v), v


def test_v3tool_the_stranded_alert_text_is_the_f_string_in_cleaning_py():
    assert _stranded_text() == ("edge 1: gave up edge 1 but cannot leave the edge at (1.142, 0.092) "
                                "without passing the sweep check, stands still and checks again every tick")


def test_v3tool_edge1_stranded_counts_only_edge_1_before_it_leaves():
    # Codex 검토: 다른 가장자리의 서 있음이나 떠난 뒤의 사건을 edge 1의 것으로 세지 않는다
    assert _v7_gave_up()["edge1_stranded"] is False
    later = [(131.1, "CLEAN_EDGE_STRANDED", "pode3", _stranded_text(k=2)),
             (160.0, "CLEAN_EDGE_STRANDED", "pode3", _stranded_text(k=1))]
    g = _v7_gave_up(extra=later)
    assert g["edge1_stranded"] is False
