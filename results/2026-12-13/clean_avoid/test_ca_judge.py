"""ca_judge.py · ca_scenes.py 시험(ROS 없이, 만든 자료). python3 -m pytest -q test_ca_judge.py"""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ca_judge as cj  # noqa: E402
import ca_scenes as cs  # noqa: E402

LINE0 = ((0.1375, 0.3125), (0.5875, 0.3125))
LINE6 = ((1.1625, 0.6375), (1.6625, 0.6375))
LINE1 = ((0.5875, 0.4125), (0.1375, 0.4125))
LINE2 = ((0.1375, 0.4875), (0.6125, 0.4875))
LINE3 = ((0.6375, 0.5875), (0.1375, 0.5875))
LINES = {0: LINE0, 1: LINE1, 2: LINE2, 3: LINE3, 6: LINE6}


def lines():
    out = [((0.0, 0.0), (0.1, 0.0))] * 14
    for k, v in LINES.items():
        out[k] = v
    return out


def path(points, v=0.1, hz=20.0, t0=0.0):
    """[(x, y) 또는 (x, y, 머무는 초)] -> 참 자세 [(t, x, y, yaw)]. 곧게 v로, 머무는 동안은 그 자리."""
    out, t = [], t0
    prev = None
    yaw = 0.0
    for p in points:
        x, y = p[0], p[1]
        if prev is not None:
            d = math.dist(prev, (x, y))
            if d > 0:
                yaw = math.atan2(y - prev[1], x - prev[0])
                n = max(1, int(d / v * hz))
                for i in range(1, n + 1):
                    t += 1 / hz
                    out.append((t, prev[0] + (x - prev[0]) * i / n, prev[1] + (y - prev[1]) * i / n, yaw))
        else:
            out.append((t, x, y, yaw))
        for _ in range(int((p[2] if len(p) > 2 else 0) * hz)):
            t += 1 / hz
            out.append((t, x, y, yaw))
        prev = (x, y)
    return out


def at_x(seq, x, after=0.0):
    return next(t for t, px, _, _ in seq if t >= after and px >= x)


def mover(obj, t=1.0, dx=0.0, end_t=None):
    """end_t: mover가 판을 끝낸 시뮬 시각(없으면 끝 줄에 시각을 적지 않는다)."""
    end = {"ev": "end", "why": "laps_end"} if end_t is None else {"t": end_t, "ev": "end", "why": "laps_end"}
    return [{"t": t, "ev": "place", "name": obj.name, "ok": True, "x": obj.xy[0], "y": obj.xy[1]},
            {"t": t + 0.05, "ev": "model", "name": obj.name, "x": obj.xy[0] + dx, "y": obj.xy[1], "z": 0.0}, end]


def pairs(seq):
    return [(t, t) for t, *_ in seq]


def s1_run(stop_x=0.20, contact=False, sent_again=True, done=True, beyond=True, stand_s=0.0, stuck=False):
    """S1: 줄 0을 동쪽으로, 상자 앞에서 멈추고 위로 돌아 너머 (0.55, 0.3125)에서 줄을 잇는다."""
    pts = [(0.1375, 0.3125, 1.5)]
    if contact:
        pts += [(0.36, 0.3125, 1.0)]  # 상자(x 0.38 ~)에 앞 0.04가 닿는다
    else:
        pts += [(stop_x, 0.3125, 1.0 + stand_s)]
    if beyond:
        pts += [(stop_x, 0.45), (0.55, 0.45), (0.55, 0.3125, 0.5), (0.5875, 0.3125, 0.5)]
    else:
        pts += [(stop_x, 0.45), (0.45, 0.45, 0.5)]
    seq = path(pts)
    t_stop = at_x(seq, stop_x if not contact else 0.36) + 0.2
    t_end = seq[-1][0]
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1, 14 lines (0 gaps)"),
          (0.5, "CLEAN_SENT", "pode3", "line 0 to clean_line_0, holds []"),
          (t_stop, "CLEAN_AVOID_STOP", "pode3",
           f"line 0: lethal ahead at (0.380, 0.312), stops at ({stop_x:.3f}, 0.312)"),
          (t_stop + 0.5, "CLEAN_AVOID_AROUND", "pode3",
           f"line 0: goes around to (0.550, 0.312), skips ({stop_x:.3f}, 0.312)-(0.550, 0.312)")]
    t_back = next((t for t, x, y, _ in seq if t > t_stop and x >= 0.55 and y <= 0.3125), t_end - 1.0)
    if sent_again:
        ev.append((t_back, "CLEAN_SENT", "pode3", "line 0 to clean_line_0, holds []"))
    if done:
        ev.append((t_end - 0.1, "CLEAN_LINE_DONE", "pode3", "line 0 (1/14)"))
    if stuck:
        ev.append((t_end - 0.05, "CLEAN_STUCK", "pode3", "home leg not sent"))
    ev += [(t_end, "CLEAN_LAP_DONE", "pode3", "lap 1"), (t_end, "CLEAN_LAPS_END", "pode3", "1 laps")]
    return seq, sorted(ev, key=lambda e: e[0])


class FarKeepout:
    """금지 구역과 늘 0.1 m 떨어진 가짜(금지 구역을 보지 않는 시험용)."""
    rects, extra = [(9.0, 9.0, 9.1, 9.1)], frozenset()

    def __call__(self, x, y, yaw):
        return [0.1]


def facts(scene, seq, ev, mov=None, **kw):
    obj = cs.SCENES[scene].objects[0]
    kw.setdefault("keepout", FarKeepout())
    return cj.facts_of(scene, seq, ev, pairs(seq), mov or mover(obj), end_why="laps_end",
                       lines=lines(), solid_gap=lambda x, y, yaw: 0.1, **kw)


# ---- 문구 ----
def test_parses_the_fixed_event_texts():
    assert cj.ev_line("line 6: lethal ahead at (1.413, 0.640), stops at (1.180, 0.637)", cj.STOP_RE) == \
        (6, [1.413, 0.640, 1.180, 0.637])
    assert cj.ev_line("line 6: goes around to (1.560, 0.637), skips (1.180, 0.637)-(1.560, 0.637)",
                      cj.AROUND_RE)[0] == 6
    g = cj.span_key("line 6 (1.180, 0.637)-(1.860, 0.637), 0.68 m: no free spot beyond, retries at the end of the lap")
    r = cj.span_key("line 6 (1.180, 0.637)-(1.860, 0.637): tries again at the end of the lap")
    s = cj.span_key("line 6 (1.180, 0.637)-(1.860, 0.637): still blocked")
    assert g == (6, 1.18, 0.637, 1.86, 0.637) and cj.same_span(g, r) and cj.same_span(g, s)
    assert not cj.same_span(g, (6, 1.18, 0.637, 1.80, 0.637)) and not cj.same_span(g, (5, *g[1:]))


# ---- S1 · S2 ----
def test_s1_good_run_passes():
    seq, ev = s1_run()
    j = cj.judge(facts("s1", seq, ev))
    assert j["verdict"] == "pass", j
    assert j["items"]["d_retry_once_then_skipped"] == "n/a"
    assert cj.exit_code(j["verdict"]) == 0


def test_contact_with_the_box_fails_a_and_b():
    seq, ev = s1_run(contact=True)
    f = facts("s1", seq, ev)
    j = cj.judge(f)
    assert j["items"]["a_contact_0"] is False and j["items"]["b_stop_before"] is False
    assert j["verdict"] == "fail" and cj.exit_code(j["verdict"]) == 4


def test_wall_or_shelf_touch_fails_a():
    seq, ev = s1_run()
    f = cj.facts_of("s1", seq, ev, pairs(seq), mover(cs.SCENES["s1"].objects[0]), end_why="laps_end",
                    lines=lines(), solid_gap=lambda x, y, yaw: 0.0 if x > 0.5 else 0.1)
    assert cj.judge(f)["items"]["a_contact_0"] is False


def test_missing_stop_fails_b():
    seq, ev = s1_run()
    ev = [e for e in ev if e[1] != "CLEAN_AVOID_STOP"]
    assert cj.judge(facts("s1", seq, ev))["items"]["b_stop_before"] is False


def test_stop_for_another_line_or_far_lethal_is_not_the_stop():
    seq, ev = s1_run()
    ev = [(t, c, s, d.replace("line 0:", "line 1:") if c == "CLEAN_AVOID_STOP" else d) for t, c, s, d in ev]
    assert cj.judge(facts("s1", seq, ev))["items"]["b_stop_before"] is False
    seq, ev = s1_run()
    ev = [(t, c, s, d.replace("(0.380, 0.312)", "(0.150, 0.600)") if c == "CLEAN_AVOID_STOP" else d)
          for t, c, s, d in ev]
    assert cj.judge(facts("s1", seq, ev))["items"]["b_stop_before"] is False


def test_line_not_sent_again_or_not_done_fails_c():
    seq, ev = s1_run(sent_again=False)
    assert cj.judge(facts("s1", seq, ev))["items"]["c_continue_line"] is False
    seq, ev = s1_run(done=False)
    assert cj.judge(facts("s1", seq, ev))["items"]["c_continue_line"] is False


def test_not_passing_beyond_the_box_fails_c():
    seq, ev = s1_run(beyond=False)
    f = facts("s1", seq, ev)
    assert f["objects"][0]["around"]["passed_beyond"] is False
    assert cj.judge(f)["items"]["c_continue_line"] is False


def test_s2_cart_in_the_aisle():
    obj = cs.SCENES["s2"].objects[0]
    y = 0.6375
    seq = path([(1.1625, y, 1.0), (1.19, y, 1.0), (1.19, 0.48), (1.56, 0.48), (1.56, y, 0.5), (1.6625, y, 0.5)])
    t_stop = at_x(seq, 1.19) + 0.2
    t_back = next(t for t, x, py, _ in seq if x >= 1.56 and py >= y - 1e-9 and t > t_stop)
    t_end = seq[-1][0]
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1"),
          (t_stop, "CLEAN_AVOID_STOP", "pode3", "line 6: lethal ahead at (1.353, 0.640), stops at (1.190, 0.637)"),
          (t_stop + 0.3, "CLEAN_AVOID_AROUND", "pode3",
           "line 6: goes around to (1.560, 0.637), skips (1.190, 0.637)-(1.560, 0.637)"),
          (t_back, "CLEAN_SENT", "pode3", "line 6 to clean_line_6, holds []"),
          (t_end - 0.1, "CLEAN_LINE_DONE", "pode3", "line 6 (7/14)"),
          (t_end, "CLEAN_LAPS_END", "pode3", "1 laps")]
    j = cj.judge(facts("s2", seq, ev, mov=mover(obj)))
    assert j["verdict"] == "pass", j


# ---- S3 ----
def s3_run(retries=1, skipped=True, skipped_n=1, retry_before_gap=False):
    seq = path([(0.1375, 0.3125, 1.0), (0.25, 0.3125, 2.0), (0.25, 0.45, 2.0)])
    t_stop = at_x(seq, 0.25) + 0.2
    span = "line 0 (0.250, 0.312)-(0.588, 0.312)"
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1"),
          (t_stop, "CLEAN_AVOID_STOP", "pode3", "line 0: lethal ahead at (0.430, 0.310), stops at (0.250, 0.312)"),
          (t_stop + 0.2, "CLEAN_AVOID_GAP", "pode3", f"{span}, 0.34 m: no free spot beyond, retries at the end of the lap")]
    t = seq[-1][0] - 1.0
    for i in range(retries):
        ev.append((t + 0.1 * i, "CLEAN_AVOID_RETRY", "pode3", f"{span}: tries again at the end of the lap"))
    if retry_before_gap:
        ev.append((t_stop + 0.1, "CLEAN_AVOID_RETRY", "pode3", f"{span}: tries again at the end of the lap"))
    if skipped:
        for i in range(skipped_n):
            ev.append((t + 0.5 + 0.1 * i, "CLEAN_SKIPPED", "pode3", f"{span}: still blocked"))
    ev.append((seq[-1][0], "CLEAN_LAPS_END", "pode3", "1 laps"))
    return seq, ev


def test_s3_retry_once_then_skipped_passes():
    seq, ev = s3_run()
    j = cj.judge(facts("s3", seq, ev))
    assert j["items"]["d_retry_once_then_skipped"] is True and j["items"]["c_continue_line"] == "n/a"
    assert j["verdict"] == "pass", j


@pytest.mark.parametrize("retries,skipped", [(0, True), (2, True), (1, False)])
def test_s3_wrong_retry_count_or_no_skip_fails_d(retries, skipped):
    seq, ev = s3_run(retries, skipped)
    assert cj.judge(facts("s3", seq, ev))["items"]["d_retry_once_then_skipped"] is False


def test_s3_needs_a_gap_on_the_object_line():
    seq, ev = s3_run()
    ev = [(t, c, s, d.replace("line 0 (", "line 1 (")) for t, c, s, d in ev]
    assert cj.judge(facts("s3", seq, ev))["items"]["d_retry_once_then_skipped"] is False



def test_s3_gap_must_reach_the_line_end():
    seq, ev = s3_run()
    ev = [(t, c, s, d.replace("-(0.588, 0.312)", "-(0.400, 0.312)")) for t, c, s, d in ev]
    assert cj.judge(facts("s3", seq, ev))["items"]["d_retry_once_then_skipped"] is False


def test_s3_events_at_the_same_time_are_not_in_order():
    seq, ev = s3_run()
    t_gap = next(t for t, c, _, _ in ev if c == "CLEAN_AVOID_GAP")
    same_gap = [(t_gap if c == "CLEAN_AVOID_RETRY" else t, c, s, d) for t, c, s, d in ev]
    assert cj.judge(facts("s3", seq, same_gap))["items"]["d_retry_once_then_skipped"] is False
    t_retry = next(t for t, c, _, _ in ev if c == "CLEAN_AVOID_RETRY")
    same_retry = [(t_retry if c == "CLEAN_SKIPPED" else t, c, s, d) for t, c, s, d in ev]
    assert cj.judge(facts("s3", seq, same_retry))["items"]["d_retry_once_then_skipped"] is False


# ---- e · f · g ----
def test_no_laps_end_fails_e_and_f_is_not_judged():
    seq, ev = s1_run()
    ev = [e for e in ev if e[1] != "CLEAN_LAPS_END"]
    j = cj.judge(facts("s1", seq, ev))
    assert j["items"]["e_laps_end"] is False and j["items"]["f_no_silent_stand_over_10s"] is None
    assert j["verdict"] == "fail"


def test_silent_stand_over_10_s_fails_f():
    seq, ev = s1_run(stand_s=11.0)
    f = facts("s1", seq, ev)
    assert f["stands_over"] and cj.judge(f)["items"]["f_no_silent_stand_over_10s"] is False


def test_an_event_inside_the_stand_splits_it():
    seq, ev = s1_run(stand_s=11.0)
    t_stop = next(e[0] for e in ev if e[1] == "CLEAN_AVOID_STOP")
    ev = sorted([*ev, (t_stop + 6.0, "BLOCKED_WAIT", "pode3", "waits")], key=lambda e: e[0])
    assert cj.judge(facts("s1", seq, ev))["items"]["f_no_silent_stand_over_10s"] is True


def test_turning_in_place_is_not_standing():
    seq = [(i * 0.05, 0.3, 0.3, 0.2 * i * 0.05) for i in range(400)]  # 0.2 rad/s 20 s
    assert cj.stands(seq, 0.0, 20.0, []) == []
    still = [(i * 0.05, 0.3, 0.3, 0.0) for i in range(400)]
    got = cj.stands(still, 0.0, 20.0, [])
    assert len(got) == 1 and got[0][2] == pytest.approx(19.95, abs=0.1)


def test_clean_stuck_fails_g():
    seq, ev = s1_run(stuck=True)
    assert cj.judge(facts("s1", seq, ev))["items"]["g_clean_stuck_0"] is False


# ---- h 유효 ----
def test_slow_run_is_invalid_exit_5():
    seq, ev = s1_run()
    f = cj.facts_of("s1", seq, ev, [(t, 0.5 * t) for t, *_ in seq], mover(cs.SCENES["s1"].objects[0]),
                    end_why="laps_end", lines=lines(), solid_gap=lambda *a: 0.1)
    j = cj.judge(f)
    assert j["verdict"] == "invalid" and "real-time factor" in j["why"][0] and cj.exit_code(j["verdict"]) == 5


def test_box_off_its_spot_or_bad_end_or_memstop_is_invalid():
    seq, ev = s1_run()
    obj = cs.SCENES["s1"].objects[0]
    assert cj.judge(facts("s1", seq, ev, mov=mover(obj, dx=0.02)))["verdict"] == "invalid"
    f = cj.facts_of("s1", seq, ev, pairs(seq), mover(obj), end_why="interrupted", lines=lines(),
                    solid_gap=lambda *a: 0.1)
    assert cj.judge(f)["verdict"] == "invalid"
    f = cj.facts_of("s1", seq, ev, pairs(seq), mover(obj), end_why="laps_end", memstop=True, lines=lines(),
                    solid_gap=lambda *a: 0.1)
    assert cj.judge(f)["why"] == ["MEMSTOP"]


def test_truth_hole_makes_a_undetermined_exit_5():
    seq, ev = s1_run()
    seq = [s for s in seq if not 3.0 < s[0] < 4.0]
    j = cj.judge(facts("s1", seq, ev))
    assert j["items"]["a_contact_0"] is None and j["verdict"] == "undetermined"
    assert cj.exit_code(j["verdict"]) == 5


def test_old_unnamed_mover_records_count_for_a_single_object():
    obj = cs.SCENES["s2"].objects[0]
    old = [{"t": 1.0, "ev": "place", "name": "rs_cart", "ok": True, "x": 1.413, "y": 0.638},
           {"t": 1.1, "ev": "model", "x": 1.413, "y": 0.638, "z": 0.0}]
    placed, pose, err = cj.object_state(old, obj, single=True)
    assert placed == 1.0 and pose == (1.413, 0.638) and err == 0.0


# ---- 판 폴더 ----
def test_main_reports_tool_error_without_crashing(tmp_path, capsys):
    bad = tmp_path / "cartq_new_1"
    bad.mkdir()
    assert cj.main([str(bad)]) == 5
    out = json.loads(capsys.readouterr().out)
    assert out["verdict"] == "tool_error" and "scene" in out["why"][0]
    run = tmp_path / "s1_1"
    run.mkdir()
    assert cj.main([str(run), "--json", str(tmp_path / "o.json")]) == 5
    assert json.loads((tmp_path / "o.json").read_text())["verdict"] == "tool_error"


# ---- 장면 자리(실제 v7 줄과 지점) ----
@pytest.fixture(scope="module")
def plan_lines():
    from fleet_core import coverage
    from fleet_core.fleet_map import load_fleet_map
    return [(a, b) for a, b, *_ in coverage.make_plan(load_fleet_map("v7")).lines]


def test_scene_lines_match_the_v7_plan(plan_lines):
    for k, want in LINES.items():
        assert [*plan_lines[k][0], *plan_lines[k][1]] == pytest.approx([*want[0], *want[1]])
    for sc in cs.SCENES.values():
        for o in sc.objects:
            a, b = plan_lines[o.line]
            x0, y0, x1, y1 = o.rect()
            assert abs(a[1] - b[1]) < 1e-9 and y0 < a[1] + 0.056 and y1 > a[1] - 0.056  # 몸 띠 안
            assert min(a[0], b[0]) < o.xy[0] < max(a[0], b[0])


def _band_hits(o, plan_lines, half=0.056):
    """물체가 걸리는 줄: 줄 중심에서 half(기본 몸 반폭 0.056) 띠 안."""
    x0, y0, x1, y1 = o.rect()
    return [k for k, (a, b) in enumerate(plan_lines) if abs(a[1] - b[1]) < 1e-9
            and min(a[0], b[0]) - 0.08 <= x1 and x0 <= max(a[0], b[0]) + 0.08
            and y0 < a[1] + half and y1 > a[1] - half]


def test_s1_s3_objects_touch_only_their_own_line_band(plan_lines):
    for name in ("s1", "s3"):
        o = cs.SCENES[name].objects[0]
        assert _band_hits(o, plan_lines) == [o.line], name


def test_new_s1_box_blocks_lines_1_to_3_and_stays_clear_of_lines_0_and_4(plan_lines):
    o = cs.SCENES["s1b"].objects[0]
    assert o.rect() == pytest.approx((0.335, 0.4475, 0.415, 0.5275))
    assert (o.line, o.more_lines) == (2, (1, 3))
    # 몸 띠(반폭 0.056)에는 줄 1 · 2, clean_avoid 감지 원(몸 반지름 0.085 + 칸 반 0.0125)에는 줄 1 · 2 · 3
    assert _band_hits(o, plan_lines) == [1, 2]
    assert _band_hits(o, plan_lines, 0.0975) == [1, 2, 3]
    # 줄 0 · 4는 감지(몸 0.085 + 칸 0.025)에서 확실히 밖: 면과 줄 사이 0.13 m 이상
    x0, y0, x1, y1 = o.rect()
    assert y0 - plan_lines[0][0][1] >= 0.13 and plan_lines[4][0][1] - y1 >= 0.13


def test_only_the_new_s1_may_sit_near_o_in():
    assert {k: sc.near_ok for k, sc in cs.SCENES.items() if sc.near_ok} == {"s1b": ("O_IN",)}
    assert all(set(sc.near_ok) <= set(cs.NON_SHARED) for sc in cs.SCENES.values())


def test_free_spot_beyond_only_in_around_scenes(plan_lines):
    from fleet_core.coverage import FOOTPRINT
    rear = cj.rear_len(FOOTPRINT)
    for sc in cs.SCENES.values():
        if not sc.objects:  # e0(가장자리 틈 고침 판)에는 물체가 없다
            continue
        o = sc.objects[0]
        for k in (o.line, *o.more_lines):
            a, b = plan_lines[k]
            far = o.rect()[2] if b[0] > a[0] else -o.rect()[0]
            end = b[0] if b[0] > a[0] else -b[0]
            assert (far + rear < end) == sc.around, k


def test_objects_and_stop_spots_keep_off_non_shared_nodes(plan_lines):
    for sc in cs.SCENES.values():
        for o in sc.objects:
            x0, y0, x1, y1 = o.rect()
            for k in (o.line, *o.more_lines):
                a, b = plan_lines[k]
                stop = (x0 - 0.25, a[1]) if b[0] > a[0] else (x1 + 0.25, a[1])  # 멈출 자리 쪽 끝(앞 0.25 m)
                for n, p in cs.NON_SHARED.items():
                    if n in sc.near_ok:
                        continue
                    assert cs.rect_point_gap(o.rect(), p) > cs.HOLD_CLEAR_M, (o.name, k, n)
                    assert math.dist(stop, p) > cs.HOLD_CLEAR_M, (o.name, k, n)


# ---- H4(h4ca_judge.combine) ----
H4_ITEMS = {"contact_0_in_meetings": True, "meeting_gap_over_0.034": True, "orders_8_of_8": True,
            "clean_stuck_sum_0": True, "cleaner_o_in_sum_le_274.5": False, "wall_shelf_gap_over_0": True,
            "whole_run_touch_0": True, "all_robots_idle": True, "pode_fsm_deaths_0": True}
DOCK_ITEMS = {"D1 every WORK/OUTBOUND dock comes from its front spot": True, "D2 no dock failure": True,
              "D3 DOCKED at WORK >= 8 and at OUTBOUND >= 8": True}
CLEANER = {"solid_min_gap": 0.02, "truth_max_gap": 0.1, "laps_end": 500.0, "clean_stuck": 0,
           "silent_stands": [{"announced": True}], "keepout_min_gap": 0.03, "keepout_inside_samples": 0,
           "keepout_truth_max_gap": 0.1}


def test_h4_time_item_is_recorded_only_and_good_run_passes():
    import h4ca_judge as hj
    r = hj.combine({"items": H4_ITEMS}, {"cleaner_o_in_s": 120.0}, DOCK_ITEMS, CLEANER)
    assert r["verdict"] == "pass", r
    assert "h4:cleaner_o_in_sum_le_274.5" not in r["items"] and r["record"]["h4:cleaner_o_in_sum_le_274.5"] is False
    assert len([k for k in r["items"] if k.startswith("h4:")]) == 8
    assert {"dock:D1", "dock:D2", "dock:D3"} <= set(r["items"])


@pytest.mark.parametrize("change", [
    ("row", {"cleaner_o_in_s": 191.7}), ("cleaner", {"solid_min_gap": 0.0}), ("cleaner", {"laps_end": None}),
    ("cleaner", {"clean_stuck": 1}), ("h4", {"orders_8_of_8": False}),
    ("cleaner", {"silent_stands": [{"announced": True}, {"announced": False}]}),
    ("dock", {"D2 no dock failure": False})])
def test_h4_each_added_item_can_fail(change):
    import h4ca_judge as hj
    parts = {"h4": dict(H4_ITEMS), "row": {"cleaner_o_in_s": 100.0}, "dock": dict(DOCK_ITEMS), "cleaner": dict(CLEANER)}
    parts[change[0]].update(change[1])
    r = hj.combine({"items": parts["h4"]}, parts["row"], parts["dock"], parts["cleaner"])
    assert r["verdict"] == "fail" and cj.exit_code(r["verdict"]) == 4


def _h4_seq(t0, t1, dt=0.1, moving=()):
    """(t, x, y, yaw), x가 moving 구간에서만 0.1 m/s로 움직인다."""
    out, x, t = [], 0.5, t0
    while t <= t1 + 1e-9:
        if any(a <= t < b for a, b in moving):
            x += 0.1 * dt
        out.append((round(t, 3), x, 0.3, 0.0))
        t += dt
    return out


def test_h4_silent_stand_after_an_announced_wait_is_allowed_but_after_a_send_is_not():
    import h4ca_judge as hj
    seq = _h4_seq(0.0, 60.0, moving=[(0.0, 5.0), (20.0, 25.0)])
    wait = [(5.0, "CLEAN_LINE_WAIT", "pode3", "line 9: Q1 is held by pode1"), (20.0, "CLEAN_SENT", "pode3", "line 9")]
    st = hj.silent_stands(seq, 0.0, 60.0, wait)
    assert [x["last_event"] for x in st] == ["CLEAN_LINE_WAIT", "CLEAN_SENT"]
    assert [x["announced"] for x in st] == [True, False]
    r = hj.combine({"items": H4_ITEMS}, {"cleaner_o_in_s": 100.0}, DOCK_ITEMS, {**CLEANER, "silent_stands": st})
    assert r["verdict"] == "fail" and r["items"]["cleaner:f_no_unannounced_stand_over_10s"] is False
    assert r["record"]["cleaner:silent_stands_over_10s"] == 2


def test_h4_missing_dock_or_o_in_value_is_undetermined():
    import h4ca_judge as hj
    r = hj.combine({"items": H4_ITEMS}, {}, None, CLEANER)
    assert r["verdict"] == "undetermined" and cj.exit_code(r["verdict"]) == 5

def test_objects_can_be_placed_before_the_cleaner_reaches_their_line(plan_lines):
    # 바퀴 시작 자리 P-1, 나가는 길 E-1, 그리고 물체가 막는 첫 줄(바퀴 차례)에 들기 직전 자리(첫 줄이 0이면 그 시작점,
    # 아니면 앞 줄의 끝점) 모두에서 놓을 수 있어야 한다(놓기가 늦어도 막힌 줄 앞에서 놓임)
    for sc in cs.SCENES.values():
        for o in sc.objects:
            first = min(_band_hits(o, plan_lines, 0.0975))
            before = plan_lines[0][0] if first == 0 else plan_lines[first - 1][1]
            for p in ((0.12, 0.103), (0.12, 0.24), before):
                assert math.dist(p, o.xy) > cs.SPAWN_CLEAR, (o.name, p)
            x0, y0, x1, y1 = o.rect()
            assert cs.SPAWN_CLEAR > 0.0844 + math.hypot(x1 - x0, y1 - y0) / 2


# ---- Codex 지적 고침(12-13) ----
def test_c_does_not_count_passing_during_the_go_around_leg():
    # 돌아가는 다리에서만 너머(0.44 + 0.076 = 0.516)를 지나고, 다시 보낸 줄 다리는 0.50에서 끝난다
    seq = path([(0.1375, 0.3125, 1.5), (0.20, 0.3125, 1.0), (0.20, 0.45), (0.56, 0.45), (0.56, 0.3125),
                (0.50, 0.3125, 1.0)])
    t_stop = at_x(seq, 0.20) + 0.2
    t_back = next(t for t, x, *_ in seq if t > t_stop and x <= 0.50 + 1e-9 and t > at_x(seq, 0.56))
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1"),
          (t_stop, "CLEAN_AVOID_STOP", "pode3", "line 0: lethal ahead at (0.360, 0.312), stops at (0.200, 0.312)"),
          (t_stop + 0.5, "CLEAN_AVOID_AROUND", "pode3",
           "line 0: goes around to (0.500, 0.312), skips (0.200, 0.312)-(0.500, 0.312)"),
          (t_back, "CLEAN_SENT", "pode3", "line 0 to clean_line_0, holds []"),
          (t_back + 0.5, "CLEAN_LINE_DONE", "pode3", "line 0 (1/14)"),
          (seq[-1][0], "CLEAN_LAPS_END", "pode3", "1 laps")]
    f = facts("s1", seq, ev)
    assert f["objects"][0]["around"]["passed_beyond"] is False
    assert cj.judge(f)["items"]["c_continue_line"] is False


def test_d_fails_on_a_retry_before_the_gap():
    seq, ev = s3_run(retry_before_gap=True, retries=0)
    assert cj.judge(facts("s3", seq, ev))["items"]["d_retry_once_then_skipped"] is False


def test_d_fails_on_a_duplicate_skipped():
    seq, ev = s3_run(skipped_n=2)
    assert cj.judge(facts("s3", seq, ev))["items"]["d_retry_once_then_skipped"] is False


def test_d_fails_when_skipped_comes_before_the_retry():
    seq, ev = s3_run()
    ev = [(t - 2.0 if c == "CLEAN_SKIPPED" else t, c, s, d) for t, c, s, d in ev]
    assert cj.judge(facts("s3", seq, ev))["items"]["d_retry_once_then_skipped"] is False


def test_a_counts_the_truth_hole_before_the_first_sample_after_placement():
    seq, ev = s1_run()
    late = [s for s in seq if s[0] >= 2.0]  # 놓은 때 1.0 s, 첫 표본 2.0 s
    j = cj.judge(facts("s1", late, ev))
    assert j["items"]["a_contact_0"] is None and j["verdict"] == "undetermined"


def test_a_compares_the_unrounded_truth_gap():
    seq, ev = s1_run()
    hole = [s for s in seq if not 3.0 < s[0] < 3.45]
    hole = [(t + 0.0004 if t >= 3.45 else t, *rest) for t, *rest in hole]
    f = facts("s1", hole, ev)
    assert f["truth_max_gap"] > cj.TRUTH_GAP_S and round(f["truth_max_gap"], 3) <= cj.TRUTH_GAP_S
    assert cj.judge(f)["items"]["a_contact_0"] is None


# ---- 띠 반폭 판(12-13 14:30): 환경 변수가 없으면 12-13 판 그대로 ----
def test_scene_env_adds_only_the_detour_half_and_the_gui():
    base_params, base_args = cs.apply_env({})
    assert base_params == {"clean_avoid": "true", "clean_edge_every": "1",
                           "clean_edge_corner_radius_m": "0.12", "clean_max_laps": "1"}
    assert "gui:=false" in base_args and "rviz:=none" in base_args
    params, args = cs.apply_env({"CA_DETOUR_HALF": "0.115"})
    assert params == {**base_params, "clean_avoid_detour_half_m": "0.115"} and args == base_args
    for good in ("0", "1", "0.2", "10.5", "999.999999", "0.000001"):
        assert cs.apply_env({"CA_DETOUR_HALF": good})[0]["clean_avoid_detour_half_m"] == good
    params, args = cs.apply_env({"CA_GUI": "1"})
    assert params == base_params
    assert [a for a in args if a not in base_args] == ["gui:=true", "rviz:=pode3"]
    assert len(args) == len(base_args)
    # 평범한 소수만: sed 뒤 grep(확장 정규식)과 YAML이 같은 수로 읽는 꼴
    for bad in ("x", "-0.1", "nan", "+0.115", "1e-1", ".115", "0.115 ", "08", "010", "00.115",
                "1000", "0." + "0" * 400 + "1", "1" + "0" * 400, "0.1234567"):
        with pytest.raises(ValueError):
            cs.apply_env({"CA_DETOUR_HALF": bad})


def test_scene_env_base_ignores_the_env_the_module_was_loaded_with(monkeypatch):
    import importlib
    monkeypatch.setenv("CA_DETOUR_HALF", "0.115")
    monkeypatch.setenv("CA_GUI", "1")
    loaded = importlib.reload(cs)
    try:
        assert loaded.PARAMS["clean_avoid_detour_half_m"] == "0.115"
        params, args = loaded.apply_env({})
        assert "clean_avoid_detour_half_m" not in params
        assert "gui:=false" in args and "rviz:=none" in args
    finally:
        monkeypatch.delenv("CA_DETOUR_HALF")
        monkeypatch.delenv("CA_GUI")
        importlib.reload(cs)


# ---- 새 S1(s1b, 12-13 14:45 지시): 상자 하나가 줄 1 · 2 · 3을 막는다 ----
def _leg(k, stop_at, back, side_y, hold=1.0):
    """줄 k: 시작에서 멈추고 side_y로 돌아 복귀점 back에서 같은 줄을 끝까지 잇는다. (점들, 사건 만들기)."""
    a, b = LINES[k]
    return [(a[0], a[1], hold), (a[0], side_y), (back, side_y), (back, a[1], 0.5), (b[0], b[1], 0.5)]


def s1b_run(skip=(), no_resend=(), stop_late=()):
    """줄 1(서) → 2(동) → 3(서). 줄마다 시작에서 멈추고 돌아 복귀점에서 다시 보내고 끝낸다."""
    plan = {1: (0.212, 0.33), 2: (0.563, 0.37), 3: (0.212, 0.66)}
    pts, marks = [(0.5875, 0.3125, 1.0)], []
    for k in (1, 2, 3):
        a, b = LINES[k]
        back, side = plan[k]
        start = len(pts)
        pts += _leg(k, a, back, side)
        marks.append((k, start))
    seq = path(pts)
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1, 14 lines (0 gaps)")]
    t_end = seq[-1][0]
    for k in (1, 2, 3):
        a, b = LINES[k]
        back = plan[k][0]
        t_a = next(t for t, x, y, _ in seq if abs(x - a[0]) < 1e-6 and abs(y - a[1]) < 1e-6)
        ev += [(t_a, "CLEAN_SENT", "pode3", f"line {k} to clean_line_{k}, holds []")]
        if k in skip:
            continue
        lx = 0.415 if b[0] < a[0] else 0.335
        ev += [(t_a + 0.3 if k not in stop_late else t_end - 0.5, "CLEAN_AVOID_STOP", "pode3",
                f"line {k}: lethal ahead at ({lx:.3f}, {a[1]:.3f}), stops at ({a[0]:.3f}, {a[1]:.3f})"),
               (t_a + 0.6, "CLEAN_AVOID_AROUND", "pode3",
                f"line {k}: goes around to ({back:.3f}, {a[1]:.3f}), skips ({a[0]:.3f}, {a[1]:.3f})-"
                f"({back:.3f}, {a[1]:.3f})"),
               (t_a + 0.6, "CLEAN_SENT", "pode3", f"detour {k} to clean_detour_{k}, holds []")]
        t_back = next(t for t, x, y, _ in seq if t > t_a + 0.6 and abs(x - back) < 1e-6 and abs(y - a[1]) < 1e-6)
        if k not in no_resend:
            ev.append((t_back, "CLEAN_SENT", "pode3", f"line {k} to clean_line_{k}, holds []"))
        t_done = next(t for t, x, y, _ in seq if t > t_back and abs(x - b[0]) < 1e-6 and abs(y - b[1]) < 1e-6)
        ev.append((t_done, "CLEAN_LINE_DONE", "pode3", f"line {k} ({k}/14)"))
    ev += [(t_end, "CLEAN_LAP_DONE", "pode3", "lap 1"), (t_end, "CLEAN_LAPS_END", "pode3", "1 laps")]
    return seq, sorted(ev, key=lambda e: e[0])


def test_new_s1_good_run_passes_on_all_three_lines():
    seq, ev = s1b_run()
    f = facts("s1b", seq, ev)
    r = cj.judge(f)
    assert r["verdict"] == "pass", r
    o = f["objects"][0]
    assert o["line"] == 2 and sorted(o["more"]) == ["1", "3"]
    assert all(x["around"]["passed_beyond"] for x in o["more"].values()) and o["around"]["passed_beyond"]


@pytest.mark.parametrize("k", [1, 2, 3])
def test_new_s1_each_blocked_line_must_stop_and_continue(k):
    seq, ev = s1b_run(skip=(k,))
    r = cj.judge(facts("s1b", seq, ev))
    assert r["verdict"] == "fail" and r["items"]["b_stop_before"] is False and r["items"]["c_continue_line"] is False
    seq, ev = s1b_run(no_resend=(k,))
    r = cj.judge(facts("s1b", seq, ev))
    assert r["verdict"] == "fail" and r["items"]["b_stop_before"] is True and r["items"]["c_continue_line"] is False


# ---- i 청소 로봇 몸이 금지 구역에 들어간 일 0(참 자세 + keepout 지도의 금지 구역, 넓히지 않은 꼴) ----
@pytest.fixture(scope="module")
def keepout():
    return cj.keepout_gaps_fn()


def test_keepout_rects_are_the_unpadded_v7_zones_and_the_bay_dividers(keepout):
    assert sorted(keepout.rects) == sorted([(0.5, 0.794, 1.574, 0.98), (1.574, 0.77, 1.98, 0.98),
                                            (0.0, 0.765, 0.5, 0.98), (1.78, 0.395, 1.98, 0.63),
                                            (0.19, 0.0, 0.31, 0.2), (0.45, 0.0, 0.57, 0.2)])
    assert sorted(keepout.rects[i] for i in keepout.extra) == [(0.19, 0.0, 0.31, 0.2), (0.45, 0.0, 0.57, 0.2)]
    assert keepout.home == ((0.12, 0.103), (0.12, 0.24))  # P-1, E-1
    # 줄 4(y 0.6625)를 동쪽으로 가는 몸은 OUT_DOCK(y 0.765)에 닿지 않는다(0.765 − 0.6625 − 0.056 = 0.0465)
    assert min(keepout(0.30, 0.6625, 0.0)) == pytest.approx(0.0465, abs=1e-3)
    assert min(keepout(0.30, 0.72, 0.0)) == 0.0


def test_new_s1_good_run_keeps_off_the_keepout_and_records_each_go_around_leg(keepout):
    seq, ev = s1b_run()
    f = facts("s1b", seq, ev, keepout=keepout)
    r = cj.judge(f)
    assert r["verdict"] == "pass" and r["items"]["i_keepout_body_0"] is True, r
    assert f["keepout_inside_samples"] == 0 and f["keepout_min_gap"] > 0
    assert len(f["around_legs"]) == 3 and all(x["min_gap"] > 0 and x["samples"] > 0 for x in f["around_legs"])


def test_body_in_a_keepout_zone_fails_i(keepout):
    seq, ev = s1b_run()
    t = seq[-1][0]
    seq = seq + [(t + 0.05, 0.30, 0.72, 0.0)]  # 몸 앞 · 옆이 OUT_DOCK(y 0.765 ~)에 든다
    r = cj.judge(facts("s1b", seq, ev, keepout=keepout))
    assert r["verdict"] == "fail" and r["items"]["i_keepout_body_0"] is False


def _corner(seq, x, y=0.224, n=40):
    """seq 끝에 몸 모서리가 주차 칸 사이 사각형에 드는 자세(yaw 90도) n개. x 0.155면 P-1 옆(0.19, 0 ~ 0.31, 0.2)에
    12-13 판의 꼴로 든다."""
    t = seq[-1][0]
    return seq + [(t + 0.05 * i, x, y, math.radians(90)) for i in range(1, n + 1)]


def test_home_bay_corner_over_the_bay_divider_is_recorded_not_counted(keepout):
    seq, ev = s1b_run()
    f = facts("s1b", _corner(seq, 0.155), ev, keepout=keepout)
    assert f["keepout_inside_samples"] == 0 and f["keepout_home_bay_samples"] == 40
    assert 0.0 < f["keepout_home_bay_max_depth"] < 0.03
    assert f["keepout_min_gap"] == 0.0 and f["keepout_min_gap_off_home"] > 0.0
    assert cj.judge(f)["items"]["i_keepout_body_0"] is True


def test_a_bay_divider_away_from_the_home_bay_fails_i(keepout):
    seq, ev = s1b_run()
    f = facts("s1b", _corner(seq, 0.42), ev, keepout=keepout)  # (0.45, 0 ~ 0.57, 0.2)에 든다, P-1 ~ E-1에서 0.30 m
    assert f["keepout_inside_samples"] == 40 and f["keepout_home_bay_samples"] == 0
    assert f["keepout_first_inside"][3] == [[0.45, 0.0, 0.57, 0.2]]
    assert cj.judge(f)["items"]["i_keepout_body_0"] is False


def test_home_bay_exception_covers_only_the_bay_dividers():
    class Near:  # P-1 옆이지만 keepout_extra가 아닌 사각형에 든다고 하는 가짜
        rects, extra, home = [(0.19, 0.0, 0.31, 0.2)], frozenset(), ((0.12, 0.103), (0.12, 0.24))

        def __call__(self, x, y, yaw):
            return [0.0 if y < 0.25 and x < 0.2 else 0.1]
    seq, ev = s1b_run()
    f = facts("s1b", _corner(seq, 0.155), ev, keepout=Near())
    assert f["keepout_inside_samples"] == 40 and cj.judge(f)["items"]["i_keepout_body_0"] is False


def test_i_is_undetermined_with_a_truth_hole_after_the_lap_start(keepout):
    seq, ev = s1b_run()
    seq = [s for s in seq if not 5.0 < s[0] < 6.0]
    r = cj.judge(facts("s1b", seq, ev, keepout=keepout))
    assert r["items"]["i_keepout_body_0"] is None and r["verdict"] == "undetermined"


def test_h4_keepout_item_fails_or_is_undetermined():
    import h4ca_judge as hj
    for change, want in (({"keepout_inside_samples": 3}, "fail"), ({"keepout_min_gap": None}, "undetermined"),
                         ({"keepout_truth_max_gap": 0.6}, "undetermined")):
        r = hj.combine({"items": H4_ITEMS}, {"cleaner_o_in_s": 100.0}, DOCK_ITEMS, {**CLEANER, **change})
        assert r["verdict"] == want and r["items"]["cleaner:i_keepout_body_0"] is not True, change



# ---- Codex 지적 고침(12-13 15시, f77e191da 검토) ----
def test_go_around_leg_record_spans_the_leg_past_its_own_detour_send(keepout):
    seq, ev = s1b_run()
    f = facts("s1b", seq, ev, keepout=keepout)
    sent = sorted(t for t, c, _, d in ev if c == "CLEAN_SENT" and d.startswith("line "))
    for leg in f["around_legs"]:
        # 다리는 다시 보낸 줄(CLEAN_SENT line k)에서 끝나고, 그 사이 옆으로 도는 표본이 다 든다
        assert leg["to"] in [round(t, 2) for t in sent] and leg["samples"] > 40, leg
        assert leg["min_gap"] is not None and leg["min_gap"] > 0


def test_truth_ending_before_the_mover_end_leaves_a_and_i_undetermined(keepout):
    seq, ev = s1b_run()
    obj = cs.SCENES["s1b"].objects[0]
    end = seq[-1][0]
    r = cj.judge(facts("s1b", seq, ev, mov=mover(obj, end_t=end), keepout=keepout))
    assert r["verdict"] == "pass", r
    r = cj.judge(facts("s1b", seq, ev, mov=mover(obj, end_t=end + 2.0), keepout=keepout))
    assert r["items"]["i_keepout_body_0"] is None and r["items"]["a_contact_0"] is None
    assert r["verdict"] == "undetermined"


def test_a_stop_logged_after_the_go_around_does_not_count_for_c():
    seq, ev = s1b_run(stop_late=(2,))
    f = facts("s1b", seq, ev)
    r = cj.judge(f)
    assert r["items"]["c_continue_line"] is False and f["objects"][0]["around"] is None


def test_stop_time_is_compared_unrounded():
    seq, ev = s1b_run()
    ev = [(e[0] + 0.0004, *e[1:]) if e[1] == "CLEAN_AVOID_STOP" else e for e in ev]
    f = facts("s1b", seq, ev)
    stop_t = min(e[0] for e in ev if e[1] == "CLEAN_AVOID_STOP" and e[3].startswith("line 1:"))
    assert f["objects"][0]["more"]["1"]["stop"]["t"] == stop_t


def test_centre_in_the_nav2_keepout_mask_is_recorded(keepout):
    assert keepout.mask_closed(0.30, 0.72) and not keepout.mask_closed(0.30, 0.6625)
    assert keepout.mask_closed(0.25, 0.10)  # 주차 칸 사이(넓히지 않음)
    # 연속 사각형(EXPRESS 0.794 − 0.06 = 0.734) 밖이어도 그 경계가 걸친 0.01 m 칸은 지도에서 막혀 있다(Codex 12-13 15:18)
    assert keepout.mask_closed(1.0, 0.732) and not keepout.mask_closed(1.0, 0.725)
    seq, ev = s1b_run()
    f = facts("s1b", seq, ev, keepout=keepout)
    assert f["keepout_mask_centre_samples"] == 0
    t = seq[-1][0]
    f = facts("s1b", seq + [(t + 0.05, 0.30, 0.72, 0.0)], ev, keepout=keepout)
    assert f["keepout_mask_centre_samples"] == 1



def _s1_boundary(stop_t, around_dt=None, contact=True):
    """s1(줄 0, 상자 x 0.36 ~): 3.004에 앞면 틈 0.005, 3.008에 닿는다(contact). STOP을 stop_t에, AROUND를 stop_t + around_dt에."""
    seq = path([(0.1375, 0.3125, 1.0), (0.30, 0.3125)])
    t = seq[-1][0]
    seq = [s for s in seq if s[0] < 3.0] + [(3.004, 0.315, 0.3125, 0.0)]
    seq += [(3.008, 0.325 if contact else 0.315, 0.3125, 0.0)] + [(3.008 + 0.05 * i, 0.315, 0.3125, 0.0) for i in range(1, 20)]
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1"), (0.5, "CLEAN_SENT", "pode3", "line 0 to clean_line_0, holds []"),
          (stop_t, "CLEAN_AVOID_STOP", "pode3", "line 0: lethal ahead at (0.360, 0.312), stops at (0.315, 0.312)")]
    if around_dt is not None:
        ev.append((stop_t + around_dt, "CLEAN_AVOID_AROUND", "pode3",
                   "line 0: goes around to (0.550, 0.312), skips (0.315, 0.312)-(0.550, 0.312)"))
    return seq, sorted(ev, key=lambda e: e[0])


def test_b_orders_stop_and_first_contact_unrounded():
    # STOP 3.0055 < 접촉 3.008: 둘째 자리로 반올림하면 3.01 >= 3.008이 되어 뒤집힌다
    seq, ev = _s1_boundary(3.0055)
    f = facts("s1", seq, ev)
    assert f["objects"][0]["first_contact"] == 3.008
    assert cj.judge(f)["items"]["b_stop_before"] is True
    seq, ev = _s1_boundary(3.0085)  # 접촉 뒤 STOP
    assert cj.judge(facts("s1", seq, ev))["items"]["b_stop_before"] is False


def test_c_counts_an_around_at_the_same_time_but_not_just_before_the_stop():
    # 둘 다 둘째 자리 반올림이 같은 구간(5.00): AROUND 5.0011 < STOP 5.0049는 세지 않고, 같은 시각은 센다
    seq, ev = _s1_boundary(5.0049, around_dt=-0.0038, contact=False)
    assert cj.facts_of("s1", seq, ev, pairs(seq), mover(cs.SCENES["s1"].objects[0]), end_why="laps_end", lines=lines(),
                       solid_gap=lambda x, y, yaw: 0.1, keepout=FarKeepout())["objects"][0]["around"] is None
    seq, ev = _s1_boundary(5.0049, around_dt=0.0, contact=False)
    f = facts("s1", seq, ev)
    assert f["objects"][0]["around"] is not None and f["objects"][0]["around"]["t"] == 5.0049



def test_amcl_record_matches_only_on_z_hit_and_z_rand(tmp_path):
    import ca_amcl_params as ap
    nav = tmp_path / "nav2_params.yaml"
    nav.write_text("amcl:\n  ros__parameters:\n    z_hit: 0.5\n    z_rand: 0.5\n    max_beams: 60\n"
                   "    laser_max_range: 100.0\n    update_min_d: 0.15\n    update_min_a: 0.1\n", encoding="utf-8")
    real = ap.expected_from(nav)
    assert real == {"z_hit": 0.5, "z_rand": 0.5, "max_beams": 60, "laser_max_range": 100.0,
                    "update_min_d": 0.15, "update_min_a": 0.1}
    assert ap.compare(dict(real), real) == (True, {})
    # 옛 SIM_AMCL(12-13 보기 판까지): z_hit 0.95 · z_rand 0.05 → 다름
    old = {"z_hit": 0.95, "z_rand": 0.05, "max_beams": 120, "laser_max_range": 12.0, "update_min_d": 0.05, "update_min_a": 0.05}
    match, differ = ap.compare(old, real)
    assert match is False and differ["z_hit"] == [0.95, 0.5] and set(differ) == set(ap.KEYS)
    # 빔 수 등만 다르면 기록만 하고 match는 참
    match, differ = ap.compare(dict(real, max_beams=120), real)
    assert match is True and differ == {"max_beams": [120, 60]}
    assert ap.compare(dict(real, z_rand=0.5000000001), real)[0] is True
    assert ap.compare(None, real) == (None, {})



def _real6():
    return {"z_hit": 0.5, "z_rand": 0.5, "max_beams": 60, "laser_max_range": 100.0, "update_min_d": 0.15, "update_min_a": 0.1}


def test_amcl_not_set_counts_as_not_read_not_as_a_match():
    # Codex 12-13 15:28: Jazzy parameter_value_to_python은 NOT_SET을 None으로 준다
    import ca_amcl_params as ap
    real = _real6()
    assert ap.compare(dict(real, z_rand=None), real)[0] is None
    assert ap.compare(dict(real, z_hit=None), dict(real, z_hit=None))[0] is None
    assert ap.compare(dict(real, max_beams=None), real)[0] is True


def test_amcl_reference_must_hold_the_named_real_values():
    # 기준 YAML 자체가 옛 값이면 시뮬과 기준이 같이 바뀌어 거짓 일치가 된다(Codex 12-13 15:28)
    import ca_amcl_params as ap
    old = dict(_real6(), z_hit=0.95, z_rand=0.05)
    match, differ = ap.compare(dict(old), old)
    assert match is False and differ == {"z_hit": [0.95, 0.5], "z_rand": [0.05, 0.5]}
    assert ap.NAMED == {"z_hit": 0.5, "z_rand": 0.5}


def test_amcl_status_of_a_run_folder(tmp_path):
    import json as js
    import ca_amcl_params as ap
    f = tmp_path / "amcl_params.json"
    assert ap.status(f) == "unread"
    f.write_text("{bad", encoding="utf-8")
    assert ap.status(f) == "unread"
    for match, want in ((True, "match"), (False, "differ"), (None, "unread")):
        f.write_text(js.dumps({"match": match}), encoding="utf-8")
        assert ap.status(f) == want
    assert ap.main(["--status", str(f)]) == 4



def test_box_seen_in_place_before_the_first_ok_place_counts_as_placed():
    # 12-13 s1b_1: 첫 create가 5 s 안에 답하지 않아 ok false로 적혔지만 상자는 9.756에 제자리에 생겼다. 다시 놓기(62.75)는
    # Gazebo가 이미 있는 이름이라 만들지 않았는데도 참을 돌려주었다. 놓인 시각은 상자를 처음 본 때여야 한다
    seq, ev = s1b_run()
    box = cs.SCENES["s1b"].objects[0]
    t_late = seq[-1][0] - 1.0
    mov = [{"t": 0.05, "ev": "place", "name": box.name, "ok": False, "x": box.xy[0], "y": box.xy[1]},
           {"t": 0.054, "ev": "model", "name": box.name, "x": box.xy[0], "y": box.xy[1], "z": 0.0},
           {"t": t_late, "ev": "place", "name": box.name, "ok": True, "x": box.xy[0], "y": box.xy[1]},
           {"ev": "end", "why": "laps_end"}]
    f = facts("s1b", seq, ev, mov)
    assert f["objects"][0]["placed"] == 0.05  # 첫 놓기 요청(상자를 본 증거가 있으므로)
    r = cj.judge(f)
    assert r["verdict"] == "pass", r


def test_a_late_model_record_does_not_move_placed_after_the_ok_place():
    box = cs.SCENES["s1b"].objects[0]
    mov = [{"t": 1.0, "ev": "place", "name": box.name, "ok": True, "x": box.xy[0], "y": box.xy[1]},
           {"t": 3.4, "ev": "model", "name": box.name, "x": box.xy[0], "y": box.xy[1], "z": 0.0}]
    assert cj.object_state(mov, box, True)[0] == 1.0



def test_contact_while_the_create_call_blocks_counts():
    # Codex 12-13 15:38: create 답을 기다리는 동안(최대 5 s) mover는 model을 적지 못한다. 그 사이 닿았다 떨어지면
    # 첫 model 기록부터 보는 판정은 놓친다. 놓인 시각은 상자가 있었다는 증거가 있을 때 첫 놓기 요청 시각이다
    seq, ev = s1_run(contact=True)
    box = cs.SCENES["s1"].objects[0]
    t_touch = at_x(seq, 0.36)
    mov = [{"t": 0.05, "ev": "place", "name": box.name, "ok": False, "x": box.xy[0], "y": box.xy[1]},
           {"t": t_touch + 2.0, "ev": "model", "name": box.name, "x": box.xy[0], "y": box.xy[1], "z": 0.0},
           {"ev": "end", "why": "laps_end"}]
    f = facts("s1", seq, ev, mov)
    assert f["objects"][0]["placed"] == 0.05
    assert cj.judge(f)["items"]["a_contact_0"] is False


def test_a_failed_create_with_no_box_seen_is_not_placed():
    box = cs.SCENES["s1"].objects[0]
    mov = [{"t": 0.05, "ev": "place", "name": box.name, "ok": False, "x": box.xy[0], "y": box.xy[1]}]
    assert cj.object_state(mov, box, True)[0] is None



def test_a_truly_failed_first_try_does_not_own_the_time_before_the_retry():
    # Codex 12-13 15:41: 첫 시도가 정말 실패하고(모델 기록 없음) 한참 뒤 다시 놓아 성공했으면, 그 사이 로봇이 그 자리를
    # 지난 것은 상자와 닿은 것이 아니다. 놓인 시각은 첫 모델 기록 직전의 놓기 요청이다
    seq, ev = s1_run(contact=True)
    box = cs.SCENES["s1"].objects[0]
    t_retry = at_x(seq, 0.36) + 2.0
    mov = [{"t": 0.05, "ev": "place", "name": box.name, "ok": False, "x": box.xy[0], "y": box.xy[1]},
           {"t": t_retry, "ev": "place", "name": box.name, "ok": True, "x": box.xy[0], "y": box.xy[1]},
           {"t": t_retry, "ev": "model", "name": box.name, "x": box.xy[0], "y": box.xy[1], "z": 0.0},
           {"ev": "end", "why": "laps_end"}]
    f = facts("s1", seq, ev, mov)
    assert f["objects"][0]["placed"] == t_retry
    assert cj.judge(f)["items"]["a_contact_0"] is True


# ---- 건너뛰기 모드(사용자 12-13 18:30 지시 A2: 기본 띠 0.185, c는 기록만, 건너뛴 구간은 바퀴 끝에 다시 시도) ----
def s1_skip_run(retries=1, skipped_n=1, skipped_before_retry=False, span_text=None, sent=True):
    """S1: 줄 0 상자 앞에서 멈추고 돌아가는 다리가 거절되어 남은 줄을 건너뛴다(GAP), 바퀴 끝에 다시 시도.
    sent: 다시 시도 줄(번호 14 = 계획 줄 수)을 보낸 CLEAN_SENT를 RETRY 뒤에 넣는다."""
    seq = path([(0.1375, 0.3125, 1.0), (0.20, 0.3125, 2.0), (0.20, 0.45, 2.0)])
    t_stop = at_x(seq, 0.20) + 0.2
    span = span_text or "line 0 (0.200, 0.312)-(0.588, 0.312)"
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1"),
          (t_stop, "CLEAN_AVOID_STOP", "pode3", "line 0: lethal ahead at (0.380, 0.312), stops at (0.200, 0.312)"),
          (t_stop + 0.2, "CLEAN_AVOID_GAP", "pode3",
           f"{span}, 0.39 m: the go-around leg is refused: the detour strip touches the keepout (0.19, 0.0, 0.31, 0.2), "
           "retries at the end of the lap")]
    t = seq[-1][0] - 1.0
    for i in range(retries):
        ev.append((t + 0.1 * i, "CLEAN_AVOID_RETRY", "pode3", f"{span}: tries again at the end of the lap"))
    if sent and retries:
        ev.append((t + 0.3, "CLEAN_SENT", "pode3", "line 14 to clean_line_14, holds []"))
    for i in range(skipped_n):
        ts = t_stop + 0.3 if skipped_before_retry else t + 0.5 + 0.1 * i
        ev.append((ts, "CLEAN_SKIPPED", "pode3", f"{span}: still blocked"))
    ev.append((seq[-1][0], "CLEAN_LAPS_END", "pode3", "1 laps"))
    return seq, sorted(ev, key=lambda e: e[0])


def test_skip_mode_refused_detour_retried_once_then_skipped_passes():
    seq, ev = s1_skip_run()
    j = cj.judge(facts("s1", seq, ev), "skip")
    assert j["verdict"] == "pass", j
    assert j["mode"] == "skip" and set(j["items"]) == set(cj.SKIP_ITEMS)
    assert j["items"]["d_gaps_retried"] is True
    # c는 판정에 들지 않고 기록에만(돌아가지 않았으니 못 이음)
    assert j["record"]["c_continue_line"] is False and j["record"]["spans"] == 1
    # 같은 판을 돌아가기 모드로 보면 c로 불합격(두 모드가 다르게 본다)
    assert cj.judge(facts("s1", seq, ev))["verdict"] == "fail"


def test_skip_mode_retry_that_cleans_the_span_needs_no_skipped():
    seq, ev = s1_skip_run(skipped_n=0)
    assert cj.judge(facts("s1", seq, ev), "skip")["items"]["d_gaps_retried"] is True


@pytest.mark.parametrize("kw", [dict(retries=0), dict(retries=2), dict(skipped_n=2), dict(skipped_before_retry=True)])
def test_skip_mode_wrong_retry_or_skipped_fails_d(kw):
    seq, ev = s1_skip_run(**kw)
    j = cj.judge(facts("s1", seq, ev), "skip")
    assert j["items"]["d_gaps_retried"] is False and j["verdict"] == "fail"


def test_skip_mode_unreadable_span_text_fails_d():
    seq, ev = s1_skip_run()
    ev = [(t, c, s, "line 0 somewhere" if c == "CLEAN_AVOID_RETRY" else d) for t, c, s, d in ev]
    assert cj.judge(facts("s1", seq, ev), "skip")["items"]["d_gaps_retried"] is False


def test_skip_mode_around_run_passes_and_records_c():
    seq, ev = s1_run(beyond=False)  # 돌아갔지만 너머에서 줄을 잇지 못함: 돌아가기 모드는 c로 불합격
    assert cj.judge(facts("s1", seq, ev))["verdict"] == "fail"
    j = cj.judge(facts("s1", seq, ev), "skip")
    assert j["verdict"] == "pass", j
    assert j["record"]["c_continue_line"] is False and j["items"]["d_gaps_retried"] is True


def test_skip_mode_keeps_a_b_and_the_other_items():
    seq, ev = s1_run(contact=True)
    j = cj.judge(facts("s1", seq, ev), "skip")
    assert j["items"]["a_contact_0"] is False and j["items"]["b_stop_before"] is False and j["verdict"] == "fail"
    seq, ev = s1_run(stuck=True)
    assert cj.judge(facts("s1", seq, ev), "skip")["items"]["g_clean_stuck_0"] is False


def _with_retry_send(ev):
    t = next(t for t, c, _, _ in ev if c == "CLEAN_AVOID_RETRY")
    return sorted(ev + [(t + 0.05, "CLEAN_SENT", "pode3", "line 14 to clean_line_14, holds []")], key=lambda e: e[0])


def test_skip_mode_s3_uses_the_same_d_and_records_the_old_one():
    seq, ev = s3_run()
    j = cj.judge(facts("s3", seq, _with_retry_send(ev)), "skip")
    assert j["items"]["d_gaps_retried"] is True and j["verdict"] == "pass", j
    assert j["record"]["d_old"] is True
    # 옛 d는 다시 시도 뒤 SKIPPED가 꼭 있어야 했다. 사용자 A2 문구(다시 시도)는 SKIPPED를 요구하지 않는다
    seq, ev = s3_run(skipped=False)
    j = cj.judge(facts("s3", seq, _with_retry_send(ev)), "skip")
    assert j["items"]["d_gaps_retried"] is True and j["record"]["d_old"] is False


def test_skip_mode_a_retry_never_sent_fails_d():
    seq, ev = s1_skip_run(sent=False)
    j = cj.judge(facts("s1", seq, ev), "skip")
    assert j["items"]["d_gaps_retried"] is False and j["record"]["retry_sends"] == []
    # 계획 줄 번호(14 미만)를 보낸 것은 다시 시도 줄로 세지 않는다
    t = next(t for t, c, _, _ in ev if c == "CLEAN_AVOID_RETRY")
    ev2 = sorted(ev + [(t + 0.2, "CLEAN_SENT", "pode3", "line 3 to clean_line_3, holds []")], key=lambda e: e[0])
    assert cj.judge(facts("s1", seq, ev2), "skip")["items"]["d_gaps_retried"] is False
    # 보낸 것이 RETRY 앞이면 세지 않는다
    ev3 = sorted(ev + [(t - 0.5, "CLEAN_SENT", "pode3", "line 14 to clean_line_14, holds []")], key=lambda e: e[0])
    assert cj.judge(facts("s1", seq, ev3), "skip")["items"]["d_gaps_retried"] is False


def test_unknown_mode_is_refused_and_main_reads_the_env(tmp_path, monkeypatch):
    seq, ev = s1_skip_run()
    with pytest.raises(ValueError):
        cj.judge(facts("s1", seq, ev), "skp")
    monkeypatch.setenv("CA_JUDGE_MODE", "skip")
    run = tmp_path / "s1_1"
    run.mkdir()
    assert cj.main([str(run), "--json", str(tmp_path / "j.json")]) == 5  # bag 없음: 도구 오류
    out = json.loads((tmp_path / "j.json").read_text(encoding="utf-8"))
    assert out["mode"] == "skip" and out["verdict"] == "tool_error"


PATH_AROUND = "line 0: goes around to (0.550, 0.312) along the planned path (23 points), skips"


def _path_text(ev):
    return [(t, c, r, d.replace("line 0: goes around to (0.550, 0.312), skips", PATH_AROUND)
             if c == "CLEAN_AVOID_AROUND" else d) for t, c, r, d in ev]


def test_around_re_reads_the_planned_path_text():
    assert cj.ev_line(PATH_AROUND + " (0.200, 0.312)-(0.550, 0.312)", cj.AROUND_RE)[0] == 0


def test_path_mode_judges_c_and_keeps_the_skip_items():
    seq, ev = s1_run()
    j = cj.judge(facts("s1", seq, _path_text(ev)), "path")
    assert j["mode"] == "path" and set(j["items"]) == set(cj.PATH_ITEMS), j
    assert j["items"]["c_continue_line"] is True and j["verdict"] == "pass", j
    assert "c_continue_line" not in j["record"] and j["record"]["d_old"] == "n/a"
    seq, ev = s1_run(beyond=False)
    j = cj.judge(facts("s1", seq, _path_text(ev)), "path")
    assert j["items"]["c_continue_line"] is False and j["verdict"] == "fail"
    # 건너뛰기 모드는 같은 판을 c 기록만으로 합격시킨다
    assert cj.judge(facts("s1", seq, _path_text(ev)), "skip")["verdict"] == "pass"


def test_path_mode_fails_c_when_the_go_around_is_refused():
    seq, ev = s1_skip_run()
    j = cj.judge(facts("s1", seq, ev), "path")
    assert j["items"]["c_continue_line"] is False and j["items"]["d_gaps_retried"] is True and j["verdict"] == "fail"


def test_path_mode_s3_has_no_c():
    seq, ev = s3_run()
    j = cj.judge(facts("s3", seq, _with_retry_send(ev)), "path")
    assert j["items"]["c_continue_line"] == "n/a" and j["verdict"] == "pass", j


def test_scene_env_turns_on_the_path_check_only_with_1():
    base_params, base_args = cs.apply_env({})
    params, args = cs.apply_env({"CA_PATH_CHECK": "1"})
    assert params == {**base_params, "clean_avoid_path_check": "true"} and args == base_args
    assert cs.apply_env({"CA_PATH_CHECK": "0"})[0] == base_params
    assert cs.apply_env({"CA_PATH_CHECK": ""})[0] == base_params
    for bad in ("true", "yes", "2", " 1"):
        with pytest.raises(ValueError):
            cs.apply_env({"CA_PATH_CHECK": bad})



# ---- 길 검사 기록(12-13 B3, 판정 아님) ----
def test_plan_waits_pair_each_ask_with_the_next_decision_on_its_line():
    mine = [(10.0, "CLEAN_AVOID_STOP", "pode3", "line 1: lethal ahead at (0.400, 0.412), stops at (0.200, 0.412)"),
            (11.1, "CLEAN_AVOID_PLAN", "pode3", "line 1: asks the planner for a path to (0.600, 0.412), stands still up to 2 s"),
            (11.4, "CLEAN_AVOID_GAP", "pode3", "line 12 (0.1, 0.9)-(0.2, 0.9), 0.10 m: x, retries at the end of the lap"),
            (11.6, "CLEAN_AVOID_AROUND", "pode3", "line 1: goes around to (0.600, 0.412) along the planned path (40 points), "
                                                 "skips (0.200, 0.412)-(0.600, 0.412)"),
            (20.0, "CLEAN_AVOID_PLAN", "pode3", "line 6: asks the planner for a path to (1.560, 0.637), stands still up to 2 s"),
            (22.1, "CLEAN_AVOID_GAP", "pode3", "line 6 (1.180, 0.637)-(1.860, 0.637), 0.68 m: the go-around leg is "
                                              "refused: the planner did not answer in 2 s, retries at the end of the lap"),
            (30.0, "CLEAN_AVOID_PLAN", "pode3", "line 9: asks the planner for a path to (1.0, 0.8), stands still up to 2 s")]
    assert cj.plan_waits(mine) == [[11.1, 1, 0.5, "CLEAN_AVOID_AROUND"], [20.0, 6, 2.1, "CLEAN_AVOID_GAP"],
                                   [30.0, 9, None, None]]


def test_facts_count_the_planner_asks():
    seq, ev = s1_run()
    f = facts("s1", seq, ev)
    assert f["counts"]["CLEAN_AVOID_PLAN"] == 0 and f["plan_waits"] == []


# ---- 가장자리 틈 고침 판(사용자 12-14): 물체 없는 장면 e0, 판정 모드 edge, CA_EDGE_GAP ----
EDGE_OK = "lap 1: 4/4 edge legs, skipped []"
LAP_OK = ("lap 1 in 200.0 s: 14/14 lines, 0 deferrals, skipped [], 0 gaps, covered 0.986 of the clean grid, "
          "at P-1, edge 4/4")


def e0_run(edge=EDGE_OK, lap=LAP_OK, stuck=False, stand_s=0.0):
    """청소 로봇 혼자, 물체 없음: 줄을 쓰고(동쪽으로) 가장자리 다리 2에서 동쪽 벽 가까이 (1.879, 0.2175)까지 간 뒤 집."""
    seq = path([(0.1375, 0.3125, 1.0), (0.5875, 0.3125), (1.5, 0.1375, 0.5), (1.879, 0.101),
                (1.879, 0.2175, 0.5 + stand_s), (1.8625, 0.2875), (1.0, 0.3, 0.5)])
    t_edge = at_x(seq, 1.5) - 0.1
    t_end = seq[-1][0]
    ev = [(0.0, "CLEAN_LAP_START", "pode3", "lap 1, 14 lines (0 gaps)"),
          (0.5, "CLEAN_SENT", "pode3", "line 0 to clean_line_0, holds []"),
          (t_edge, "CLEAN_SENT", "pode3", "edge 2 to clean_edge_2, holds []")]
    if edge is not None:
        ev.append((t_end - 1.0, "CLEAN_EDGE_DONE", "pode3", edge))
    if stuck:
        ev.append((t_end - 0.5, "CLEAN_STUCK", "pode3", "cannot go home to P-1 for 60 s, stands still (1 times)"))
    if lap is not None:
        ev.append((t_end - 0.1, "CLEAN_LAP_DONE", "pode3", lap))
    ev.append((t_end, "CLEAN_LAPS_END", "pode3", "1 laps done, stays at P-1"))
    return seq, sorted(ev, key=lambda e: e[0])


def e0_facts(seq, ev, solid=lambda x, y, yaw: 0.1, **kw):
    kw.setdefault("keepout", FarKeepout())
    return cj.facts_of("e0", seq, ev, pairs(seq), [{"t": seq[-1][0], "ev": "end", "why": "laps_end"}],
                       end_why="laps_end", lines=lines(), solid_gap=solid, **kw)


def test_e0_is_a_scene_without_objects():
    assert cs.parse_run("e0_3") == ("e0", 3)
    assert cs.SCENES["e0"].objects == ()


def test_ca_edge_gap_sets_only_the_edge_gap_key():
    base, _ = cs.apply_env({})
    params, _ = cs.apply_env({"CA_EDGE_GAP": "0.045"})
    assert params == {**base, "clean_edge_gap_m": "0.045"}
    assert "clean_edge_gap_m" not in base
    for bad in ("0,045", "4.5cm", ".045", "-0.045"):
        with pytest.raises(ValueError, match="CA_EDGE_GAP"):
            cs.apply_env({"CA_EDGE_GAP": bad})


def test_edge_mode_good_run_passes_with_the_edge_items_only():
    seq, ev = e0_run()
    f = e0_facts(seq, ev)
    j = cj.judge(f, "edge")
    assert j["verdict"] == "pass", j
    assert tuple(j["items"]) == cj.EDGE_ITEMS
    assert f["edge_done"] == [4, 4, ""] and f["lines_done"] == [14, 14, "", 0] and f["covered"] == 0.986
    assert f["edge_window"][0] < f["edge_window"][1] and f["clean_skipped"] == 0
    # 남동 벽 모서리(1.98, 0)와 로봇 중심 최소 거리(원호 주행 기록): 이 가짜 길은 (1.879, 0.101)을 지난다
    assert f["se_corner_min_dist"] == pytest.approx(math.hypot(0.101, 0.101), abs=0.01)


def test_edge_mode_wall_touch_at_the_east_end_fails_a_and_is_located():
    seq, ev = e0_run()
    f = e0_facts(seq, ev, solid=lambda x, y, yaw: 0.0 if x > 1.87 else 0.1)
    j = cj.judge(f, "edge")
    assert j["items"]["a_contact_0"] is False and j["verdict"] == "fail"
    assert f["edge_solid_min_gap"] == 0.0 and f["edge_min_at"][1] > 1.87


@pytest.mark.parametrize("edge", [None, "lap 1: 3/4 edge legs, skipped [2]", "lap 1: 4/4 edge legs, skipped [2]",
                                  "lap 1: 3/3 edge legs, skipped []"])
def test_edge_mode_needs_every_edge_leg(edge):
    seq, ev = e0_run(edge=edge)
    assert cj.judge(e0_facts(seq, ev), "edge")["items"]["h_edge_legs_all"] is False


@pytest.mark.parametrize("lap", [None, LAP_OK.replace("14/14", "13/14"), LAP_OK.replace("skipped []", "skipped [5]"),
                                 LAP_OK.replace("14/14", "12/12"), LAP_OK.replace("14/14", "15/15"),
                                 LAP_OK.replace("0 gaps", "1 gaps"), "lap 1 in 200.0 s: 14/14 lines"])
def test_edge_mode_needs_every_line(lap):
    seq, ev = e0_run(lap=lap)
    assert cj.judge(e0_facts(seq, ev), "edge")["items"]["j_lines_all"] is False


def test_edge_mode_a_skipped_span_fails_j_even_with_every_line_counted():
    """다시 시도 구간을 일부 닦고 나머지를 포기하면(CLEAN_SKIPPED) 줄 수는 다 찰 수 있다: 그래도 j 불합격."""
    seq, ev = e0_run()
    t = ev[-1][0] - 2.0
    ev = sorted([*ev, (t, "CLEAN_SKIPPED", "pode3", "line 6 (1.163, 0.638)-(1.663, 0.638): lethal ahead")],
                key=lambda e: e[0])
    f = e0_facts(seq, ev)
    assert f["clean_skipped"] == 1 and cj.judge(f, "edge")["items"]["j_lines_all"] is False


def test_edge_mode_stuck_or_silent_stand_fails():
    seq, ev = e0_run(stuck=True)
    assert cj.judge(e0_facts(seq, ev), "edge")["items"]["g_clean_stuck_0"] is False
    seq, ev = e0_run(stand_s=11.0)
    assert cj.judge(e0_facts(seq, ev), "edge")["items"]["f_no_silent_stand_over_10s"] is False


def test_other_modes_do_not_change_with_the_edge_facts():
    seq, ev = s1_run()
    j = cj.judge(facts("s1", seq, ev))
    assert "h_edge_legs_all" not in j["items"] and "j_lines_all" not in j["items"]


def test_h4_edge_items_only_in_edge_mode():
    import h4ca_judge as hj
    ok = {**CLEANER, "edge_done": [4, 4, ""], "lines_done": [14, 14, "", 0], "clean_skipped": 0}
    plain = hj.combine({"items": H4_ITEMS}, {"cleaner_o_in_s": 120.0}, DOCK_ITEMS, ok)
    assert "cleaner:h_edge_legs_all" not in plain["items"]
    r = hj.combine({"items": H4_ITEMS}, {"cleaner_o_in_s": 120.0}, DOCK_ITEMS, ok, edge=True)
    assert r["verdict"] == "pass" and r["items"]["cleaner:h_edge_legs_all"] is True
    assert r["items"]["cleaner:j_lines_all"] is True
    for change in ({"edge_done": [3, 4, "2"]}, {"edge_done": None}, {"lines_done": [13, 14, "", 0]},
                   {"lines_done": [14, 14, "", 1]}, {"clean_skipped": 1}):
        r = hj.combine({"items": H4_ITEMS}, {"cleaner_o_in_s": 120.0}, DOCK_ITEMS, {**ok, **change}, edge=True)
        assert r["verdict"] == "fail"
