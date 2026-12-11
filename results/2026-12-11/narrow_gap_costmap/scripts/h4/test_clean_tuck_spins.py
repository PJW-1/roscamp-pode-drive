"""clean_tuck_spins.py 순수 함수 시험(ROS 없이). python3 -m pytest -q test_clean_tuck_spins.py"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import clean_tuck_spins as cts  # noqa: E402

gz = cts.gz
SOUTH_WEST = (0.704, 0.364, 1.014, 0.404)  # 남쪽 서쪽 진열대
DT = 0.04


def tuck(t, goal):
    return {"t": t, "out": "MoveCmd", "robot": "pode3", "goal_id": goal, "target_id": "clean_tuck",
            "x": 1.0, "y": 0.278, "yaw": math.pi, "path": [[1.1, 0.3, 0], [1.0, 0.278, math.pi]]}


REC = [
    {"recorded": True, "cleaners": ["pode3"]},
    tuck(1.0, 5),
    {"t": 2.0, "in": "on_move_result", "args": ["pode1", 5, True, ""]},  # 다른 로봇의 같은 goal 번호
    {"t": 3.0, "in": "on_move_result", "args": ["pode3", 5, True, ""]},
    {"t": 5.0, "out": "MoveCmd", "robot": "pode3", "goal_id": 6, "target_id": "E-1", "x": 0, "y": 0, "yaw": 0},
    tuck(6.0, 7),
    {"t": 7.0, "out": "MoveCmd", "robot": "pode3", "goal_id": 8, "target_id": "E-1", "x": 0, "y": 0, "yaw": 0},
    {"t": 7.5, "in": "on_move_result", "args": ["pode3", 7, False, "SUPERSEDED"]},
    tuck(9.0, 9),
]


def test_tuck_windows_run_from_the_command_to_its_result_and_mark_the_rest():
    w = cts.tuck_windows(REC, end_t=12.0)
    assert [(x["goal_id"], x["sent_t"], x["end_t"], x["end"]) for x in w] == [
        (5, 1.0, 3.0, "결과"), (7, 6.0, 7.0, "끊김"), (9, 9.0, 12.0, "기록 끝")]
    assert w[0]["after"] == (3.0, 5.0) and w[1]["after"] is None and w[2]["after"] is None
    assert w[0]["ok"] is True and w[0]["robot"] == "pode3"


# ---- 정의 경계(정의 문서 3dc19bb54. 문서가 정하지 않은 경계는 코드가 하는 대로 고정하고 문서에 "판 뒤 적음"으로 덧붙임) ----

def test_cancel_of_the_same_goal_ends_the_window_but_another_goal_does_not():
    rec = [tuck(1.0, 5),
           {"t": 1.5, "out": "CancelCmd", "robot": "pode3", "goal_id": 4},  # 다른 goal: 그대로
           {"t": 2.0, "out": "CancelCmd", "robot": "pode3", "goal_id": 5},  # 같은 goal: 끊김
           {"t": 2.5, "in": "on_move_result", "args": ["pode3", 5, False, "CANCELED"]}]
    w = cts.tuck_windows(rec, end_t=9.0)
    assert [(x["end_t"], x["end"], x["after"]) for x in w] == [(2.0, "끊김", None)]


def spins_of(times, v=0.0, w=1.0):
    return [(t, v, w) for t in times]


def test_a_spin_of_exactly_half_a_second_counts():  # 문서: "0.5 s 이상"
    assert cts.spin_spans(spins_of([1.0, 1.1, 1.2, 1.3, 1.4, 1.5]), 0.0, 9.0) == [(1.0, 1.5, 1.0)]
    assert cts.spin_spans(spins_of([1.0, 1.1, 1.2, 1.3, 1.4, 1.49]), 0.0, 9.0) == []


def test_a_gap_of_exactly_0_2_s_does_not_cut():  # 문서: "0.2 s를 넘게 비면 끊는다"
    assert cts.spin_spans(spins_of([1.0, 1.2, 1.4, 1.6]), 0.0, 9.0) == [(1.0, 1.6, 1.0)]
    assert cts.spin_spans(spins_of([1.0, 1.21, 1.42, 1.63]), 0.0, 9.0) == []  # 0.21 s마다 끊겨 한 표본씩


def test_v_of_exactly_0_02_or_w_of_exactly_0_3_is_not_a_spin():  # 문서: |v| < 0.02, |w| > 0.3
    times = [1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6]
    assert cts.spin_spans(spins_of(times, v=0.02), 0.0, 9.0) == []
    assert cts.spin_spans(spins_of(times, v=-0.02), 0.0, 9.0) == []
    assert cts.spin_spans(spins_of(times, w=0.3), 0.0, 9.0) == []
    assert cts.spin_spans(spins_of(times, w=-0.3), 0.0, 9.0) == []
    assert cts.spin_spans(spins_of(times, v=0.0199, w=-0.3001), 0.0, 9.0) == [(1.0, 1.6, -0.3001)]


def test_the_sample_at_the_result_time_belongs_to_after_the_result():  # 문서가 정하지 않음: 코드대로(판 뒤 적음)
    m = spins_of([1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6])
    assert cts.spin_spans(m, 0.0, 1.5) == []  # 결과 전은 t < 1.5: 1.0 ~ 1.4로 0.4 s
    assert cts.spin_spans(m, 1.0, 1.6) == [(1.0, 1.5, 1.0)]  # 시작 시각 표본은 든다(t0 <= t)


def test_the_one_centimetre_rule_uses_the_unrounded_gap():
    spin = {"phase": "결과 전", "place": "남쪽 서쪽 진열대 남쪽 면", "gap_m": round(0.00996, 4), "gap_raw": 0.00996}
    assert spin["gap_m"] == 0.01
    assert cts.condition([{"costmap": "좁은 틈", "spins": [spin]}])["hit"] is True
    pose = (0.85, 0.364 - 0.056 - 0.00996, 0.0)
    g = cts.span_gap([(1.0, *pose)], 1.0, 1.0, [SOUTH_WEST])
    assert g["gap_m"] == 0.01 and math.isclose(g["gap_raw"], 0.00996, abs_tol=1e-9)


def spin_then_drive():
    """0 ~ 1.0 s 제자리 회전(w 1 rad/s), 1.0 ~ 2.0 s 앞으로 0.1 m/s, 2.0 ~ 2.3 s 다시 회전(0.3 s, 짧음)."""
    seq, t, x, y, yaw = [], 0.0, 1.0, 0.3, 0.0
    while t <= 2.3 + 1e-9:
        seq.append((round(t, 3), x, y, yaw))
        if t < 1.0 - 1e-9 or t >= 2.0 - 1e-9:
            yaw += 1.0 * DT
        else:  # 몸 앞 방향으로
            x, y = x + 0.1 * DT * math.cos(yaw), y + 0.1 * DT * math.sin(yaw)
        t += DT
    return seq


def test_sample_motion_uses_central_differences():
    m = cts.sample_motion(spin_then_drive())
    by_t = {round(t, 2): (v, w) for t, v, w in m}
    assert abs(by_t[0.4][0]) < 1e-9 and math.isclose(by_t[0.4][1], 1.0, abs_tol=1e-6)
    assert math.isclose(by_t[1.4][0], 0.1, abs_tol=1e-6) and abs(by_t[1.4][1]) < 1e-9


def test_spin_spans_need_half_a_second_and_split_at_the_cut():
    seq = spin_then_drive()
    m = cts.sample_motion(seq)
    spans = cts.spin_spans(m, 0.0, 3.0)
    assert len(spans) == 1 and spans[0][0] <= 0.05 and 0.9 <= spans[0][1] < 1.0  # 2.0 ~ 2.3 s는 0.5 s가 안 됨
    assert cts.spin_spans(m, 0.0, 0.45) == []  # 구간 끝(결과 시각)에서 잘리면 0.5 s가 안 된다
    gap = [(t, v, w) for t, v, w in m if not 0.3 < t < 0.6]  # 0.2 s 넘게 빈 곳에서 끊긴다
    assert all(e - s >= 0.5 for s, e in cts.spin_spans(gap, 0.0, 3.0)) and len(cts.spin_spans(gap, 0.0, 3.0)) == 0


def test_span_gap_uses_the_original_footprint_and_names_the_face():
    pose = (0.85, 0.364 - 0.056 - 0.01, 0.0)  # 동쪽을 보고 남쪽 면 1 cm 아래
    far = (0.85, 0.364 - 0.056 - 0.30, 0.0)
    seq = [(1.0, *far), (1.04, *pose), (1.08, *far)]
    g = cts.span_gap(seq, 1.0, 1.08, [SOUTH_WEST])
    assert math.isclose(g["gap_m"], 0.01, abs_tol=1e-9) and g["t"] == 1.04
    assert math.isclose(g["gap_m"], gz.poly_gap(gz.body(*pose), gz.rect(SOUTH_WEST)), abs_tol=1e-12)
    assert g["place"] == "남쪽 서쪽 진열대 남쪽 면" and g["body_part"].endswith("왼쪽")
    g = cts.span_gap([(1.0, *far)], 1.0, 1.0, [SOUTH_WEST])  # 0.15 m 안 표본 없음
    assert g["gap_m"] is None and g["place"] == "남쪽 서쪽 진열대 남쪽 면"


def test_condition_counts_narrow_runs_only_and_corners_twice():
    def spin(gap, place, phase="결과 전"):
        return {"gap_m": gap, "place": place, "phase": phase}
    old = {"costmap": "옛", "spins": [spin(0.001, "남쪽 서쪽 진열대 남동 모서리")]}
    new = {"costmap": "좁은 틈", "spins": [spin(0.03, "남쪽 서쪽 진열대 남동 모서리"),
                                          spin(0.002, "남쪽 서쪽 진열대 남동 모서리", "결과 뒤")]}
    assert cts.condition([old, new])["hit"] is False
    new2 = {"costmap": "좁은 틈", "spins": [spin(0.04, "남쪽 서쪽 진열대 남동 모서리")]}
    c = cts.condition([old, new, new2])
    assert c["hit"] is True and c["corner_repeats"] == {"남쪽 서쪽 진열대 남동 모서리": 2}
    assert cts.condition([{"costmap": "좁은 틈", "spins": [spin(0.009, "남쪽 서쪽 진열대 남쪽 면")]}])["hit"] is True


def test_scene_needs_a_tuck_window_at_the_south_west_shelf_south_east_corner():
    def row(*places, centre=0.10):
        return {"tuck_cmds": len(places),
                "windows": [{"window_gap": None if p is None else
                             {"gap_m": 0.02, "place": p, "centre_to_shelf_m": centre}} for p in places]}
    assert cts.scene_of(row()) == "clean_tuck 없음"
    assert cts.scene_of(row("남쪽 동쪽 진열대 남서 모서리")) == "clean_tuck 다른 자리"
    assert cts.scene_of(row("남쪽 동쪽 진열대 남서 모서리", cts.SCENE_PLACE)) == "장면 생김"
    far = row(cts.SCENE_PLACE)
    far["windows"][0]["window_gap"]["gap_m"] = None  # 0.15 m 상자 안에 들지 않음
    assert cts.scene_of(far) == "clean_tuck 다른 자리"
    # 상자(축마다 0.15 m)에는 들지만 모서리까지 실제 거리가 0.15 m를 넘으면 장면이 아니다(판 전 검토 뒤 고침)
    assert cts.scene_of(row(cts.SCENE_PLACE, centre=0.198)) == "clean_tuck 다른 자리"
    assert cts.scene_of(row(cts.SCENE_PLACE, centre=0.15)) == "장면 생김"
    # 참 자세 표본이 없어 틈을 못 구한 구간은 관측 못 함(장면 수에 넣지 않음)
    assert cts.scene_of(row(None)) == "관측 못 함"
    assert cts.scene_of(row("남쪽 동쪽 진열대 남서 모서리", None)) == "관측 못 함"
    assert cts.scene_of(row(None, cts.SCENE_PLACE)) == "장면 생김"


def test_span_gap_reports_the_euclidean_centre_distance_to_that_shelf():
    pose = (1.014 + 0.14, 0.364 - 0.14, 0.0)  # 남동 모서리에서 축마다 0.14 m: 상자 안, 실제 0.198 m
    g = cts.span_gap([(1.0, *pose)], 1.0, 1.0, [SOUTH_WEST])
    assert g["gap_m"] is not None and math.isclose(g["centre_to_shelf_m"], math.hypot(0.14, 0.14), abs_tol=1e-4)
    assert g["centre_raw"] == cts.point_rect(pose[:2], SOUTH_WEST)


def test_the_scene_uses_the_unrounded_centre_distance():  # 1 cm 문턱(gap_raw)과 같은 방식(판 전 검토 뒤 고침)
    def row(raw):
        return {"tuck_cmds": 1, "windows": [{"window_gap": {"gap_m": 0.02, "place": cts.SCENE_PLACE,
                                                            "centre_to_shelf_m": round(raw, 4), "centre_raw": raw}}]}
    assert cts.scene_of(row(0.15004)) == "clean_tuck 다른 자리"  # 4자리 반올림하면 0.15
    assert cts.scene_of(row(0.15)) == "장면 생김"
    pose = (1.014 + 0.1061, 0.364 - 0.1061, 0.0)  # 남동 모서리에서 축마다 0.1061 m: 실제 0.15005 m, 반올림 0.15
    g = cts.span_gap([(1.0, *pose)], 1.0, 1.0, [SOUTH_WEST])
    assert g["centre_to_shelf_m"] == 0.15 and g["centre_raw"] > 0.15
    assert cts.scene_of({"tuck_cmds": 1, "windows": [{"window_gap": g}]}) != "장면 생김"


def test_costmap_kind_comes_from_the_run_build_record(tmp_path):
    def run(name, first_line):
        d = tmp_path / name
        d.mkdir()
        if first_line is not None:
            (d / "run_meta.txt").write_text(first_line + "\n", encoding="utf-8")
        return d
    new = run("a", "[1_tuck] start 2026 tuck build=/home/pjw/gg_build/ngc1211/new/src/install domain=89")
    base = run("b", "[1_on] start 2026 full build=/home/pjw/gg_build/ngc1211/base/src/install domain=77")
    old = run("c", "[fleet8_baseline_1] start 2026 code=264ce703 scene=fleet8 build=/home/pjw/gg_build/w7-yield1s")
    other = run("d", "[1_tuck] start 2026 tuck build=/home/pjw/gg_build/other/install domain=89")
    none = run("e", None)
    assert cts.costmap_of(new) == "좁은 틈" and cts.costmap_of(base) == "옛" and cts.costmap_of(old) == "옛"
    assert cts.costmap_of(other) == "모름" and cts.costmap_of(none) == "모름"
    assert cts.costmap_of(other, "좁은 틈") == "좁은 틈"  # 명시 인자가 먼저


def test_after_result_gap_is_measured_on_its_own_window():
    pose = (0.85, 0.364 - 0.056 - 0.01, 0.0)
    far = (0.85, 0.364 - 0.056 - 0.30, 0.0)
    seq = [(1.0, *far), (2.0, *far), (3.5, *pose), (6.0, *far)]
    w = {"sent_t": 1.0, "end_t": 3.0, "after": (3.0, 5.0)}
    before, after = cts.window_gaps(seq, w, [SOUTH_WEST])
    assert before["gap_m"] is None and math.isclose(after["gap_m"], 0.01, abs_tol=1e-9)
    assert cts.window_gaps(seq, {**w, "after": None}, [SOUTH_WEST])[1] is None
