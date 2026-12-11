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
