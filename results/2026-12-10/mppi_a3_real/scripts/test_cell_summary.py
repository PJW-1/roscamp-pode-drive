"""cell_summary.py 지표 함수 시험(합성 자료)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cell_summary as cs  # noqa: E402


def test_turn_s_counts_only_rotation():
    # 0~1 s 기다림(0), 1~3 s 제자리 회전, 3~4 s 주행, 4~5 s 느린 회전(0.2)
    cmd = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.5), (2.0, 0.003, -0.4), (3.0, 0.1, 0.5), (4.0, 0.0, 0.2)]
    assert cs.turn_s(cmd, 0.0, 5.0) == pytest.approx(2.0)


def test_turn_s_tail_to_window_end():
    cmd = [(0.0, 0.0, 0.6)]
    assert cs.turn_s(cmd, 0.0, 2.5) == pytest.approx(2.5)


def test_stall_far_detects_and_ignores_near_goal():
    still = [(t * 0.5, 0.0, 0.0) for t in range(30)]  # 15 s 제자리
    assert cs.stall_far(still, (1.0, 0.0))[0] == 1
    assert cs.stall_far(still, (0.05, 0.0))[0] == 0  # goal 0.10 m 안
    moving = [(t * 0.5, t * 0.01, 0.0) for t in range(30)]
    assert cs.stall_far(moving, (5.0, 0.0))[0] == 0


def test_overshoot_size():
    assert cs.overshoot_size([0.5, 0.2, -0.3, -0.1]) == pytest.approx(0.3)
    assert cs.overshoot_size([0.0, -0.3]) == 0.0
    assert cs.overshoot_size([0.5, 0.2]) == 0.0


def test_find_handoffs():
    cmd = [(0.0, 0.0, 0.5), (0.1, 0.0, 0.5), (0.2, 0.05, 0.1), (0.3, 0.05, 0.0)]
    assert cs.find_handoffs(cmd) == [0.2]


def test_keeper_switches_and_early():
    track = [(0.0, 0.0, 0.0), (1.0, 0.01, 0.0), (2.0, 0.03, 0.0), (3.0, 0.08, 0.0), (4.0, 0.2, 0.0)]
    dec = [
        (0.5, {"verdict": "fresh", "took_new": True}),
        (1.5, {"verdict": "blocked", "why": "막힘", "took_new": True}),
        (2.5, {"verdict": "same", "took_new": True}),
        (3.5, {"verdict": "shorter", "why": "짧음", "took_new": True}),
        (3.7, {"verdict": "keep", "took_new": False}),
        (9.0, {"verdict": "blocked", "took_new": True}),  # 창 밖
    ]
    sw = cs.keeper_switches(dec, 0.0, 4.0, track)
    assert [(s["verdict"], s["early"]) for s in sw] == [("blocked", True), ("shorter", False)]
    assert sw[0]["after_s"] == pytest.approx(1.5)


def test_poly_rect_dist_apart_and_overlap():
    fp = cs.FOOTPRINT
    # 카트 남쪽 면(0.264)에서 몸 반폭 0.056 + 0.05 떨어진 자리
    d = cs.poly_rect_dist(cs.place(fp, (0.859, 0.264 - 0.056 - 0.05, 0.0)))
    assert d == pytest.approx(0.05, abs=1e-9)
    assert cs.poly_rect_dist(cs.place(fp, (0.859, 0.30, 0.0))) == 0.0  # 몸 가운데가 카트 안
    # 모서리만 겹침(꼭짓점이 서로 안에 없어도 변이 엇갈림)
    big = [(0.85, 0.20), (0.87, 0.20), (0.87, 0.40), (0.85, 0.40)]
    assert cs.poly_rect_dist(big) == 0.0
    # 카트가 몸 안에 통째로
    huge = [(0.7, 0.2), (1.0, 0.2), (1.0, 0.4), (0.7, 0.4)]
    assert cs.poly_rect_dist(huge) == 0.0


def test_side_pass():
    south = [(i, 0.6 + 0.05 * i, 0.15) for i in range(10)]
    assert cs.side_pass(south)[0] is True
    north = [(i, 0.6 + 0.05 * i, 0.15 if not 0.799 <= 0.6 + 0.05 * i <= 0.919 else 0.45) for i in range(10)]
    assert cs.side_pass(north)[0] is False
    skip_ok = [(0, 0.7, 0.2), (1, 1.0, 0.2)]
    assert cs.side_pass(skip_ok)[0] is True
    skip_bad = [(0, 0.7, 0.2), (1, 1.0, 0.5)]
    assert cs.side_pass(skip_bad)[0] is False
    back = [(0, 0.7, 0.2), (1, 0.85, 0.2), (2, 0.7, 0.2)]  # 같은 쪽으로 되돌아감
    assert cs.side_pass(back)[0] is False
    stop = [(0, 0.7, 0.2), (1, 0.85, 0.2)]  # 카트 옆에서 멈춤
    ok, why = cs.side_pass(stop)
    assert ok is False and "남쪽" in why


def test_goal_windows_and_mapping_mismatch():
    a, b = b"a" * 16, b"b" * 16
    st = [(1.0, [(a, 1)]), (1.5, [(a, 2)]), (5.0, [(a, 4)]), (6.0, [(a, 4), (b, 2)]), (9.0, [(a, 4), (b, 6)])]
    g = cs.goal_windows(st)
    assert [(x["t0"], x["t1"], x["status"]) for x in g] == [(1.0, 5.0, "SUCCEEDED"), (6.0, 9.0, "ABORTED")]
    rows = [{"idx": "0"}, {"idx": "1"}]
    assert len(cs.map_legs(g, rows)) == 2
    with pytest.raises(ValueError, match="짝짓지"):
        cs.map_legs(g, rows[:1])


def test_read_legs_with_and_without_header(tmp_path):
    body = "T,0,-,navfn,FollowPathGoal,start,P-1,O_OUT,8.5,SUCCEEDED,ok\n"
    p1 = tmp_path / "a.csv"
    p1.write_text("tag,idx,cell,planner,ctl,kind,from,to,cli_s,status,compute_ms\n" + body)
    p2 = tmp_path / "b.csv"
    p2.write_text(body)
    for p in (p1, p2):
        r = cs.read_legs(p)
        assert len(r) == 1 and r[0]["kind"] == "start" and r[0]["to"] == "O_OUT"


def test_shim_angle_left_positive():
    path = [(0.0, 0.0), (0.0, 0.2)]
    assert cs.shim_angle(path, (0.0, 0.0, 0.0)) == pytest.approx(math.pi / 2)


# ---- 기록이 빠진 구간은 모름(Codex 검토) ----
def test_gap_reason_needs_samples_across_the_whole_window():
    ts = [i * 0.1 for i in range(101)]  # 0 ~ 10 s
    assert cs.gap_reason(ts, 1.0, 9.0, 0.5) is None
    assert cs.gap_reason([], 1.0, 9.0, 0.5)
    assert cs.gap_reason([t for t in ts if t < 5.0], 1.0, 9.0, 0.5)   # 끝쪽 빠짐
    assert cs.gap_reason([t for t in ts if t > 3.0], 1.0, 9.0, 0.5)   # 앞쪽 빠짐
    assert cs.gap_reason([t for t in ts if not 4.0 < t < 6.0], 1.0, 9.0, 0.5)  # 가운데 빠짐


def test_goal_window_without_a_start_status_is_not_ok():
    a, b = b"a" * 16, b"b" * 16
    st = [(1.0, [(a, 2)]), (5.0, [(a, 4)]), (6.0, [(a, 4), (b, 4)])]
    g = cs.goal_windows(st)
    assert [w["ok"] for w in g] == [True, False]


class _P:
    def map_pose(self, t):
        return (0.0, 0.0, 0.0)


def test_overshoot_drops_a_handoff_with_no_path_at_a_cmd_time():
    th = 1.0
    path = [(0.0, 0.0), (1.0, 0.0)]
    kept = [(0.0, path), (th + 0.012, []), (th + 0.03, path)]
    assert cs.leg_overshoots([th], 0.0, 5.0, 10.0, kept, _P()) != []
    assert cs.leg_overshoots([th], 0.0, 5.0, 10.0, kept, _P(), cmd_t=[th + 0.02]) == []


def test_gap_reason_looks_only_inside_the_window():
    assert cs.gap_reason([9.9], 10.0, 11.0, 3.0)  # 창 안 표본 없음
    dense = [9.51] + [10.02 + i * 0.03 for i in range(330)]
    assert cs.gap_reason(dense, 10.0, 19.9, 0.5) is None  # 창 밖 표본 틈은 보지 않음


def test_overshoot_drops_a_handoff_whose_window_has_no_pose():
    path = [(0.0, 0.0), (1.0, 0.0)]
    kept = [(0.0, path)]
    assert cs.leg_overshoots([1.0], 0.0, 5.0, 10.0, kept, _P(), pose_cover=lambda a, b: None) != []
    assert cs.leg_overshoots([1.0], 0.0, 5.0, 10.0, kept, _P(), pose_cover=lambda a, b: "틈") == []


def _leg_row(idx, kind, ctl):
    return {"idx": idx, "kind": kind, "ctl": ctl, "from": "Q2", "to": "E-3", "status": "SUCCEEDED",
            "bag_status": "SUCCEEDED", "end_d": 0.01, "ok": True, "turn_s": 1.0, "stall": [], "over": None,
            "switches": [], "why": []}


def test_render_names_the_controller_that_drove_the_return_leg():
    # RETURN=same(12-10 21시)이면 돌아오는 구간도 MPPI다. 안내문이 RPP라고 단정하지 않는다
    text = cs.render([_leg_row("2", "return", "FollowPathMPPI_G_settle_A3_e_f_g")], [], "mppi_navfn")
    assert "RPP 되돌아오기" not in text
    assert "return(Q2 → E-3, FollowPathMPPI_G_settle_A3_e_f_g)은 판정 밖이다" in text
    text = cs.render([_leg_row("2", "return", "FollowPathGoal")], [], "mppi_navfn")
    assert "return(Q2 → E-3, FollowPathGoal)은 판정 밖이다" in text
