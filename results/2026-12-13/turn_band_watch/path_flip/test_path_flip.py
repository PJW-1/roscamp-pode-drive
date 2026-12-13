"""path_flip.py 시험(가짜 기록). python3 -m pytest -q results/2026-12-13/turn_band_watch/path_flip"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import path_flip as pf  # noqa: E402

CART = [(0.84, 0.595), (0.96, 0.595), (0.96, 0.695), (0.84, 0.695)]


def line(*pts, step=0.01):
    """꼭짓점을 step 간격 점으로 잇는다(NavFn 경로처럼 촘촘하게)."""
    out = []
    for a, b in zip(pts, pts[1:], strict=False):
        n = max(1, round(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    return out + [pts[-1]]


GAP = line((0.80, 0.52), (0.90, 0.49), (1.645, 0.55))  # 카트 남쪽 틈으로 동쪽
UNDER = line((0.80, 0.52), (0.60, 0.50), (0.65, 0.15), (1.14, 0.15), (1.14, 0.50), (1.645, 0.55))  # 진열대 아래로 되돌아 돎


def test_crossings_and_route_labels():
    assert pf.crossings([(0.0, 0.0), (1.0, 1.0)], 0.5) == [0.5]
    assert pf.crossings([(0.0, 0.0), (0.4, 0.0)], 0.5) == []
    assert pf.route_label(GAP, CART)[0] == "카트 남쪽 틈"
    assert pf.route_label(UNDER, CART)[0] == "남쪽 진열대 아래"
    assert pf.route_label(line((0.80, 0.72), (1.6, 0.72)), CART)[0] == "카트 북쪽"
    assert pf.route_label(line((0.80, 0.5), (0.85, 0.5)), CART)[0] == "카트 x를 지나지 않음"
    name, ys = pf.route_label(line((0.8, 0.5), (1.0, 0.5), (1.0, 0.72), (0.8, 0.72)), CART)
    assert name == "카트 남쪽 틈 → 카트 북쪽" and ys == [0.5, 0.72]


def test_side_of_edges():
    assert pf.side_of(0.40, 0.595, 0.695) == "진열대 자리"
    assert pf.side_of(0.30, 0.595, 0.695) == "남쪽 진열대 아래"
    assert pf.side_of(0.60, 0.595, 0.695) == "카트 자리"


def test_distances():
    a = [(0.0, 0.0), (1.0, 0.0)]
    b = [(0.0, 0.1), (1.0, 0.1), (1.0, 0.5)]
    assert pf.one_way(a, b) == pytest.approx(0.1)
    assert pf.hausdorff(a, b) == pytest.approx(0.5)
    # plan_keep same 규칙(한 방향)은 두 길이 다른데도 0.20 m 안일 수 있다(멈춤 4처럼)
    assert pf.one_way(GAP, UNDER) < pf.SAME_M < pf.hausdorff(GAP, UNDER)


@pytest.mark.parametrize("changed, t, e, want", [
    (True, 102.1, 164.3, pf.FLIP),
    (False, 69.2, 135.3, pf.AMCL),
    (True, 60.0, 120.0, pf.BOTH),
    (False, -87.3, -85.7, pf.NEITHER),
    (False, 20.0, 30.0, pf.UNKNOWN),
    (None, 100.0, 100.0, pf.UNKNOWN),
    (True, None, 100.0, pf.UNKNOWN),
])
def test_verdict(changed, t, e, want):
    assert pf.verdict(changed, t, e)[0] == want


def test_parse_block_and_decision_for():
    assert pf.parse_block("the kept route is blocked at (0.91, 0.50) cost 99") == (0.91, 0.5, 99)
    assert pf.parse_block("the kept route is blocked at (2.10, -0.05) outside the costmap") == (2.1, -0.05, None)
    assert pf.parse_block("") is None
    decs = [[84.0, 1, {"verdict": "same"}], [84.66, 2, {"verdict": "blocked"}], [84.7, 3, {"verdict": "keep"}]]
    assert pf.decision_for(decs, 84.66)[1] == 2
    assert pf.decision_for(decs, 84.5) is None


def test_grid_helpers():
    g = {"res": 0.01, "x0": 0.7, "y0": 0.38, "rows": ["...", ".9.", "..#"]}
    assert pf.grid_cells(g, "#") == [pytest.approx((0.725, 0.405))]
    assert pf.grid_near(g, 0.705, 0.385, k=0) == "."
    assert pf.grid_near(g, 0.705, 0.385, k=1) == "9"
    assert pf.grid_near(g, 0.715, 0.395, k=1) == "#"
    assert pf.grid_near(g, 2.0, 2.0) is None


def test_believed_moves_points_with_the_pose_error():
    true = (0.8, 0.5, 0.0)
    assert pf.believed((0.9, 0.6), true, true) == pytest.approx((0.9, 0.6))
    p = pf.believed((0.9, 0.5), (0.8, 0.5, math.pi / 2), true)  # 앞 0.1 m 점이 왼쪽으로 돈다
    assert p == pytest.approx((0.8, 0.6))


def fake_rec(old, new, yaw):
    truth = [[t / 10, 0.80, 0.52, yaw] for t in range(0, 21)]
    return {"t_start": 0.0, "t_end": 2.0, "truth": truth, "goal": {"x": 1.645, "y": 0.55},
            "kept": [[0.5, old], [1.0, new]], "plans": [[0.45, old], [0.95, new]], "repeat": 0}


def bagx(verdict="same"):
    return {"amcl": [[0.9, 0.80, 0.52, 0.0]], "decision": [[1.0, 7, {"verdict": verdict, "why": "", "new_m": 1, "old_m": 1}]],
            "costmap": []}


def test_flip_row_new_route_behind_is_a_flip():
    rec = fake_rec(GAP, UNDER, 0.0)  # 동쪽을 보는데 새 길은 서쪽으로 되돌아감
    stop = {"repeat": 0, "t_start": 1.05, "t_decide": 1.05, "kept_t": 1.0}
    est = [list(p) for p in rec["truth"]]
    r = pf.flip_row(1, stop, rec, bagx(), est, CART, [CART])
    assert r["old_route"] == "카트 남쪽 틈" and r["new_route"] == "남쪽 진열대 아래" and r["changed"]
    assert r["verdict"] == pf.FLIP and r["plan_eq_kept_m"] == 0.0 and r["decision"]["bag_seq"] == 7
    assert r["yaw_err_amcl_deg"] == 0.0 and r["block"] is None


def test_flip_row_same_route_wrong_heading_is_amcl():
    rec = fake_rec(GAP, GAP, math.radians(-40))  # 참 방향으로는 길이 왼쪽 약 30°
    stop = {"repeat": 0, "t_start": 1.05, "t_decide": 1.05, "kept_t": 1.0}
    est = [[p[0], p[1], p[2], p[3] - math.radians(80)] for p in rec["truth"]]  # 추정 방향이 80° 오른쪽으로 틀림
    r = pf.flip_row(1, stop, rec, bagx(), est, CART, [CART])
    assert r["changed"] is False and abs(r["shim_new_true_deg"]) <= 75 < abs(r["shim_new_est_deg"])
    assert r["verdict"] == pf.AMCL and r["yaw_err_est_kept_deg"] == -80.0
