"""body.py 시험(ROS 없이): python3 -m pytest -q test_body.py"""
import math

import numpy as np

import body

FP = body.footprint("[[0.040, 0.021], [0.036, 0.031], [0.029, 0.056], [-0.029, 0.056], [-0.049, 0.049], "
                    "[-0.071, 0.042], [-0.076, 0.037], [-0.076, -0.037], [-0.071, -0.042], [-0.049, -0.049], "
                    "[-0.029, -0.056], [0.029, -0.056], [0.036, -0.031], [0.040, -0.021]]")


def _line(a, b, step=0.005):
    n = max(1, round(math.dist(a, b) / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def _poly(*corners):
    pts = []
    for a, b in zip(corners, corners[1:]):
        pts += _line(a, b)[:-1]
    return pts + [corners[-1]]


def _grid(occ_cells, w=100, h=100):
    g = body.Grid.__new__(body.Grid)
    g.occ = np.zeros((h, w), dtype=bool)
    for c, r in occ_cells:
        g.occ[r, c] = True
    g.res, g.ox, g.oy = 0.01, 0.0, 0.0
    return g


def test_simplify_idx_matches_geometry():
    pts = _poly((0, 0), (0.3, 0.0), (0.3, 0.3), (0.6, 0.35))
    assert [pts[i] for i in body.simplify_idx(pts)] == body.geo.simplify(pts)


def test_groups_count_like_bends():
    for pts in (_poly((0, 0), (0.3, 0), (0.3, 0.3)), _poly((0, 0), (0.3, 0), (0.35, 0.1), (0.7, 0.1)),
                _poly((0, 0), (0.5, 0), (0.5, 0.5), (0.0, 0.5))):
        assert len(body.bend_groups(pts)) == body.geo.bends(pts)[0]


def test_s_count():
    # 왼쪽으로 꺾고 0.10 m 뒤 오른쪽: S자 하나
    assert body.s_count(_poly((0, 0), (0.3, 0), (0.3, 0.1), (0.6, 0.1))) == 1
    # 왼쪽 두 번(U자): S자 0
    assert body.s_count(_poly((0, 0), (0.5, 0), (0.5, 0.5), (0.0, 0.5))) == 0
    # 왼쪽 뒤 0.5 m 지나 오른쪽: 0.30 m 넘으므로 0
    assert body.s_count(_poly((0, 0), (0.3, 0), (0.3, 0.5), (0.6, 0.5))) == 0


def test_in_place_rotation_and_end_error():
    poses = [(0, 0, 0), (0, 0, math.pi / 4), (0, 0, math.pi / 2), (0.1, 0, math.pi / 2)]
    assert abs(body.in_place_rotation_deg(poses) - 90.0) < 1e-6
    assert abs(body.end_heading_error_deg(poses, 0.0) - 90.0) < 1e-6


def test_polygon_gap():
    g = _grid([(50, r) for r in range(100)])  # x 0.50 ~ 0.51 벽
    # 몸 앞 끝 x +0.040: 가운데 x 0.40, yaw 0이면 앞 끝 0.44 -> 벽까지 0.06
    assert abs(body.polygon_gap(g, FP, 0.40, 0.5, 0.0) - 0.060) < 1e-9
    # 뒤 끝 -0.076: yaw pi이면 뒤가 +x 쪽 -> 0.476, 틈 0.024
    assert abs(body.polygon_gap(g, FP, 0.40, 0.5, math.pi) - 0.024) < 1e-9
    assert body.polygon_gap(g, FP, 0.47, 0.5, 0.0) == 0.0
    assert body.polygon_gap(_grid([]), FP, 0.4, 0.5, 0.0) == body.GAP_CAP_M


def test_body_poses_sweep_ends():
    poses = [(x, 0.0, 0.0) for x in np.linspace(0, 0.3, 31)]
    bp = body.body_poses(poses, math.pi / 2, math.pi)
    assert abs(bp[0][2] - math.pi / 2) < 1e-9 and abs(bp[-1][2] - math.pi) < 1e-9
    assert all(abs(t) < 1e-9 for x, y, t, m in bp if 0.0 < x < 0.3)


def test_a_thin_wedge_through_a_cell_counts_as_overlap():
    """칸 꼭짓점 · 9표본점이 다각형 밖이고 다각형 꼭짓점도 칸 밖인데 변이 칸을 지나가는 겹침."""
    import numpy as np
    import body
    grid = body.Grid.__new__(body.Grid)
    grid.res, grid.ox, grid.oy = 0.01, 0.0, 0.0
    grid.occ = np.zeros((20, 20), dtype=bool)
    grid.occ[10, 10] = True                      # 칸 가운데 (0.105, 0.105)
    # 왼쪽에서 칸을 꿰뚫고 오른쪽 밖에 끝이 있는 가는 쐐기(폭 1 mm): 칸의 표본점 9개는 모두 밖
    fp = np.array([[-0.05, 0.1043], [0.13, 0.1048], [-0.05, 0.1053]]) - [0.105, 0.105]
    assert body.polygon_gap(grid, fp, 0.105, 0.105, 0.0) == 0.0
