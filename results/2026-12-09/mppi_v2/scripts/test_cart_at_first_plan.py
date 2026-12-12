import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import blocked_cause as bc  # noqa: E402
import cart_at_first_plan as cf  # noqa: E402


def _grid(cells, w=10, h=10):
    d = [0] * (w * h)
    for (mx, my), v in cells.items():
        d[my * w + mx] = v
    return bc.Grid(0.0, 0.0, 0.0, 0.025, w, h, d)


def test_ring_clips_at_costmap_edge():
    g = _grid({(0, 0): 100, (1, 0): -1})
    cart = (0.03, 0.03, 0.04, 0.04)  # 0.05 m 넓히면 원점 밖
    assert cf.ring_cells(g, cart) == (1, 1)
    assert cf.cart_cells(g, cart) == 1


def test_plan_start_distance_without_start_pose():
    assert cf.start_dist([[0.5, 0.6]], None) is None
    assert cf.start_dist([], [0.5, 0.6, 0.0]) is None
    assert abs(cf.start_dist([[0.5, 0.6]], [0.5, 0.63, 0.0]) - 0.03) < 1e-9
