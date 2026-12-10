import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import keeper_start as ks  # noqa: E402


def test_only_the_cart_placed_in_the_scene_counts():
    assert ks.placed("v4s_hall") == ["v4s_cart"]
    names = [n for n, _ in ks.things("v4s_hall")]
    assert "v4s_cart" in names and "v4s_cart_hall" not in names


def test_lane_and_box_distance():
    assert ks.lane([(0.7, 0.58), (1.0, 0.57)]) == "가운데"
    assert ks.lane([(0.7, 0.30), (1.0, 0.17)]) == "남쪽"
    assert ks.lane([(0.2, 0.6)]) == "?"
    # 카트 남쪽 면(y 0.634) 아래 0.054 m
    assert abs(ks.box_dist(0.86, 0.58, 0.85, 0.684, 0.12, 0.10) - 0.054) < 1e-9
