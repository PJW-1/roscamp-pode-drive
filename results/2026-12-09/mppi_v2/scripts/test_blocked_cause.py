import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import blocked_cause as bc  # noqa: E402


def test_tf_chain_and_no_extrapolation():
    tf = bc.TfBuffer()
    tf.add("map", "odom", 1.0, (1.0, 0.0, 0.0))
    tf.add("map", "odom", 2.0, (1.0, 0.0, 0.0))
    tf.add("odom", "base", 1.0, (0.0, 0.0, 0.0))
    tf.add("odom", "base", 2.0, (0.0, 0.0, math.pi / 2))
    tf.add("base", "laser", 0.0, (0.1, 0.0, 0.0), static=True)
    tf.done()
    T = tf.lookup("map", "laser", 1.5)
    assert abs(T[2] - math.pi / 4) < 1e-9
    assert abs(T[0] - (1.0 + 0.1 * math.cos(math.pi / 4))) < 1e-9
    assert tf.lookup("map", "laser", 2.5) is None


def test_grid_lethal_near_uses_cell_centres():
    g = bc.Grid(0.0, 0.0, 0.0, 0.025, 10, 10, bytes([0] * 100))
    d = bytearray(g.data)
    d[5 * 10 + 5] = 100  # 칸 중심 (0.1375, 0.1375)
    g.data = bytes(d)
    near = g.lethal_near(0.1375, 0.0875, 0.07)  # 두 칸 아래(0.05 m)
    assert len(near) == 1 and abs(near[0][2] - 0.05) < 1e-9
    assert g.lethal_near(0.1375, 0.0375, 0.07) == []  # 0.1 m


def test_classify_rules():
    base = {"first_plan_value": 0, "blockers": [{"d_surface": 0.01}], "needed_outside": False, "outside_points": []}
    assert bc.classify(base) == "가"
    assert bc.classify({**base, "first_plan_value": 99}) == "둘 다 아님"
    assert bc.classify({**base, "first_plan_value": None}) == "모름"
    out = {**base, "blockers": [{"d_surface": 0.05}], "needed_outside": True}
    shifted = [{"shift": 0.03, "truth_d": 0.01, "w": 1.0}] * 3
    assert bc.classify({**out, "outside_points": shifted}) == "나"
    noisy = [{"shift": 0.005, "truth_d": 0.05, "w": 1.0}] * 3
    assert bc.classify({**out, "outside_points": noisy}) == "둘 다 아님"
    still = [{"shift": 0.03, "truth_d": 0.01, "w": 0.0}] * 3
    assert bc.classify({**out, "outside_points": still}) == "둘 다 아님"
    assert bc.classify({**out, "outside_points": []}) == "모름"
    # 바깥 칸이 있어도 표면 칸만으로 막히면 (가)
    assert bc.classify({**base, "blockers": [{"d_surface": 0.05}, {"d_surface": 0.0}], "needed_outside": False}) == "가"


def test_conclusion_needs_two_thirds():
    assert bc.conclude([]) == "결론 없음(막힘 판단 0)"
    assert bc.conclude(["모름", "모름"]) == "결론 없음(모두 모름)"
    assert bc.conclude(["가", "가", "가", "나", "모름"]) == "가"
    assert bc.conclude(["가", "가", "나"]) == "둘 다 아님(섞임)"
