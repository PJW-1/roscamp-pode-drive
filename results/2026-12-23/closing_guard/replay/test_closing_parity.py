"""closing_guard.py가 C++ ClosingGuard와 같은 판정을 내는지(test_closing_guard.cpp의 ClosingParity와 같은 방법).

실행: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_closing_parity.py
"""
import json
import math
from pathlib import Path

import numpy as np
import pytest

from closing_guard import (ClosingGuard, ClosingParams, beam_index_table, rays_from_table,
                           scan_to_rays, static_ranges)

ROOT = Path(__file__).resolve().parents[4]
FIXTURE = ROOT / "pode/pode_rl_controller/test/fixtures/closing/closing_cases.json"


YAML_FLOATS = {".inf": math.inf, "-.inf": -math.inf, ".nan": math.nan, ".NaN": math.nan}


def rays_of(raw):
    # 시험 자료는 yaml-cpp로 읽는다: 돌아오지 않은 레이는 ".inf" · "-.inf" · ".nan" 글자다
    return np.array([YAML_FLOATS[r] if isinstance(r, str) else r for r in raw], dtype=np.float32)


def test_defaults_match_the_cpp_long_window_scene():
    f = json.loads(FIXTURE.read_text())
    sc = f["scenes"][2]
    assert sc["name"] == "crossing_long"
    d = ClosingParams()
    for k in ("half_width_deg", "lookback_s", "spread_deg", "closing_mps", "hold_s", "min_rays"):
        assert sc["params"][k] == getattr(d, k), k
    assert sc["params"]["stop_range"] == d.stop_range


def test_matches_the_recorded_decisions():
    f = json.loads(FIXTURE.read_text())
    assert len(f["scenes"]) >= 3
    hits_seen = 0
    for sc in f["scenes"]:
        g = ClosingGuard(ClosingParams(**sc["params"]))
        for k, st in enumerate(sc["steps"]):
            if k < sc["first_step"]:
                continue
            t = st["stamp"]
            hit = g.add_scan(rays_of(st["rays"]), st["origin"][0], st["origin"][1],
                             st["yaw"], t, t)
            v_out, w_out = g.apply(st["v"], 0.3, t)
            assert hit == st["hit"], (sc["name"], k)
            assert (v_out != st["v"]) == st["blocked"], (sc["name"], k)
            assert v_out == pytest.approx(st["v_out"], abs=1e-6), (sc["name"], k)
            assert w_out == 0.3
            hits_seen += hit
    assert hits_seen > 20


def test_static_ranges_cases_of_the_cpp_test():
    rays = np.full(360, 5.0, dtype=np.float32)
    rays[180] = 1.0
    out = static_ranges(rays, 0, 0, 0, 0.1, 0, 0, 0)
    assert out[180] == pytest.approx(0.9, abs=1e-6)
    out = static_ranges(rays, 0, 0, 0, 0, 0, math.radians(10.0), 0)
    assert out[170] == pytest.approx(1.0, abs=1e-6)
    assert out[180] == pytest.approx(5.0, abs=1e-6)
    out = static_ranges(rays, 0, 0, 0, 0, 0, 0, 2)
    assert all(out[k] == pytest.approx(1.0, abs=1e-6) for k in range(178, 183))
    assert out[177] == pytest.approx(5.0) and out[183] == pytest.approx(5.0)
    back = np.full(360, 5.0, dtype=np.float32)
    back[0] = 1.0
    out = static_ranges(back, 0, 0, 0, 0, 0, 0, 2)
    assert all(out[k] == pytest.approx(1.0) for k in (358, 359, 0, 1, 2))
    assert out[357] == pytest.approx(5.0) and out[3] == pytest.approx(5.0)
    ring = np.full(360, 0.5, dtype=np.float32)
    out = static_ranges(ring, 0, 0, 0, 3.0, 0, 0, 0)
    assert math.isinf(out[180])
    assert out[0] == pytest.approx(2.5, abs=1e-6)


def test_ray_table_equals_scan_to_rays_on_the_real_scan_shape():
    # 실물 rplidar: 720 빔, angle_min -pi, 증분 0.008738784 rad, lidar는 base에서 yaw pi
    rng = np.random.default_rng(0)
    amin, inc, rmin, rmax = -3.1415927410125732, 0.008738784119486809, 0.05, 40.0
    idx = beam_index_table(720, amin, inc, math.pi)
    for _ in range(20):
        r = rng.uniform(0.0, 3.0, 720)
        r[rng.integers(0, 720, 30)] = np.inf
        r[rng.integers(0, 720, 10)] = np.nan
        a = scan_to_rays(r, amin, inc, rmin, rmax, math.pi)
        b = rays_from_table(r, idx, rmin, rmax)
        assert np.array_equal(a, b)
    # 레이 180(정면)은 lidar 각 pi 쪽 빔을 고른다
    assert idx[180] in (0, 719)


def _ramp(front_m, lo=172, hi=189):
    r = np.ones(360, dtype=np.float32)
    r[lo:hi] = front_m
    return r


def _short():
    return ClosingGuard(ClosingParams(0.26, 60.0, 0.2, 8.0, 0.04, 0.3, 1))


def test_timing_scans_at_10hz_with_control_at_20hz():
    # test_closing_guard.cpp ClosingTiming.ScansAt10HzWithControlAt20Hz
    g = _short()
    blocked = []
    for j in range(40):
        k = j // 2
        before = len(g.history)
        hit = g.add_scan(_ramp(0.40 - 0.02 * min(k, 10)), 0, 0, 0, 0.1 * k, j * 0.05)
        if j % 2:
            assert not hit and len(g.history) == before
        blocked.append(g.apply(0.12, 0.3, j * 0.05)[0] == 0.0)
    assert blocked == [False] * 16 + [True] * 13 + [False] * 11


def test_timing_a_scan_gap_leaves_the_reference_too_old():
    # test_closing_guard.cpp ClosingTiming.AScanGapLeavesTheReferenceTooOldToJudge
    g = _short()
    for i in range(11):
        assert not g.add_scan(_ramp(0.40), 0, 0, 0, i * 0.05, i * 0.05)
    hits = [g.add_scan(_ramp(0.20 - 0.005 * m), 0, 0, 0, (21 + m) * 0.05, (21 + m) * 0.05)
            for m in range(8)]
    assert hits == [False] * 4 + [True] * 4
    assert len(g.history) <= 5


def test_static_ranges_ignores_nan_points_like_the_cpp_min():
    rays = np.full(360, 5.0, dtype=np.float32)
    rays[180] = np.nan
    out = static_ranges(rays, 0, 0, 0, 0, 0, 0, 0)
    assert math.isinf(out[180])
    assert out[179] == pytest.approx(5.0)


def test_path_filter_counts_only_points_ahead_inside_the_path():
    # 기록만 판(V2 · V3)의 걸러내기: 정면(0도) 점은 남고, 옆 40도 0.2 m 점(y = 0.13)은 |y| <= 0.10에서 빠진다
    def run(lo, hi, path_y):
        g = ClosingGuard(ClosingParams(0.26, 60.0, 0.2, 8.0, 0.04, 0.3, 2), path_y=path_y, lidar_xy=(-0.017, 0.0))
        return any(g.add_scan(_ramp(0.40 - 0.01 * i, lo, hi), 0, 0, 0, i * 0.05, i * 0.05) for i in range(18))
    assert run(178, 183, None) and run(178, 183, 0.10)
    assert run(218, 223, None) and not run(218, 223, 0.10)
