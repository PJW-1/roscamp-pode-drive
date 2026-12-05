"""tray_scan_probe.find_clusters: 서 있는 로봇의 scan에서 가까운 점 덩어리를 찾는다(ROS 없이)."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "real_pode"))
from tray_scan_probe import find_clusters, suggest  # noqa: E402

INC = math.radians(1.0)
AMIN = -math.pi


def _scans(n_scans=10, **near):
    """360빔, 기본 2 m. near = {빔 번호: 거리}."""
    base = np.full((n_scans, 360), 2.0)
    for i, r in near.items():
        base[:, int(i[1:])] = r
    return base


def test_two_pillar_groups_are_found_with_their_angle_and_range():
    scans = _scans(**{f"b{i}": 0.07 for i in range(141, 146)}, **{f"b{i}": 0.06 for i in range(210, 214)})
    c = find_clusters(scans, AMIN, INC, 0.25)
    assert [x["beams"] for x in c] == [5, 4]
    assert abs(c[0]["angle_lo_deg"] - -39.0) < 1e-6 and abs(c[0]["angle_hi_deg"] - -35.0) < 1e-6
    assert abs(c[0]["r_median"] - 0.07) < 1e-9 and abs(c[1]["r_max"] - 0.06) < 1e-9


def test_a_beam_near_in_too_few_scans_is_not_a_cluster():
    scans = _scans()
    scans[:3, 100] = 0.1  # 10장 중 3장
    assert find_clusters(scans, AMIN, INC, 0.25) == []


def test_nan_and_inf_never_count():
    scans = _scans()
    scans[:, 50] = math.nan
    scans[:, 51] = math.inf
    assert find_clusters(scans, AMIN, INC, 0.25) == []


def test_a_cluster_across_pi_is_one_cluster_with_lo_above_hi():
    scans = _scans(**{f"b{i}": 0.1 for i in (358, 359, 0, 1)})
    [c] = find_clusters(scans, AMIN, INC, 0.25)
    assert c["beams"] == 4 and c["angle_lo_deg"] > 170.0 and c["angle_hi_deg"] < -170.0


def test_suggest_adds_a_margin_and_joins_windows():
    scans = _scans(**{f"b{i}": 0.07 for i in range(141, 146)})
    windows, rng = suggest(find_clusters(scans, AMIN, INC, 0.25))
    assert windows == "-40.0,-34.0" and abs(rng - 0.10) < 1e-9
    assert suggest([]) == ("", 0.0)


def test_suggest_margin_wraps_through_180_instead_of_clamping():
    scans = _scans(**{f"b{i}": 0.1 for i in (358, 359, 0, 1)})  # 178..-179 deg
    windows, _ = suggest(find_clusters(scans, AMIN, INC, 0.25))
    assert windows == "177.0,-178.0"
    scans = _scans(**{f"b{i}": 0.1 for i in range(0, 3)})  # -180..-178 deg
    windows, _ = suggest(find_clusters(scans, AMIN, INC, 0.25))
    assert windows == "179.0,-177.0"
