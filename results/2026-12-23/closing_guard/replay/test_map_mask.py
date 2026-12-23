"""후보 B(README 3.3절) 지도 가림 시험: 가린 레이는 걸리지 않고, 쌓아 두는 레이는 바뀌지 않으며, 가림이 없으면 지금과 같다.

실행: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_map_mask.py
"""
import json
import math

import numpy as np

from closing_guard import ClosingGuard, ClosingParams
from replay_closing import Track, map_mask
from test_closing_parity import FIXTURE, rays_of


def _ramp(front_m, lo=172, hi=189):
    r = np.ones(360, dtype=np.float32)
    r[lo:hi] = front_m
    return r


def _guard():
    return ClosingGuard(ClosingParams(0.26, 60.0, 0.2, 8.0, 0.04, 0.3, 2))


def _approach(mask_at=None, mask=None):
    """정면 172 ~ 188 레이가 0.40 m에서 0.01 m씩 다가온다. mask_at 스텝에만 mask를 준다(None이면 늘)."""
    g = _guard()
    hits, hist = [], []
    for i in range(18):
        m = mask if (mask_at is None or i == mask_at) else None
        hits.append(g.add_scan(_ramp(0.40 - 0.01 * i), 0, 0, 0, i * 0.05, i * 0.05, m))
        hist.append(g.history[-1].rays.copy())
    return hits, hist


def test_masked_rays_cannot_trigger():
    front = np.zeros(360, dtype=bool)
    front[172:189] = True
    assert any(_approach()[0])
    assert not any(_approach(mask=front)[0])
    # 줄을 가운데서 끊어도 남은 쪽이 min_rays 이상이면 걸린다: 가린 레이만 빠진다
    half = np.zeros(360, dtype=bool)
    half[172:181] = True
    assert any(_approach(mask=half)[0])


def test_mask_does_not_change_the_stored_rays():
    front = np.zeros(360, dtype=bool)
    front[172:189] = True
    plain_hits, plain_hist = _approach()
    k = plain_hits.index(True)
    masked_hits, masked_hist = _approach(mask_at=k, mask=front)
    assert not masked_hits[k]
    # 가린 스텝 말고는 걸림이 같고, 쌓아 둔 레이는 모든 스텝에서 같다(가린 스캔도 뒤의 기준으로 그대로 쓰인다)
    assert masked_hits[:k] == plain_hits[:k] and masked_hits[k + 1:] == plain_hits[k + 1:]
    for a, b in zip(plain_hist, masked_hist):
        assert np.array_equal(a, b)


def test_no_mask_or_all_false_mask_matches_the_recorded_decisions():
    f = json.loads(FIXTURE.read_text())
    for sc in f["scenes"]:
        for mask in (None, np.zeros(360, dtype=bool)):
            g = ClosingGuard(ClosingParams(**sc["params"]))
            for k, st in enumerate(sc["steps"]):
                if k < sc["first_step"]:
                    continue
                t = st["stamp"]
                hit = g.add_scan(rays_of(st["rays"]), st["origin"][0], st["origin"][1], st["yaw"], t, t, mask)
                assert hit == st["hit"], (sc["name"], k)


class _Wall:
    """x >= 1.0인 곳이 벽: 거리 = max(0, 1.0 - x)."""

    def dist_at(self, x, y):
        return np.maximum(0.0, 1.0 - np.asarray(x, dtype=float))


def _rb(yaw_map=0.0):
    # base는 odom (0.5, 0, 0), map -> odom은 yaw_map 회전. 라이다는 base에서 (-0.017, 0, pi)
    return dict(odom_tf=Track([(0.4, 0.5, 0.0, 0.0), (0.6, 0.5, 0.0, 0.0)]),
                map_tf=Track([(0.0, 0.0, 0.0, yaw_map)]), lidar=(-0.017, 0.0, math.pi))


def test_map_mask_uses_ray_bearing_in_the_base_frame_from_the_lidar_origin():
    rays = np.full(360, 2.0, dtype=np.float32)
    rays[180] = 0.517       # 정면: 라이다 x 0.483 + 0.517 = 지도 x 1.0 (벽 위)
    rays[181] = 0.40        # 1도: 지도 x 약 0.883 (벽에서 0.117)
    rays[0] = 0.3           # 뒤: 지도 x 0.183
    rays[179] = np.nan      # 돌아오지 않음: 가리지 않는다
    m = map_mask(_rb(), 0.5, rays, _Wall(), 0.05)
    assert m[180] and not m[181] and not m[0] and not m[179]
    # 2.0 m 레이(기준 판의 돌아오지 않은 빔)도 유한하므로 끝점이 벽 근처면 가려진다(멀어서 걸릴 일은 없다)
    assert m[200]
    # map -> odom이 90도 돌면 정면 레이 끝점은 지도 (0, 1)쯤: 벽에서 멀다
    assert not map_mask(_rb(math.pi / 2), 0.5, rays, _Wall(), 0.05)[180]


def test_map_mask_without_a_map_pose_masks_nothing():
    rb = _rb()
    rb["map_tf"] = Track([(5.0, 0.0, 0.0, 0.0)])  # 스캔 뒤에야 AMCL이 나옴
    assert map_mask(rb, 0.5, np.full(360, 0.2, dtype=np.float32), _Wall(), 0.05) is None
