"""다가오면 멈춤 판정의 Python 사본(기록 재생용).

pode/pode_rl_controller/src/closing_guard.cpp의 ClosingGuard와 같은 판정이다: static_ranges, 시각으로 기준 스캔 고르기
(add_scan), judge, holding. 스캔을 360 레이로 바꾸는 scan_to_rays는 observation.cpp의 ray_beam · scan_to_rays와
같은 규칙이다(레이 k = base 기준 -180 + k 도, 가장 가까운 빔, 돌아오지 않았거나 range_min · range_max 밖이면 obs_max).
같음은 test_closing_parity.py가 closing_cases.json으로 본다.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

K_PI = 3.14159265358979323846
K_TWO_PI = 2.0 * K_PI
K_RAY_CAP = np.float32(100.0)


@dataclass
class ClosingParams:
    stop_range: float = 0.26
    half_width_deg: float = 60.0
    lookback_s: float = 1.0
    spread_deg: float = 4.0
    closing_mps: float = 0.08
    hold_s: float = 0.3
    min_rays: int = 2


def capped(rays):
    r = np.asarray(rays, dtype=np.float32)
    return np.where(np.isfinite(r), np.minimum(r, K_RAY_CAP), K_RAY_CAP).astype(np.float32)


def static_ranges(rays, x, y, yaw, x_now, y_now, yaw_now, spread_bins):
    """옛 스캔의 점들이 서 있었다면 지금 레이마다 보일 가장 가까운 거리."""
    r = np.asarray(rays, dtype=np.float32).astype(np.float64)
    n = r.size
    i = np.arange(n, dtype=np.float64)
    world = yaw + (-180.0 + i * 360.0 / n) * (K_PI / 180.0)
    px = x + r * np.cos(world) - x_now
    py = y + r * np.sin(world) - y_now
    bearing = np.arctan2(py, px) - yaw_now
    with np.errstate(invalid="ignore"):
        b = np.rint((bearing + K_PI) * (n / K_TWO_PI)).astype(np.int64) % n
    nearest = np.full(n, np.inf)
    # C++ std::min(nearest, nan)은 nearest를 남긴다: fmin이 같다(nan 레이는 capped가 먼저 없애므로 보통은 차이 없음)
    np.fmin.at(nearest, b, np.hypot(px, py))
    if spread_bins <= 0:
        return nearest
    out = nearest.copy()
    for d in range(1, spread_bins + 1):
        out = np.minimum(out, np.roll(nearest, d))
        out = np.minimum(out, np.roll(nearest, -d))
    return out


def caught_rays(near, min_rays):
    """걸림을 만든 레이 번호: 나란히 min_rays개 이상인 줄에 든 레이만(떨어진 낱 레이는 뺌, 배열 끝은 이어 보지 않음).
    비어 있지 않으면 걸린 것이다(C++ judge의 run >= min_rays와 같다)."""
    near = np.asarray(near, dtype=bool)
    out, start = [], None
    for i in range(near.size + 1):
        on = i < near.size and near[i]
        if on and start is None:
            start = i
        elif not on and start is not None:
            if i - start >= min_rays:
                out.extend(range(start, i))
            start = None
    return np.array(out, dtype=np.int64)


class _Frame:
    __slots__ = ("rays", "x", "y", "yaw", "stamp")

    def __init__(self, rays, x, y, yaw, stamp):
        self.rays, self.x, self.y, self.yaw, self.stamp = rays, x, y, yaw, stamp


class ClosingGuard:
    def __init__(self, p=None, keep_nan=False, path_y=None, lidar_xy=(0.0, 0.0)):
        self.p = p or ClosingParams()
        # 기록만(반사실 V2 · V3): path_y가 있으면 걸린 레이의 지금 점이 base 좌표 x > 0, |y| <= path_y일 때만 센다.
        # lidar_xy는 base에서 라이다 원점. C++ 판정은 None
        self.path_y = path_y
        self.lidar_xy = lidar_xy
        # 기록만(반사실): True면 nan 레이를 100 m로 바꾸지 않고 둔다. static_ranges가 nan 점을 버리므로
        # "돌아오지 않은 레이를 먼 점으로 보지 않기"와 같다. C++ 판정은 False
        self.keep_nan = keep_nan
        self.history = deque()
        self.have_hit = False
        self.last_hit = 0.0
        self.last_judge = None  # 마지막 판정의 걸린 레이 번호(기록용)

    def enabled(self):
        return self.p.stop_range > 0.0

    def reset(self):
        self.history.clear()
        self.have_hit = False
        self.last_hit = 0.0

    def add_scan(self, rays, x, y, yaw, stamp, now, mask=None):
        """mask(후보 B, 기본 None): 레이마다 참이면 이 스캔의 판정에서 그 레이는 걸리지 않는다. 쌓아 두는 레이는 바꾸지
        않는다(뒤 스캔의 기준으로는 그대로 쓰인다). None이면 지금 판정과 똑같다."""
        self.last_judge = None
        if not self.enabled():
            return False
        if self.history and not (stamp > self.history[-1].stamp):
            if stamp < self.history[-1].stamp:
                self.reset()
            return False
        r = capped(rays)
        if self.keep_nan:
            r = np.where(np.isnan(rays), np.float32(np.nan), r).astype(np.float32)
        cur = _Frame(r, x, y, yaw, stamp)
        ref = len(self.history)
        for k in range(len(self.history) - 1, -1, -1):
            if stamp - self.history[k].stamp >= self.p.lookback_s - 1e-6:
                ref = k
                break
        hit = False
        if ref < len(self.history):
            for _ in range(ref):
                self.history.popleft()
            age = stamp - self.history[0].stamp
            max_age = self.p.lookback_s + max(0.5 * self.p.lookback_s, 0.15)
            hit = age <= max_age and self.judge(self.history[0], cur, mask)
        self.history.append(cur)
        if hit:
            self.have_hit = True
            self.last_hit = now
        return hit

    def judge(self, ref, cur, mask=None):
        n = cur.rays.size
        if n == 0 or ref.rays.size != n:
            return False
        spread_bins = int(np.rint(self.p.spread_deg * n / 360.0))
        still = static_ranges(ref.rays, ref.x, ref.y, ref.yaw, cur.x, cur.y, cur.yaw, spread_bins)
        self.last_still = still  # 기록용
        dt = cur.stamp - ref.stamp
        stop = np.float32(self.p.stop_range)
        deg = -180.0 + np.arange(n) * 360.0 / n
        with np.errstate(invalid="ignore", divide="ignore"):
            closing = (still - cur.rays.astype(np.float64)) / dt
        near = ((np.abs(deg) <= self.p.half_width_deg + 1e-4) & (cur.rays < stop)
                & np.isfinite(closing) & (closing > self.p.closing_mps))
        if mask is not None:
            near &= ~np.asarray(mask, dtype=bool)
        if self.path_y is not None:
            th = np.radians(deg)
            r = cur.rays.astype(np.float64)
            with np.errstate(invalid="ignore"):
                bx = self.lidar_xy[0] + r * np.cos(th)
                by = self.lidar_xy[1] + r * np.sin(th)
                near &= (bx > 0.0) & (np.abs(by) <= self.path_y)
        caught = caught_rays(near, self.p.min_rays)
        if caught.size:
            self.last_judge = caught
            return True
        return False

    def holding(self, now):
        age = now - self.last_hit
        return self.have_hit and age >= 0.0 and age <= self.p.hold_s + 1e-6

    def apply(self, v, w, now):
        if v > 0.0 and self.holding(now):
            return 0.0, w
        return v, w


def scan_to_rays(ranges, angle_min, angle_increment, range_min, range_max, lidar_yaw,
                 n_rays=360, first_ray_deg=-180.0, ray_step_deg=1.0, obs_max=2.0):
    """observation.cpp ray_beam + scan_to_rays와 같은 규칙."""
    ranges = np.asarray(ranges, dtype=np.float64)
    n = ranges.size
    out = np.empty(n_rays, dtype=np.float32)
    for k in range(n_rays):
        theta = (first_ray_deg + k * ray_step_deg) * (K_PI / 180.0)
        rel = math.fmod(theta - lidar_yaw - angle_min, K_TWO_PI)
        if rel < 0.0:
            rel += K_TWO_PI
        i = int(math.floor(rel / angle_increment + 0.5))
        if i >= n:
            i = 0 if (K_TWO_PI - rel <= 0.5 * angle_increment) else -1
        r = ranges[i] if i >= 0 else math.inf
        if not math.isfinite(r) or r < range_min or r > range_max:
            r = obs_max
        out[k] = np.float32(min(r, obs_max))
    return out


def beam_index_table(n_beams, angle_min, angle_increment, lidar_yaw,
                     n_rays=360, first_ray_deg=-180.0, ray_step_deg=1.0):
    """scan_to_rays의 빔 고르기를 한 번만 계산해 둔다(같은 스캔 모양이면 결과가 같다)."""
    idx = np.empty(n_rays, dtype=np.int64)
    for k in range(n_rays):
        theta = (first_ray_deg + k * ray_step_deg) * (K_PI / 180.0)
        rel = math.fmod(theta - lidar_yaw - angle_min, K_TWO_PI)
        if rel < 0.0:
            rel += K_TWO_PI
        i = int(math.floor(rel / angle_increment + 0.5))
        if i >= n_beams:
            i = 0 if (K_TWO_PI - rel <= 0.5 * angle_increment) else -1
        idx[k] = i
    return idx


def rays_from_table(ranges, idx, range_min, range_max, obs_max=2.0, bad_value=None):
    """bad_value: 돌아오지 않은 레이 값(기본 obs_max = C++과 같음, 반사실 판은 nan)."""
    r = np.asarray(ranges, dtype=np.float64)
    v = np.where(idx >= 0, r[np.clip(idx, 0, None)], np.inf)
    bad = ~np.isfinite(v) | (v < range_min) | (v > range_max)
    v = np.where(bad, obs_max if bad_value is None else bad_value, v)
    return np.minimum(v, obs_max).astype(np.float32)
