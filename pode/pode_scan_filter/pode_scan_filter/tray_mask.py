# ---- 자기 몸(트레이 기둥) 점을 각도 창과 거리로 지우는 순수 함수 ----
import math

import numpy as np

EDGE_RAD = 1e-9


# ---- 창 목록 "lo,hi; lo,hi"(도, 라이다 scan 각) 읽기. lo > hi면 ±180도를 지나는 창 ----
def parse_windows(text: str) -> list:
    out = []
    for part in text.split(";"):
        if not part.strip():
            continue
        pair = part.split(",")
        if len(pair) != 2:
            raise ValueError(f"window '{part.strip()}': use 'lo,hi' in degrees")
        lo, hi = float(pair[0]), float(pair[1])
        if not (math.isfinite(lo) and math.isfinite(hi)) or abs(lo) > 180.0 or abs(hi) > 180.0:
            raise ValueError(f"window '{part.strip()}': angles must be finite and within +-180")
        out.append((lo, hi))
    return out


def _wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


# ---- 창 안이고 max_range_m보다 가까운 빔을 NaN으로(costmap은 NaN을 무시한다) ----
def drop_self_points(ranges, angle_min, angle_increment, windows, max_range_m) -> np.ndarray:
    r = np.asarray(ranges, dtype=float).copy()
    if not windows or not len(r):
        return r
    angle = _wrap(angle_min + angle_increment * np.arange(len(r)))
    inside = np.zeros(r.shape, dtype=bool)
    for lo_deg, hi_deg in windows:
        lo, hi = math.radians(lo_deg), math.radians(hi_deg)
        if lo <= hi:
            inside |= (angle >= lo - EDGE_RAD) & (angle <= hi + EDGE_RAD)
        else:
            inside |= (angle >= lo - EDGE_RAD) | (angle <= hi + EDGE_RAD)
    near = np.zeros(r.shape, dtype=bool)
    finite = np.isfinite(r)
    near[finite] = r[finite] < max_range_m
    r[inside & near] = math.nan
    return r
