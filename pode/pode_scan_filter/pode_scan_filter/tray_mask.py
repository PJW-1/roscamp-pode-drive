# ---- 자기 몸(트레이 기둥) 점을 각도 창과 거리로 지우는 순수 함수 ----
import math
import re

import numpy as np

EDGE_RAD = 1e-9
# 지울 거리의 상한(m). 이보다 먼 곳은 몸 밖이라 진짜 장애물이 가려질 수 있다
MAX_TRAY_RANGE_M = 0.15
TWO_PI = 2.0 * math.pi
NUMBER = re.compile(r"-?([0-9]+\.?[0-9]*|\.[0-9]+)$")


# ---- 창 목록 "lo,hi; lo,hi"(도, 라이다 scan 각) 읽기. lo > hi면 ±180도를 지나는 창 ----
def parse_windows(text: str) -> list:
    # 공백(줄바꿈·탭 포함)은 어디에도 받지 않는다. start.sh도 같은 규칙이다
    if re.search(r"\s", text):
        raise ValueError("tray windows must not contain whitespace")
    out = []
    for part in text.split(";"):
        if not part.strip():
            continue
        pair = part.split(",")
        if len(pair) != 2 or not all(NUMBER.match(x.strip()) for x in pair):
            raise ValueError(f"window '{part.strip()}': use 'lo,hi', each a plain decimal in degrees")
        lo, hi = float(pair[0]), float(pair[1])
        if abs(lo) > 180.0 or abs(hi) > 180.0:
            raise ValueError(f"window '{part.strip()}': angles must be finite and within +-180")
        out.append((lo, hi))
    return out


# ---- 창 안이고 max_range_m보다 가까운 빔을 NaN으로(costmap은 NaN을 무시한다) ----
def drop_self_points(ranges, angle_min, angle_increment, windows, max_range_m) -> np.ndarray:
    r = np.asarray(ranges, dtype=float).copy()
    if not windows or not len(r):
        return r
    angle = angle_min + angle_increment * np.arange(len(r))
    inside = np.zeros(r.shape, dtype=bool)
    for lo_deg, hi_deg in windows:
        lo, hi = math.radians(lo_deg), math.radians(hi_deg)
        width = hi - lo if lo <= hi else hi - lo + TWO_PI
        if width >= TWO_PI - EDGE_RAD:
            inside[:] = True
            continue
        # lo에서 반시계로 잰 각이 창 폭 안이면 안이다(±180도와 ±360도 표기에 상관없이 같은 방향은 같다)
        off = np.mod(angle - lo, TWO_PI)
        inside |= (off <= width + EDGE_RAD) | (off >= TWO_PI - EDGE_RAD)
    near = np.zeros(r.shape, dtype=bool)
    finite = np.isfinite(r)
    near[finite] = r[finite] < max_range_m
    r[inside & near] = math.nan
    return r
