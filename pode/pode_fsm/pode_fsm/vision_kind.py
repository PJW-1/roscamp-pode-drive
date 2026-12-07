# ---- 비전 판단 결과(vision/detections)로 막힘 종류 고르기. ROS를 쓰지 않는다 ----
from __future__ import annotations

import math
from dataclasses import dataclass

UNKNOWN = "unknown"
KINDS = ("person", "object", "robot")
LOST = ("camera_lost", "scan_lost")


@dataclass(frozen=True)
class VisionParams:
    stale_s: float = 0.5
    score_min: float = 0.5
    match_m: float = 0.15


def from_msg(msg) -> tuple:
    """Detection3DArray → ((class_id, score, x, y), ...). 결과가 없는 detection은 뺀다."""
    out = []
    for d in msg.detections:
        if not d.results:
            continue
        h = d.results[0].hypothesis
        p = d.bbox.center.position
        out.append((str(h.class_id), float(h.score), float(p.x), float(p.y)))
    return tuple(out)


def is_unknown(rx, now: float, stale_s: float) -> bool:
    """rx = (받은 단조 시각, from_msg 결과) 또는 None. 끊김 · 오래됨 · camera_lost · scan_lost면 모름."""
    if rx is None:
        return True
    at, items = rx
    if now - at > stale_s:
        return True
    return any(item[0] in LOST for item in items)


def kind_at(point, pose, items, params: VisionParams) -> str:
    """map 좌표 point에서 match_m 안의 가장 가까운 판단 결과 종류. pose = (x, y, yaw, ...) map 기준."""
    x0, y0, yaw = pose[0], pose[1], pose[2]
    c, s = math.cos(yaw), math.sin(yaw)
    best, best_d = UNKNOWN, math.inf
    for kind, score, bx, by in items:
        if kind not in KINDS or not score >= params.score_min:  # NaN도 뺀다
            continue
        # base_footprint(앞 +, 왼쪽 +) → map
        mx, my = x0 + c * bx - s * by, y0 + s * bx + c * by
        d = math.hypot(mx - point[0], my - point[1])
        if d <= params.match_m and d < best_d:
            best, best_d = kind, d
    return best


def blocked_kind(point, pose, rx, params: VisionParams | None, now: float) -> str:
    """BLOCKED 보고의 obstacle_kind. params가 None(끔)이거나 모름이면 unknown."""
    if params is None or pose is None or is_unknown(rx, now, params.stale_s):
        return UNKNOWN
    return kind_at(point, pose, rx[1], params)
