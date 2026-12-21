"""Person velocity from vision detections: the reference rule (plain Python, no torch).

A future ROS node should use this module as-is (or port it line for line); the Isaac env uses the
vectorized twin in person_velocity_torch.py, and test_person_velocity.py checks both give the same
numbers. Rationale and the assumptions the real node must match: docs/rl_person_velocity_2026-12-21.md.

Input per vision frame that carries a TARGET of kind "person" (format doc 1-3):
  stamp t (capture time, s), distance_m and bearing_rad in the robot base frame (left +), and the
  robot pose (x, y, yaw) in a fixed frame (odom) at that capture time.
Rule:
  1. Detection point in the fixed frame: robot pose at t + (distance, bearing).
  2. Association: the point joins the track if it lies within GATE_M + GATE_SPEED_MPS * (t - t_last)
     of the track's newest point. Otherwise it replaces the track only if the track is stale
     (t - t_last > MAX_AGE_S); a fresh track ignores it (a one-frame misclassified cart).
  3. Window: points with stamp >= t_last - WINDOW_S.
  4. Velocity: least-squares slope of x(t) and y(t) over the window.
  5. Valid: at least MIN_DETS points, span (t_last - t_first) >= MIN_SPAN_S, and now - t_last <= MAX_AGE_S.
  6. Output: velocity rotated into the robot heading now (forward, left); zero when not valid.
"""

from __future__ import annotations

import math

WINDOW_S = 1.0
MIN_DETS = 4
MIN_SPAN_S = 0.4
MAX_AGE_S = 0.5  # same as the vision block (task_spec.VISION_MAX_AGE_S)
GATE_M = 0.15
GATE_SPEED_MPS = 0.3
EPS_S = 1e-6  # time comparisons (the env uses whole control steps)


def detection_point(rx: float, ry: float, ryaw: float, dist: float, bearing: float) -> tuple[float, float]:
    """Point at (dist, bearing) from a robot at (rx, ry, ryaw), in the robot's fixed frame."""
    a = ryaw + bearing
    return rx + dist * math.cos(a), ry + dist * math.sin(a)


def to_heading(vx: float, vy: float, yaw: float) -> tuple[float, float]:
    """Fixed-frame velocity -> (forward, left) in a robot heading yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy


class PersonVelocityTracker:
    """One tracked person per robot."""

    def __init__(self) -> None:
        self.pts: list[tuple[float, float, float]] = []  # (t, x, y), oldest first

    def reset(self) -> None:
        self.pts = []

    def add(self, t: float, x: float, y: float) -> None:
        """A person detection captured at t, at (x, y) in the fixed frame."""
        if self.pts:
            t0, x0, y0 = self.pts[-1]
            near = math.hypot(x - x0, y - y0) <= GATE_M + GATE_SPEED_MPS * (t - t0)
            if not near:
                if t - t0 <= MAX_AGE_S + EPS_S:
                    return  # fresh track: ignore the outlier
                self.pts = []
        self.pts.append((t, x, y))
        self.pts = [p for p in self.pts if p[0] >= t - WINDOW_S - EPS_S]

    def velocity(self, now: float) -> tuple[float, float, bool]:
        """(vx, vy, valid) in the fixed frame; (0, 0, False) when not valid."""
        pts = self.pts
        if (
            len(pts) < MIN_DETS
            or pts[-1][0] - pts[0][0] < MIN_SPAN_S - EPS_S
            or now - pts[-1][0] > MAX_AGE_S + EPS_S
        ):
            return 0.0, 0.0, False
        n = len(pts)
        tm = sum(p[0] for p in pts) / n
        xm = sum(p[1] for p in pts) / n
        ym = sum(p[2] for p in pts) / n
        stt = sum((p[0] - tm) ** 2 for p in pts)
        vx = sum((p[0] - tm) * (p[1] - xm) for p in pts) / stt
        vy = sum((p[0] - tm) * (p[2] - ym) for p in pts) / stt
        return vx, vy, True

    def heading_velocity(self, now: float, yaw: float) -> tuple[float, float, bool]:
        """(forward, left, valid) m/s in the robot heading yaw now."""
        vx, vy, ok = self.velocity(now)
        if not ok:
            return 0.0, 0.0, False
        f, l_ = to_heading(vx, vy, yaw)
        return f, l_, True
