"""Person velocity from vision detections: the reference rule (numpy, no torch, no ROS).

Port of the real node's tracker, branch feat/agent-recovery-person-tracks at ce0122630:
pode/pode_vision/pode_vision/tracks.py (CVKalman, TrackParams, Tracker.snapshot "valid") and
pode/pode_vision/pode_vision/track_node.py (which detections feed a track, "now", "alive"). An exact copy
of tracks.py is kept as fixtures/real_tracks_ce0122630.py; test_person_velocity.py checks this module
against it. The Isaac env uses the vectorized twin person_velocity_torch.py (checked equal to this one).

Real rule, as ported here:
  - Constant-velocity Kalman filter per track, state (x, y, vx, vy) in odom; measurement std 0.05 m,
    accel std 0.15 m/s^2, initial velocity std 0.20 m/s; covariance update in Joseph form.
  - A detection updates its track if its Mahalanobis distance^2 to the prediction is <= 9.21 (gate).
  - A track not updated for more than 0.5 s (reset_gap) is dropped, at an update (by the frame stamp) and
    at every snapshot (by now); the next detection starts a new one. The sim snapshots every control step
    (velocity()), the real node at 10 Hz.
  - valid = samples >= 5 and (last update - first) >= 0.3 s and 0 <= age <= 0.5 s (max_age), and the node
    is "alive": the last detection message (even an empty one) arrived at most 0.5 s ago.
  - age = now - stamp of the last update, with now = (scan stamp of the newest frame used) + (its scan-to-
    receive lag, set to 0 when outside -0.05..2.0 s = clocks out of sync) + (node clock - receive time).
    With synced clocks that is the node clock now, so the age includes the vision latency (ce0122630).
    "alive" uses the node clock too.
  - Velocity = (vx, vy) of the filter state (estimate at the last update).
Deliberate differences (the sim vision model holds one target per frame, format doc 1):
  1. One track per robot, fed by frames whose target is classified "person". The real Tracker keeps a
     track per object and kind (all lidar clusters within 1 m, +-31 deg; Hungarian matching since
     ce0122630, which is the same as plain gating for one detection per kind) and starts a NEW track for a
     detection outside every gate. Here a gate-rejected detection leaves the track unchanged
     (CVKalman.update "REJECT") and is otherwise dropped. So if the held target jumps to another person
     outside the gate, the sim keeps giving the old person's (still valid) velocity until it ages out, while
     the real node has a new, not yet valid track for the new person beside the old one.
  2. Times are whole control steps (20 Hz) converted to seconds; comparisons on durations (reset gap,
     min duration, age) use EPS_S so that 10 steps count as 0.5 s and 6 steps as 0.3 s.
  3. Sim clocks are synced, so "now" is the current control step (the clock_off branch never applies);
     "alive" comes from the steps at which a non-missed frame arrived.
  4. Range and rate: the sim vision model sees 0.15-1.5 m and updates at 20 Hz without rounding; the real
     detector sees up to 1.0 m (+-31 deg) and the node publishes at 10 Hz with values rounded to 1 mm(/s).
Output cells (unchanged): velocity rotated into the robot heading now (forward, left), / 0.2 m/s,
clamped, zeros when not valid (task_spec.person_vel_block).
"""

from __future__ import annotations

import math

import numpy as np

SOURCE = "feat/agent-recovery-person-tracks ce0122630 pode/pode_vision/pode_vision/tracks.py, track_node.py"
MEAS_STD = 0.05
ACCEL_STD = 0.15
INIT_VEL_STD = 0.20
MAX_AGE_S = 0.5
RESET_GAP_S = 0.5
MIN_SAMPLES = 5
MIN_DURATION_S = 0.3
GATE = 9.21
EPS_S = 1e-6  # step-quantized durations (difference 2 above)

H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
R = np.eye(2) * MEAS_STD**2


def detection_point(rx: float, ry: float, ryaw: float, dist: float, bearing: float) -> tuple[float, float]:
    """Point at (dist, bearing) from a robot at (rx, ry, ryaw), in the robot's fixed (odom) frame."""
    a = ryaw + bearing
    return rx + dist * math.cos(a), ry + dist * math.sin(a)


def to_heading(vx: float, vy: float, yaw: float) -> tuple[float, float]:
    """Fixed-frame velocity -> (forward, left) in a robot heading yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy


class PersonVelocityTracker:
    """One person track per robot (CVKalman of the real node)."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.x = self.P = self.stamp = self.start = None
        self.samples = 0

    def _init(self, z, t) -> None:
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.P = np.diag([MEAS_STD**2] * 2 + [INIT_VEL_STD**2] * 2)
        self.stamp = self.start = t
        self.samples = 1

    def add(self, t: float, x: float, y: float) -> str:
        """A person detection captured (scanned) at t, at (x, y) in odom. Returns the real status word."""
        if self.x is None:
            self._init((x, y), t)
            return "INIT"
        dt = t - self.stamp
        if dt <= 0:
            return "OLD"
        if dt > RESET_GAP_S + EPS_S:
            self._init((x, y), t)
            return "RESET"
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0.0], [0.0, dt * dt / 2], [dt, 0.0], [0.0, dt]])
        Q = ACCEL_STD**2 * (G @ G.T)
        xp = F @ self.x
        Pp = F @ self.P @ F.T + Q
        r = np.array([x, y]) - H @ xp
        S = H @ Pp @ H.T + R
        d2 = float(r @ np.linalg.solve(S, r))
        if d2 > GATE:
            return "REJECT"
        K = np.linalg.solve(S, H @ Pp).T
        self.x = xp + K @ r
        A = np.eye(4) - K @ H
        P = A @ Pp @ A.T + K @ R @ K.T
        self.P = (P + P.T) / 2
        self.stamp = t
        self.samples += 1
        return "UPDATE"

    def valid(self, now: float, alive: bool = True) -> bool:
        if self.x is None or not alive:
            return False
        age = now - self.stamp
        return (
            self.samples >= MIN_SAMPLES
            and self.stamp - self.start >= MIN_DURATION_S - EPS_S
            and -EPS_S <= age <= MAX_AGE_S + EPS_S
        )

    def prune(self, now: float) -> None:
        """Tracker.prune at snapshot time: drop the track if not updated for more than reset_gap by now.
        A late frame captured before now then starts a new track (real) instead of updating this one."""
        if self.x is not None and now - self.stamp > RESET_GAP_S + EPS_S:
            self.reset()

    def velocity(self, now: float, alive: bool = True) -> tuple[float, float, bool]:
        """(vx, vy, valid) in odom; (0, 0, False) when not valid. Prunes first, like Tracker.snapshot."""
        self.prune(now)
        if not self.valid(now, alive):
            return 0.0, 0.0, False
        return float(self.x[2]), float(self.x[3]), True

    def heading_velocity(self, now: float, yaw: float, alive: bool = True) -> tuple[float, float, bool]:
        """(forward, left, valid) m/s in the robot heading yaw now."""
        vx, vy, ok = self.velocity(now, alive)
        if not ok:
            return 0.0, 0.0, False
        f, l_ = to_heading(vx, vy, yaw)
        return f, l_, True
