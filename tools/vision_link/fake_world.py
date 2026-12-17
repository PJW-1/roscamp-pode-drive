"""비전 연결 헤드리스의 가짜 세계: 움직이는 물체, 돌아가는 길을 짜는 가짜 Nav2, 팀 avoid_node 흉내.

pode_fsm 시험의 FakeNav를 쓴다. Nav2 목표에서는 1 s마다 길을 다시 짜고(plan_kept), 물체가 길을 막으면 옆으로 돌아간다.
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path as File

REPO = File(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "pode" / "pode_fsm" / "test"))

from fake_nav import FakeNav  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from rclpy.node import Node  # noqa: E402
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose  # noqa: E402

ROBOT_R = 0.0845  # pode 발자국의 가장 먼 모서리(nav2_params.yaml)
CLEAR_M = 0.20  # 돌아가는 길이 물체 중심에서 떨어지는 거리(발자국 + 팽창)
SIDE_M = 0.18  # 곧은 길이 물체에서 이 안이면 돌아간다
STEP_M = 0.05
FOV, RANGE_M = math.radians(31.0), 1.0  # avoid.yaml hfov_deg 62, detect_range_m 1.0


# ---- 길 위 물체: 로봇 중심이 겉면에서 wake_m 안에 오면 leave_s 뒤 옆으로 speed로 움직인다 ----
class Thing:
    def __init__(self, kind, at, side, radius, leave_s=None, speed=0.0, wake_m=0.70, far_m=1.0):
        self.kind, self.at, self.side, self.radius = kind, tuple(at), side, radius
        self.leave_s, self.speed, self.wake_m, self.far_m = leave_s, speed, wake_m, far_m
        self.woken = self.near = None
        self.min_gap = math.inf

    def step(self, now, pose):
        d = math.dist(pose[:2], self.where(now))
        self.min_gap = min(self.min_gap, d - self.radius - ROBOT_R)
        if self.near is None and d <= 1.2:
            self.near = now
        if self.woken is None and math.dist(pose[:2], self.at) - self.radius <= self.wake_m:
            self.woken = now

    def where(self, now):
        if self.woken is None or self.leave_s is None or now < self.woken + self.leave_s:
            return self.at
        gone = min(self.far_m, self.speed * (now - self.woken - self.leave_s))
        return self.at[0] + self.side[0] * gone, self.at[1] + self.side[1] * gone


# ---- 가짜 Nav2: 물체를 돌아가는 길 ----
def around(a, b, things):
    """a → b 곧은 길. 물체가 SIDE_M 안이면 그 옆 CLEAR_M을 지나는 점을 넣는다."""
    length = math.dist(a, b)
    if length < 1e-6:
        return [b]
    ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    via = []
    for x, y in things:
        s = (x - a[0]) * ux + (y - a[1]) * uy
        off = -(x - a[0]) * uy + (y - a[1]) * ux
        if 0.0 < s < length and abs(off) < SIDE_M:
            k = off - CLEAR_M if off >= 0.0 else off + CLEAR_M
            for ds in (-0.15, 0.15):
                t = min(max(s + ds, 0.0), length)
                via.append((t, (a[0] + ux * t - uy * k, a[1] + uy * t + ux * k)))
    corners = [a, *(p for _, p in sorted(via)), b]
    out = []
    for p, q in zip(corners, corners[1:], strict=False):
        n = max(1, math.ceil(math.dist(p, q) / STEP_M))
        out += [(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n)
                for i in range(1, n + 1)]
    return out


class RouteNav(FakeNav):
    def __init__(self, things, **kw):
        super().__init__(**kw)
        self.things = things
        self._goal = None
        self._kept = self.create_publisher(Path, "plan_kept", 1)
        self.create_timer(1.0, self._replan)
        self.create_timer(0.02, self._move_things)

    def _move_things(self):
        now = time.monotonic()
        with self.lock:
            pose = tuple(self.pose)
            for t in self.things:
                t.step(now, pose)
            near = min(self.things, key=lambda t: math.dist(t.where(now), pose[:2]), default=None)
            self.obstacle = near.where(now) if near is not None and near.kind else None

    def _accepted_nav_goal(self, handle):
        p = handle.request.pose.pose
        self._goal = (p.position.x, p.position.y,
                      2 * math.atan2(p.orientation.z, p.orientation.w))
        super()._accepted_nav_goal(handle)
        self._replan()

    def _replan(self):
        now = time.monotonic()
        with self.lock:
            if not self.navigating or self.current is None or self._goal is None:
                return
            here, (gx, gy, yaw) = tuple(self.pose[:2]), self._goal
            # 라이다가 보는 1.5 m 안의 물체만 피한다
            seen = [w for t in self.things if math.dist(w := t.where(now), here) <= 1.5]
            points = around(here, (gx, gy), seen)
            self.path, self.index = [(x, y, yaw) for x, y in points], 0
        msg = Path()
        msg.header.frame_id, msg.header.stamp = "map", self.get_clock().now().to_msg()
        for x, y in (here, *points):
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self._kept.publish(msg)


# ---- 팀 avoid_node 흉내: 10 Hz, 시야 안 덩어리마다 로봇 쪽 가장 가까운 점 ----
class FakeVision(Node):
    def __init__(self, nav, walls, cut):
        super().__init__("avoid_node")
        self.nav, self.walls, self.cut = nav, walls, cut
        self.sent = 0
        self._pub = self.create_publisher(Detection3DArray, "vision/detections", 5)
        self.create_timer(0.1, self._publish)

    def _publish(self):
        now = time.monotonic()
        with self.nav.lock:
            x, y, yaw = self.nav.pose
        # 끊김 장면: 첫 물체에 1.2 m로 다가간 때부터 검출이 오지 않는다
        if self.cut and any(t.near is not None for t in self.nav.things):
            return
        msg = Detection3DArray()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), "base_footprint"
        clusters = [(t.kind, 0.9, t.where(now), t.radius) for t in self.nav.things]
        clusters += [("unknown", 0.0, w, 0.02) for w in self.walls]
        for kind, score, (px, py), radius in clusters:
            d = math.dist((px, py), (x, y))
            k = max(d - radius, 0.01) / max(d, 0.01)  # 로봇 쪽 겉면
            dx, dy = (px - x) * k, (py - y) * k
            bx = math.cos(yaw) * dx + math.sin(yaw) * dy
            by = -math.sin(yaw) * dx + math.cos(yaw) * dy
            if bx <= 0.0 or abs(math.atan2(by, bx)) > FOV or math.hypot(bx, by) > RANGE_M:
                continue
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = kind, score
            det = Detection3D(header=msg.header, results=[hyp])
            det.bbox.center.position.x, det.bbox.center.position.y = bx, by
            msg.detections.append(det)
        self._pub.publish(msg)
        self.sent += 1
