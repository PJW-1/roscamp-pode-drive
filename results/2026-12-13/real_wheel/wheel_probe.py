#!/usr/bin/env python3
"""B2 바퀴 모양 확인(사용자 12-13 18:30): one_pode에서 cmd_vel을 직접 보내 직진 1 m · 제자리 회전 360° 둘 · 원호 한 바퀴를
돌고, 바퀴 주행 기록(/<ns>/odom)과 Gazebo 참 자세(/<ns>/sim/truth)를 견준다. Nav2는 goal이 없어 cmd_vel을 내지 않는다.

  python3 wheel_probe.py --ns pode1 --out probe.json
v7 O_OUT(0.18, 0.62, yaw 0)에서 시작한다: 앞으로 0.18 m(옮기기) → 원호(시계 방향, 반지름 0.15 m, 중심 (0.36, 0.47)) →
참 자세로 (0.36, 0.62, 0)에 다시 맞추기 → 직진 1 m(y 0.62 통로) → 제자리 회전 +1 rad/s 360° → -2 rad/s 360°.
잰 구간마다 명령 전 1.5 s 멈춤과 명령 뒤 1.5 s 멈춤 끝의 자세를 쓴다(시각은 모두 시뮬 시각).
"""
import argparse
import json
import math
import time
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

SETTLE_S = 1.5
CMD_HZ = 20.0
# (이름, v m/s, w rad/s, 초) 또는 (이름, "goto", (x, y, yaw)). 이름이 _로 시작하면 재지 않는 옮기기
STEPS = [
    ("_forward", 0.12, 0.0, 0.18 / 0.12),
    ("arc", 0.12, -0.8, 2 * math.pi / 0.8),
    ("_align", "goto", (0.36, 0.62, 0.0)),
    ("straight", 0.12, 0.0, 1.0 / 0.12),
    ("rot_slow", 0.0, 1.0, 2 * math.pi / 1.0),
    ("rot_fast", 0.0, -2.0, 2 * math.pi / 2.0),
]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def wheel_collisions(urdf: str) -> dict:
    """바퀴 링크마다 충돌 모양 목록: 종류, 반지름, 길이, 몸 기준 |y| 안쪽 · 바깥쪽(원통·구)."""
    root = ET.fromstring(urdf)
    out = {}
    for name in ("l_wheel", "r_wheel"):
        joint_y = 0.0
        for joint in root.iter("joint"):
            child, origin = joint.find("child"), joint.find("origin")
            if child is not None and child.get("link") == name and origin is not None:
                joint_y = float(origin.get("xyz", "0 0 0").split()[1])
        link = next(link for link in root.iter("link") if link.get("name") == name)
        shapes = []
        for c in link.findall("collision"):
            origin = c.find("origin")
            y = joint_y + (float(origin.get("xyz", "0 0 0").split()[1]) if origin is not None else 0.0)
            g = c.find("geometry")
            cyl, ball = g.find("cylinder"), g.find("sphere")
            if cyl is not None:
                r, half = float(cyl.get("radius")), float(cyl.get("length")) / 2
                shapes.append({"type": "cylinder", "radius": r, "length": 2 * half,
                               "y_in": round(abs(y) - half, 6), "y_out": round(abs(y) + half, 6)})
            elif ball is not None:
                r = float(ball.get("radius"))
                shapes.append({"type": "sphere", "radius": r, "y_in": round(abs(y) - r, 6),
                               "y_out": round(abs(y) + r, 6)})
            else:
                shapes.append({"type": "other"})
        out[name] = shapes
    return out


class Probe(Node):
    def __init__(self, ns: str):
        super().__init__("wheel_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.ns = ns
        self.cmd = self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
        self.odom, self.truth, self.desc = [], [], None
        self.create_subscription(Odometry, f"/{ns}/odom", lambda m: self.odom.append(self._row(m)), 50)
        self.create_subscription(Odometry, f"/{ns}/sim/truth", lambda m: self.truth.append(self._row(m)), 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, f"/{ns}/robot_description", self._desc, latched)

    @staticmethod
    def _row(m):
        p = m.pose.pose
        return (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                yaw_of(p.orientation))

    def _desc(self, m):
        self.desc = m.data

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds: float, v=0.0, w=0.0):
        """시뮬 시각으로 seconds 동안 (v, w)를 20 Hz로 보낸다."""
        end, last = self.now() + seconds, -1.0
        while rclpy.ok() and self.now() < end:
            if self.now() - last >= 1.0 / CMD_HZ:
                t = Twist(); t.linear.x = float(v); t.angular.z = float(w)
                self.cmd.publish(t); last = self.now()
            rclpy.spin_once(self, timeout_sec=0.005)
        self.cmd.publish(Twist())

    def goto(self, x, y, yaw, timeout_s=40.0):
        """참 자세로 (x, y)에 가서 yaw를 맞춘다(재지 않는 옮기기)."""
        end = self.now() + timeout_s
        phase, last = 0, -1.0
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.005)
            if self.now() - last < 1.0 / CMD_HZ or not self.truth:
                continue
            last = self.now()
            _, tx, ty, tyaw = self.truth[-1]
            dist = math.hypot(x - tx, y - ty)
            v = w = 0.0
            if phase == 0 and dist > 0.01:
                err = wrap(math.atan2(y - ty, x - tx) - tyaw)
                if abs(err) > math.radians(3):
                    w = max(-0.8, min(0.8, 2.0 * err))
                else:
                    v, w = min(0.08, 1.5 * dist), max(-0.5, min(0.5, 2.0 * err))
            else:
                phase = 1
                err = wrap(yaw - tyaw)
                if abs(err) < math.radians(0.5):
                    break
                w = max(-0.6, min(0.6, 2.0 * err))
            t = Twist(); t.linear.x = v; t.angular.z = w
            self.cmd.publish(t)
        self.cmd.publish(Twist())


def at(rows, t):
    return min(rows, key=lambda r: abs(r[0] - t))


def delta(rows, t0, t1):
    """t0 자세 기준 틀에서 본 t1 자세: (앞, 옆, 돈 각 — 표본을 따라 이어 붙인 값)."""
    a, b = at(rows, t0), at(rows, t1)
    dx, dy = b[1] - a[1], b[2] - a[2]
    c, s = math.cos(a[3]), math.sin(a[3])
    turn, prev = 0.0, a
    for r in rows:
        if a[0] < r[0] <= b[0]:
            turn += wrap(r[3] - prev[3]); prev = r
    return c * dx + s * dy, -s * dx + c * dy, turn, a, b


def plateau(rows, t0, t1):
    """명령 구간 가운데 60 %의 참 속도 중앙값(0.2 s 간격 차분): (선속도, 각속도)."""
    lo, hi = t0 + 0.2 * (t1 - t0), t0 + 0.8 * (t1 - t0)
    seg = [r for r in rows if lo <= r[0] <= hi]
    vs, ws = [], []
    for i, r in enumerate(seg):
        j = next((k for k in range(i + 1, len(seg)) if seg[k][0] - r[0] >= 0.2), None)
        if j is None:
            break
        q = seg[j]; dt = q[0] - r[0]
        vs.append(math.hypot(q[1] - r[1], q[2] - r[2]) / dt)
        ws.append(wrap(q[3] - r[3]) / dt)
    med = lambda xs: sorted(xs)[len(xs) // 2] if xs else float("nan")
    return med(vs), med(ws)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="pode1")
    ap.add_argument("--out", required=True)
    ap.add_argument("--wait-s", type=float, default=180.0)
    args = ap.parse_args()
    rclpy.init()
    node = Probe(args.ns)
    wall0 = time.monotonic()
    while rclpy.ok() and time.monotonic() - wall0 < args.wait_s and not (
            node.odom and node.truth and node.desc and node.now() > 5.0):
        rclpy.spin_once(node, timeout_sec=0.1)
    result = {"ns": args.ns, "ready": bool(node.odom and node.truth and node.desc)}
    if not result["ready"]:
        result["missing"] = [k for k, v in (("odom", node.odom), ("truth", node.truth),
                                            ("robot_description", node.desc)) if not v]
        json.dump(result, open(args.out, "w"), indent=1)
        raise SystemExit("not ready: " + ", ".join(result["missing"]))
    result["wheels"] = wheel_collisions(node.desc)
    node.spin_for(3.0)  # 처음 멈춤
    sim0, wall1 = node.now(), time.monotonic()
    result["start_truth"] = node.truth[-1][1:]
    segments = []
    for step in STEPS:
        name = step[0]
        if step[1] == "goto":
            node.goto(*step[2]); node.spin_for(SETTLE_S); continue
        _, v, w, secs = step
        t_before = node.now(); node.spin_for(SETTLE_S)
        t0 = node.now(); node.spin_for(secs, v, w); t1 = node.now()
        node.spin_for(SETTLE_S); t_after = node.now()
        if name.startswith("_"):
            continue
        tf, tl, tt, ta, tb = delta(node.truth, t0 - 0.05, t_after)
        of, ol, ot, _, _ = delta(node.odom, t0 - 0.05, t_after)
        pv, pw = plateau(node.truth, t0, t1)
        segments.append({
            "name": name, "cmd_v": v, "cmd_w": w, "cmd_s": round(secs, 4), "sim_t0": round(t0, 3),
            "truth": {"fwd": tf, "side": tl, "turn_deg": math.degrees(tt), "start": ta[1:], "end": tb[1:]},
            "odom": {"fwd": of, "side": ol, "turn_deg": math.degrees(ot)},
            "odom_pos_err": math.hypot(of - tf, ol - tl), "odom_turn_err_deg": math.degrees(ot - tt),
            "plateau_v": pv, "plateau_w": pw,
            "arc_radius": (sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(
                [r for r in node.truth if t0 <= r[0] <= t1][:-1],
                [r for r in node.truth if t0 <= r[0] <= t1][1:])) / abs(tt)) if abs(tt) > 0.5 else None,
        })
    result["segments"] = segments
    sim1, wall2 = node.now(), time.monotonic()
    result["rtf"] = (sim1 - sim0) / (wall2 - wall1)
    result["sim_s"], result["wall_s"] = sim1 - sim0, wall2 - wall1
    result["end_truth"] = node.truth[-1][1:]
    json.dump(result, open(args.out, "w"), indent=1)
    print(json.dumps({"rtf": round(result["rtf"], 3), "segments": [
        (s["name"], round(s["truth"]["fwd"], 3), round(s["truth"]["turn_deg"], 1), round(s["odom_pos_err"], 4),
         round(s["odom_turn_err_deg"], 2), round(s["plateau_v"], 4), round(s["plateau_w"], 3))
        for s in segments]}))
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
