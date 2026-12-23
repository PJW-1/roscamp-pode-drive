#!/usr/bin/env python3
"""속도 명령 관문: Nav2의 cmd_vel과 추적 · 대응표(learning/store_arena/pilot_live.py)를 받아, 고른 방식의 명령을
cmd_vel_gated로 낸다 (시뮬 비교용, one_pode.launch.py cmd_from:=cmd_vel_gated). 방식은 gate.py의 ARMS.

torch가 있는 파이썬은 PILOT_PYTHON(기본: Windows 파이썬)으로 띄우고 표준 입출력으로 말한다.

    PILOT_PYTHON=/mnt/c/.../python.exe python3 tools/person_pilot/gate_node.py --ros-args -r __ns:=/pode1 \
        -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true
받음: cmd_vel, scan, odom, tf, plan, vision/detections, person_pilot/arm(String), person_pilot/path(Path, 우리 쪽이 몰 길. 비면 선다)
냄: cmd_vel_gated(Twist), vision_obstacles(PointCloud2, predict일 때만), person_pilot/log(String JSON, 스텝마다)
"""
from __future__ import annotations

import json
import math
import os
import struct
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)]
import gate  # noqa: E402
import rclpy  # noqa: E402
from pode_fsm import vision_msg  # noqa: E402
from pode_fsm.costmap import Grid, obstacle_on, to_frame  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from nav_msgs.msg import Path as NavPath  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import LaserScan, PointCloud2, PointField  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402
from vision_msgs.msg import Detection3DArray  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STALE_S = 0.5  # Nav2 명령이 이보다 오래되면 0으로 본다


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Pilot:
    """torch를 쓰는 쪽과의 대화. 답은 step에만 온다."""

    def __init__(self, **start):
        python = os.environ.get("PILOT_PYTHON", "python3")
        script = str(HERE.parents[1] / "learning" / "store_arena" / "pilot_live.py")
        if python.endswith(".exe"):
            script = subprocess.check_output(["wslpath", "-m", script], text=True).strip()
        env = dict(os.environ, PYTHONUTF8="1", OMP_NUM_THREADS="1", WSLENV="PYTHONUTF8:OMP_NUM_THREADS")
        self.p = subprocess.Popen([python, script], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
        self.tell(k="start", **start)
        if json.loads(self.p.stdout.readline() or "{}") != {"ready": True}:
            raise RuntimeError("pilot_live.py did not start")

    def tell(self, **m):
        self.p.stdin.write(json.dumps(m) + "\n")
        self.p.stdin.flush()

    def ask(self, **m):
        self.tell(**m)
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError(f"pilot_live.py ended with {self.p.poll()}")
        return json.loads(line)

    def close(self):
        self.p.stdin.close()
        try:
            self.p.wait(5)
        except subprocess.TimeoutExpired:
            self.p.kill()


class GateNode(Node):
    def __init__(self):
        super().__init__("person_gate")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.dt = 1.0 / float(param("rate_hz", 20.0))
        self.base = param("base_frame", "base_footprint")
        self.policy = param("policy", "")  # torch 쪽 파이썬이 읽는 경로 (Windows 파이썬이면 D:/...)
        self.pilot = Pilot(cap=float(param("cap", 0.12)), set=param("table_set", ""), source=param("source", "track"), dt=self.dt, policy=self.policy)
        self.stand = gate.Stand()
        self.arm, self.cmd, self.sent = gate.HOLD, None, (0.0, 0.0)
        self.odoms, self.speed, self.lidar = gate.PoseLog(), (0.0, 0.0), None
        self.have_path, self.costmap = False, None
        self.tf = Buffer(cache_time=Duration(seconds=5.0))
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(NavPath, "plan", self.on_plan, 10)
        self.create_subscription(OccupancyGrid, "local_costmap/costmap", self.on_costmap, LATCHED)
        self.create_subscription(Detection3DArray, "vision/detections", self.on_det, 5)
        self.create_subscription(String, "person_pilot/arm", self.on_arm, LATCHED)
        self.create_subscription(NavPath, "person_pilot/path", self.on_path, LATCHED)
        self.pub = self.create_publisher(Twist, "cmd_vel_gated", 10)
        self.cloud = self.create_publisher(PointCloud2, "vision_obstacles", 5)
        self.log = self.create_publisher(String, "person_pilot/log", 50)
        self.create_timer(self.dt, self.tick)
        self.get_logger().info("gate ready")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- 받기 ----
    def on_cmd(self, m):
        self.cmd = (self.now(), m.linear.x, m.angular.z)

    def on_odom(self, m):
        p = m.pose.pose
        self.odoms.add(sec(m.header.stamp), (p.position.x, p.position.y, yaw_of(p.orientation)))
        self.speed = (m.twist.twist.linear.x, m.twist.twist.angular.z)
        self.odom_frame = m.header.frame_id

    def on_arm(self, m):
        if m.data not in (*gate.ARMS, gate.HOLD):
            raise ValueError(f"unknown arm {m.data!r}, expected one of {gate.ARMS}")
        if m.data == "policy" and not self.policy:
            raise ValueError("the policy arm needs the parameter policy (a checkpoint)")
        self.arm = m.data
        self.get_logger().info(f"arm {self.arm}")

    def on_path(self, m):
        """판의 시작(길 있음)과 끝(빈 길)."""
        pts = [[p.pose.position.x, p.pose.position.y] for p in m.poses]
        self.have_path = len(pts) >= 2
        if self.have_path:
            self.pilot.tell(k="reset")  # 판마다 처음부터 (로봇을 옮겨 놓으므로 지난 판의 추적도 지운다)
            self.pilot.tell(k="path", p=pts, new=True)
            self.sent = (0.0, 0.0)
            q = m.poses[-1].pose
            self.stand.start((q.position.x, q.position.y, yaw_of(q.orientation)), self.now())
            self.stand.plan(pts)

    def on_plan(self, m):
        if self.have_path and m.poses:
            self.stand.plan([(p.pose.position.x, p.pose.position.y) for p in m.poses])

    def map_odom(self):
        try:
            t = self.tf.lookup_transform("map", self.odom_frame, Time()).transform
        except (TransformException, AttributeError):
            return None
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def on_scan(self, m):
        if self.lidar is None:
            try:
                t = self.tf.lookup_transform(self.base, m.header.frame_id, Time()).transform
            except TransformException:
                return
            up = 1 - 2 * (t.rotation.x**2 + t.rotation.y**2)
            if up < 0.9:
                raise RuntimeError("the lidar is mounted upside down, the angles would be mirrored")
            self.lidar = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        stamp, fix = sec(m.header.stamp), self.map_odom()
        odom = self.odoms.at(stamp)
        if fix is None or odom is None:
            return
        base = gate.compose(fix, odom)
        r = [round(v, 4) if m.range_min <= v <= m.range_max and math.isfinite(v) else None for v in m.ranges]
        self.pilot.tell(k="scan", t=stamp, odom=odom, map=base, r=r, a0=m.angle_min, da=m.angle_increment, lid=self.lidar)

    def on_costmap(self, m):
        i = m.info
        o = i.origin
        self.costmap = (Grid(i.resolution, o.position.x, o.position.y, yaw_of(o.orientation), i.width, i.height, m.data), m.header.frame_id)

    def obstacle(self, points):
        """로봇 노드(pode_fsm.node._obstacle)와 같은 검사: 지역 비용 지도의 그 칸이 막혔는지. 비용 지도의 틀은 odom이나 map이다."""
        fix = self.map_odom()
        if self.costmap is None or not points or fix is None:
            return False
        grid, frame = self.costmap
        return obstacle_on(grid, points if frame == "map" else to_frame(points, gate.inverse(fix)))

    def on_det(self, m):
        stamp, fix = sec(m.header.stamp), self.map_odom()
        odom = self.odoms.at(stamp)
        if fix is None or odom is None:
            return
        items = vision_msg.read(m, self.stand.host.pp.score_min)
        if m.header.frame_id != self.base or items is None:
            return
        self.pilot.tell(k="det", t=stamp, now=self.now(), odom=odom, d=[(d.kind, d.x, d.y) for d in items])
        self.stand.see(self.now(), vision_msg.to_map(items, gate.compose(fix, self.odoms.at(self.now()))))  # 로봇 노드처럼 지금 자세로 옮긴다

    # ---- 스텝마다 ----
    def tick(self):
        now, fix = self.now(), self.map_odom()
        odom = self.odoms.at(now)
        if fix is None or odom is None:
            return
        pose = gate.compose(fix, odom)
        ans = self.pilot.ask(k="step", t=now, odom=odom, map=pose, vel=self.speed)
        nav = self.cmd[1:] if self.cmd is not None and now - self.cmd[0] <= STALE_S else (0.0, 0.0)
        standing = self.have_path and self.stand.standing(now, pose, self.speed, self.obstacle)
        if self.arm in gate.OWN:
            v, w = ("pv", "pw") if self.arm == "policy" else ("v", "w")
            target = (ans[v], ans[w]) if self.have_path else (0.0, 0.0)
            self.sent = gate.limit(self.sent, target, self.dt)
        elif self.arm == gate.HOLD or (self.arm == "stop3" and standing):
            self.sent = gate.limit(self.sent, (0.0, 0.0), self.dt)
        else:
            self.sent = nav
        out = Twist()
        out.linear.x, out.angular.z = (float(v) for v in self.sent)
        self.pub.publish(out)
        if self.arm == "predict" and self.have_path:
            back = gate.inverse(pose)  # costmap은 점구름 틀의 원점에서 거리를 잰다: 로봇 틀로 낸다
            pts = [gate.compose(back, (*p, 0.0))[:2] for p in gate.predicted_points(ans["person"])]
            self.cloud.publish(cloud(pts, self.base, Time(nanoseconds=int(self.odoms.rows[-1][0] * 1e9)).to_msg()))
        row = {"t": round(now, 3), "arm": self.arm, "nav": nav, "sent": self.sent, "pose": pose, "standing": standing, **ans}
        self.log.publish(String(data=json.dumps(row)))


def cloud(points, frame, stamp):
    m = PointCloud2()
    m.header.stamp, m.header.frame_id = stamp, frame
    m.height, m.width, m.point_step, m.is_dense = 1, len(points), 12, True
    m.row_step = 12 * len(points)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.data = b"".join(struct.pack("<fff", x, y, 0.1) for x, y in points)
    return m


def main():
    rclpy.init()
    node = GateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.pilot.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
