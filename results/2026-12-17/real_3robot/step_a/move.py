#!/usr/bin/env python3
"""단계 A 움직임: 제자리 회전(왼쪽 360도, 오른쪽 360도)과 1 m 직진. 로봇 안에서 돈다.

    move.py --ns pode3 wait            # odom · scan · AMCL tf가 나올 때까지 기다린다
    move.py --ns pode3 spin            # 검사만 하고 무엇을 할지 찍는다
    move.py --ns pode3 --go spin       # 왼쪽 한 바퀴, 오른쪽 한 바퀴
    move.py --ns pode3 --go straight   # 앞으로 1.0 m

cmd_vel을 직접 낸다. Nav2 behavior는 odom · scan 끊김에 멈추는 시간과 앞 거리를 여기서 정할 수 없기 때문이다.
끝: 0 다 움직임(검사만이면 움직여도 됨), 1 시작하지 않음 · 중간에 멈춤, 2 쓰는 법 틀림.
"""
from __future__ import annotations

import argparse
import math
import signal
import sys
import time
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

V_MAX, W_MAX = 0.12, 1.0        # m/s, rad/s(키트 rotate_to_heading_angular_vel)
V_MIN, W_MIN = 0.03, 0.15       # 끝에서 내려가는 가장 느린 속도
V_ACC, W_ACC = 0.15, 1.0        # m/s², rad/s²
ODOM_STALE, SCAN_STALE = 0.4, 0.5  # 이 시간(s) 새로 안 오면 멈춘다
BODY, SIDE = 0.085, 0.01        # 몸 반지름, 옆 여유(m)
FRONT_STOP = 0.10               # 앞으로 닿기까지 이보다 짧으면 멈춘다(m)
SPIN_CLEAR = 0.12               # 돌 때 중심에서 이 안에 물체가 있으면 멈춘다(m)
MIN_BEAMS = 3                   # 빔 이만큼이 보아야 물체로 친다
LIDAR_X, R_MIN = -0.017, 0.10   # truth.py와 같은 자리. 트레이 기둥을 뺀다
FIND_S = 10.0                   # 토픽 · 노드를 찾는 시간 상한(s)
LISTEN_S, REST_S = 2.0, 2.0     # 시작 전에 듣는 시간, 움직임 뒤에 서 있는 시간
DT = 0.05
ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_path", "spin", "backup", "drive_on_heading", "dock",
           "dock_fsm")
BUSY = ("MOVING", "WAITING", "DOCKING", "BLOCKED", "RECOVERING")


class Stop(Exception):
    pass


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def nth(values):
    """MIN_BEAMS번째로 작은 값. 모자라면 inf."""
    return float(np.partition(values, MIN_BEAMS - 1)[MIN_BEAMS - 1]) if len(values) >= MIN_BEAMS else math.inf


def clearances(msg):
    """(앞으로 닿기까지 거리, 중심에서 가장 가까운 물체까지 거리)."""
    r = np.asarray(msg.ranges, float)
    a = msg.angle_min + msg.angle_increment * np.arange(len(r)) + math.pi  # 라이다가 뒤를 보고 달려 있다
    ok = np.isfinite(r) & (r > R_MIN)
    x, y = r[ok] * np.cos(a[ok]) + LIDAR_X, r[ok] * np.sin(a[ok])
    wide = BODY + SIDE
    m = (np.abs(y) < wide) & (x > 0)
    return nth(x[m] - np.sqrt(wide ** 2 - y[m] ** 2)), nth(np.hypot(x, y))


def next_speed(v, left, top, low, acc):
    """지금 속도 v에서 다음 속도: 서서히 올리고, 남은 양에 맞춰 줄인다."""
    return max(low, min(top, v + acc * DT, math.sqrt(2 * acc * max(left, 0.0))))


class Mover:
    def __init__(self, ns):
        self.ns = ns
        self.node = n = rclpy.create_node("step_a_move")
        self.quit = None
        self.odom_at = self.scan_at = None
        self.x = self.y = self.yaw = 0.0
        self.front = self.near = math.inf
        self.beams = 0
        self.sent = deque(maxlen=20)
        self.other = None
        self.busy = {}
        self.state = None
        self.localized = False
        n.create_subscription(Odometry, f"/{ns}/odom", self._odom, qos_profile_sensor_data)
        n.create_subscription(LaserScan, f"/{ns}/scan", self._scan, qos_profile_sensor_data)
        n.create_subscription(Twist, f"/{ns}/cmd_vel", self._cmd, 10)
        n.create_subscription(TFMessage, f"/{ns}/tf", self._tf, 50)
        kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for a in ACTIONS:
            n.create_subscription(GoalStatusArray, f"/{ns}/{a}/_action/status",
                                  lambda m, a=a: self.busy.__setitem__(a, any(s.status in (1, 2, 3) for s in m.status_list)),
                                  kept)
        try:
            from fleet_interfaces.msg import RobotState
            n.create_subscription(RobotState, f"/{ns}/state", lambda m: setattr(self, "state", m.state),
                                  qos_profile_sensor_data)
        except ImportError:
            print("fleet_interfaces가 없어 로봇 상태는 보지 않는다")
        self.pub = n.create_publisher(Twist, f"/{ns}/cmd_vel", 10)

    # ---- 받기 ----
    def _odom(self, m):
        yaw = yaw_of(m.pose.pose.orientation)
        self.yaw += math.remainder(yaw - self.yaw, 2 * math.pi)
        self.x, self.y = m.pose.pose.position.x, m.pose.pose.position.y
        self.odom_at = time.monotonic()

    def _scan(self, m):
        self.front, self.near = clearances(m)
        r = np.asarray(m.ranges, float)
        self.beams = int((np.isfinite(r) & (r > R_MIN)).sum())  # 0만 오는 스캔을 빈 곳으로 보지 않는다
        self.scan_at = time.monotonic()

    def _cmd(self, m):
        v = (m.linear.x, m.angular.z)
        if v != (0.0, 0.0) and v not in self.sent:
            self.other = v

    def _tf(self, m):
        self.localized |= any(t.header.frame_id == "map" and t.child_frame_id == "odom" for t in m.transforms)

    # ---- 보내기 ----
    def send(self, v, w):
        self.sent.append((v, w))
        m = Twist()
        m.linear.x, m.angular.z = v, w
        self.pub.publish(m)

    def spin(self, secs):
        end = time.monotonic() + secs
        while (left := end - time.monotonic()) > 0:
            rclpy.spin_once(self.node, timeout_sec=left)
            if self.quit:
                raise Stop(self.quit)

    def halt(self):
        """속도 0을 0.5 s 동안 되풀이해 보낸다. 신호가 또 와도 끝까지 보낸다."""
        for _ in range(10):
            self.send(0.0, 0.0)
            time.sleep(DT)

    # ---- 검사 ----
    def alive(self):
        now = time.monotonic()
        for name, at, limit in (("odom", self.odom_at, ODOM_STALE), ("scan", self.scan_at, SCAN_STALE)):
            if at is None or now - at > limit:
                raise Stop(f"{name}이 {limit} s 넘게 새로 오지 않음")
        if self.beams < 60:
            raise Stop(f"scan에서 읽힌 빔이 {self.beams}개뿐임")

    def alone(self):
        if self.other:
            raise Stop(f"다른 노드가 cmd_vel을 보냄 {self.other}")
        on = [a for a, b in self.busy.items() if b]
        if on:
            raise Stop(f"달리는 중인 goal이 있음: {', '.join(on)}")
        if self.state in BUSY:
            raise Stop(f"로봇 상태가 {self.state}")

    def room(self, kind):
        if kind == "straight" and self.front < FRONT_STOP:
            raise Stop(f"앞이 막힘(닿기까지 {100 * self.front:.0f} cm)")
        if kind == "spin" and self.near < SPIN_CLEAR:
            raise Stop(f"돌 자리가 좁음(중심에서 {100 * self.near:.0f} cm에 물체)")

    def watched(self):
        return any(i.node_name == "cmd_watchdog" for i in self.node.get_subscriptions_info_by_topic(f"/{self.ns}/cmd_vel"))

    def ready(self, kind):
        end = time.monotonic() + FIND_S
        while not (self.odom_at and self.scan_at and self.watched()) and time.monotonic() < end:
            self.spin(0.1)
        if not self.watched():
            raise Stop("cmd_vel 감시(cmd_watchdog)가 안 보임")
        self.alive()
        x, y, yaw = self.x, self.y, self.yaw
        self.spin(LISTEN_S)
        self.alive()
        self.alone()
        if math.hypot(self.x - x, self.y - y) > 0.003 or abs(self.yaw - yaw) > math.radians(1):
            raise Stop("로봇이 이미 움직이는 중")
        self.room(kind)
        print(f"검사 통과: 앞 {100 * self.front:.0f} cm, 중심에서 가장 가까운 물체 {100 * self.near:.0f} cm, 상태 {self.state}")

    # ---- 움직임 ----
    def move(self, kind, amount, speed):
        """바퀴 odom으로 amount(m 또는 rad, 왼쪽 +)만큼 간다."""
        low, acc = (V_MIN, V_ACC) if kind == "straight" else (W_MIN, W_ACC)
        x, y, yaw = self.x, self.y, self.yaw
        want, sign, v, done = abs(amount), math.copysign(1.0, amount), 0.0, 0.0
        limit = 1.5 * (want / speed + speed / acc) + 2.0
        name = "직진" if kind == "straight" else ("왼쪽 회전" if sign > 0 else "오른쪽 회전")
        show = (lambda a: f"{a:.3f} m") if kind == "straight" else (lambda a: f"{math.degrees(a):.1f}도")
        print(f"{name} {show(want)} 시작 {time.time():.2f}, 시간 상한 {limit:.0f} s", flush=True)
        t0, why = time.monotonic(), None
        try:
            while True:
                if kind == "straight":
                    done = (self.x - x) * math.cos(yaw) + (self.y - y) * math.sin(yaw)
                else:
                    done = sign * (self.yaw - yaw)
                if want - done <= low * DT:
                    break
                if time.monotonic() - t0 > limit:
                    raise Stop(f"시간 상한 {limit:.0f} s를 넘김")
                self.alive()
                self.alone()
                self.room(kind)
                v = next_speed(v, want - done, speed, low, acc)
                self.send(*((v, 0.0) if kind == "straight" else (0.0, sign * v)))
                self.spin(DT)
        except Stop as e:
            why = e
            raise
        finally:
            self.halt()
            print(f"{name} {'끝' if why is None else '멈춤'} {time.time():.2f}: 바퀴로 {show(done)},"
                  f" {time.monotonic() - t0:.1f} s", flush=True)
        self.spin(REST_S)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("what", choices=("wait", "spin", "straight"))
    ap.add_argument("--ns", required=True)
    ap.add_argument("--go", action="store_true", help="이것을 줘야 움직인다")
    ap.add_argument("--meters", type=float, default=1.0)
    ap.add_argument("--degrees", type=float, default=360.0)
    ap.add_argument("--speed", type=float, help=f"직진 m/s(기본 · 상한 {V_MAX}), 회전 rad/s(기본 0.6, 상한 {W_MAX})")
    ap.add_argument("--timeout", type=float, default=150.0, help="wait가 기다리는 시간 s")
    a = ap.parse_args(argv)
    top, low, base = (V_MAX, V_MIN, V_MAX) if a.what == "straight" else (W_MAX, W_MIN, 0.6)
    speed = base if a.speed is None else a.speed
    if not low <= speed <= top:
        ap.error(f"--speed는 {low} ~ {top}")
    if not 0 < a.meters <= 1.5 or not 0 < a.degrees <= 360:
        ap.error("--meters는 1.5까지, --degrees는 360까지")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    m = Mover(a.ns)
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda num, _: setattr(m, "quit", f"{signal.Signals(num).name} 받음"))
    try:
        if a.what == "wait":
            end = time.monotonic() + a.timeout
            while not (m.odom_at and m.scan_at and m.localized):
                if time.monotonic() > end:
                    raise Stop(f"{a.timeout:.0f} s 안에 다 나오지 않음: odom {bool(m.odom_at)},"
                               f" scan {bool(m.scan_at)}, map→odom tf {m.localized}")
                m.spin(0.2)
            print("odom · scan · map→odom tf가 나온다")
            return 0
        m.ready(a.what)
        steps = [a.meters] if a.what == "straight" else [math.radians(a.degrees), -math.radians(a.degrees)]
        if not a.go:
            print(f"검사만 함. 움직이려면 --go ({a.what}, {a.meters if a.what == 'straight' else a.degrees}, 속도 {speed})")
            return 0
        for s in steps:
            m.move(a.what, s, speed)
        return 0
    except Stop as e:
        print(f"멈춤: {e}", flush=True)
        return 1
    finally:
        m.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
