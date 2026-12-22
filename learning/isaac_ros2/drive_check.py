"""WSL 쪽 주행 확인: robot_bridge.py의 로봇을 앞으로 · 멈춤 · 제자리 회전시키고 받은 주제로 판정한다.

    python3 drive_check.py --out <폴더> [--ns pode1] [--wait 300]     (drive_check.sh가 환경을 넣고 부른다)

순서(시뮬 시각): 정지 3 s, 앞 0.10 m/s 5 s, 정지 2 s, 왼쪽 0.5 rad/s 6 s, 정지 2 s. 임시 경기장에서만 판정한다.
결과: <out>/verdict.json(표 · 판정), <out>/received.csv(받은 자세), <out>/scans.json(정지 자세와 scan). 합격이면 종료 코드 0.
기준은 README.md "판정 기준"과 같다.
"""

import argparse
import csv
import json
import math
import statistics
import sys
import time
from pathlib import Path

import bridge_math as bm
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from tf2_msgs.msg import TFMessage

V, V_S, W, W_S = 0.10, 5.0, 0.5, 6.0
PHASES = (("settle", 3.0, 0.0, 0.0), ("forward", V_S, V, 0.0), ("stop1", 2.0, 0.0, 0.0),
          ("turn", W_S, 0.0, W), ("stop2", 2.0, 0.0, 0.0))
SEND_DT = 0.05  # s, 시뮬 시각
# ---- 판정 기준 (README.md "판정 기준") ----
FORWARD_TRUE_CMD, FORWARD_ODOM_TRUE, FORWARD_SIDE = 0.015, 0.010, 0.010  # m
FORWARD_YAW = math.radians(2.0)
TURN_TRUE_CMD, TURN_ODOM_TRUE, TURN_DRIFT = math.radians(5.0), math.radians(4.0), 0.010
WALL_ERROR = 0.010  # m, 네 벽을 똑바로 보는 레이
SCAN_MEDIAN, SCAN_P95 = 0.010, 0.030  # m, 레이 360개
TF_LIDAR = 0.001  # m, tf로 이은 라이다 자리와 odom에서 계산한 자리
MIN_HZ = {"clock": 80, "odom": 25, "tf": 25, "joint_states": 25, "scan": 9, "sim/truth": 25}  # 주행 구간, 실제 시각 기준
MAX_GAP = 0.25  # s, 주행 구간에서 어느 주제든 가장 긴 공백(scan은 하나까지 빠져도 됨)


def planar(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, bm.yaw_of(q.w, q.x, q.y, q.z)


class DriveCheck:
    def __init__(self, ns: str):
        self.node = node = rclpy.create_node("isaac_drive_check", namespace=ns)
        self.t = None  # 시뮬 시각
        self.arrivals = {name: [] for name in (*MIN_HZ, "tf_static")}
        self.poses, self.scans, self.tfs = [], [], {}  # (시각, 이름, 자세), (시각, ranges), 자식 -> 변환
        self.joint_names, self.scan_info = [], {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name, kind, qos in (("clock", Clock, qos_profile_sensor_data), ("odom", Odometry, 50),
                                ("sim/truth", Odometry, 50), ("tf", TFMessage, 50), ("tf_static", TFMessage, latched),
                                ("joint_states", JointState, 50), ("scan", LaserScan, qos_profile_sensor_data)):
            topic = "/clock" if name == "clock" else name
            node.create_subscription(kind, topic, lambda m, name=name: self.on(name, m), qos)
        self.pub = node.create_publisher(Twist, "cmd_vel", 10)

    def on(self, name, msg):
        self.arrivals[name].append(time.monotonic())
        if name == "clock":
            self.t = msg.clock.sec + msg.clock.nanosec * 1e-9
        elif name in ("odom", "sim/truth"):
            self.poses.append((self.at(msg.header), name, planar(msg)))
        elif name == "scan":
            self.scans.append((self.at(msg.header), list(msg.ranges)))
            self.scan_info = dict(frame=msg.header.frame_id, angle_min=msg.angle_min, angle_max=msg.angle_max,
                                  angle_increment=msg.angle_increment, range_min=msg.range_min,
                                  range_max=msg.range_max, rays=len(msg.ranges))
        elif name == "joint_states":
            self.joint_names = list(msg.name)
        else:
            for tf in msg.transforms:
                self.tfs[tf.child_frame_id] = tf

    @staticmethod
    def at(header) -> float:
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def wait(self, seconds: float) -> list[str]:
        """모든 주제가 올 때까지 기다린다. 못 받은 주제를 돌려준다."""
        end = time.monotonic() + seconds
        while time.monotonic() < end and not all(self.arrivals.values()):
            rclpy.spin_once(self.node, timeout_sec=0.2)
        return [name for name, got in self.arrivals.items() if not got]

    def send(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        self.pub.publish(msg)

    def drive(self) -> tuple[list[dict], tuple[float, float]]:
        """명령을 순서대로 보낸다. 단계마다 첫 명령을 보낸 시뮬 시각과, 구간 전체의 실제 시각(처음, 끝)을 돌려준다."""
        done, start, wall = [], self.t, time.monotonic()
        for name, seconds, v, w in PHASES:
            begin, last = self.t, -math.inf
            while self.t < start + seconds:
                if self.t - last >= SEND_DT:
                    self.send(v, w)
                    last = self.t
                rclpy.spin_once(self.node, timeout_sec=1.0)
                if time.monotonic() - self.arrivals["clock"][-1] > 5.0:
                    raise RuntimeError("clock stopped for 5 s")
            start += seconds
            done.append(dict(name=name, v=v, w=w, begin=begin, end=self.t))
        return done, (wall, time.monotonic())

    def publishers(self) -> dict[str, int]:
        """/clock과 sim/truth를 내는 쪽의 수. 앞 판의 브리지가 남아 있으면 둘이 된다."""
        return {n: len(self.node.get_publishers_info_by_topic(self.node.resolve_topic_name(n)))
                for n in ("/clock", "sim/truth")}

    def resting(self, name, end) -> tuple[float, float, float]:
        """정지 단계 끝 0.5 s의 평균 자세."""
        got = [p for t, n, p in self.poses if n == name and end - 0.5 <= t <= end]
        ref = got[0][2]
        return (statistics.fmean(p[0] for p in got), statistics.fmean(p[1] for p in got),
                bm.wrap(ref + statistics.fmean(bm.wrap(p[2] - ref) for p in got)))


def judge(check: DriveCheck, phases: list[dict], window: tuple[float, float]) -> dict:
    ends = [phases[i]["end"] for i in (0, 2, 4)]
    truth, odom = ([check.resting(n, e) for e in ends] for n in ("sim/truth", "odom"))
    begin = {p["name"]: p["begin"] for p in phases}
    sent = (V * (begin["stop1"] - begin["forward"]), W * (begin["stop2"] - begin["turn"]))
    go_true, go_odom = bm.relative(truth[0], truth[1]), bm.relative(odom[0], odom[1])
    turn_true, turn_odom = bm.relative(truth[1], truth[2]), bm.relative(odom[1], odom[2])
    ok = {
        "forward: truth vs command": abs(go_true[0] - sent[0]) <= FORWARD_TRUE_CMD,
        "forward: odom vs truth": abs(go_odom[0] - go_true[0]) <= FORWARD_ODOM_TRUE,
        "forward: side drift": abs(go_true[1]) <= FORWARD_SIDE,
        "forward: heading drift": abs(go_true[2]) <= FORWARD_YAW,
        "turn: truth vs command": abs(bm.wrap(turn_true[2] - sent[1])) <= TURN_TRUE_CMD,
        "turn: odom vs truth": abs(bm.wrap(turn_odom[2] - turn_true[2])) <= TURN_ODOM_TRUE,
        "turn: drift": math.hypot(*turn_true[:2]) <= TURN_DRIFT,
    }
    # ---- scan: 정지 자세마다 마지막 scan ----
    scans = {}
    for name, end, pose in zip(("start", "after_forward", "after_turn"), ends, truth, strict=True):
        ranges = [r for t, r in check.scans if end - 0.5 <= t <= end][-1]
        errors = sorted(abs(e) for e, _ in bm.scan_errors(ranges, pose))
        scans[name] = dict(pose=pose, median=statistics.median(errors), p95=errors[int(0.95 * len(errors))],
                           max=errors[-1], walls=bm.wall_distances(ranges, pose), ranges=ranges)
        ok[f"scan {name}: 360 rays"] = scans[name]["median"] <= SCAN_MEDIAN and scans[name]["p95"] <= SCAN_P95
    walls = scans["start"]["walls"]
    ok["scan start: four walls"] = all(abs(w["error"]) <= WALL_ERROR and w["hit"] == n for n, w in walls.items())
    # ---- 주제 주기와 TF ----
    ok["scan frame"] = check.scan_info["frame"] == "rplidar_link"
    rates, gaps = {}, {}
    for name, hz in MIN_HZ.items():
        rates[name], gaps[name] = bm.window_rate(check.arrivals[name], *window)
        ok[f"rate {name}"] = rates[name] >= hz
        ok[f"gap {name}"] = gaps[name] <= MAX_GAP
    publishers = check.publishers()
    ok["one bridge"] = all(n == 1 for n in publishers.values())
    chain = bm.tf_chain({c: tf.header.frame_id for c, tf in check.tfs.items()}, "rplidar_link", "odom")
    ok["tf chain"] = chain == ["odom", *(tf[0] for tf in bm.STATIC_TF), "rplidar_link"]
    gap = None
    if chain:
        at = (0.0, 0.0, 0.0)
        for child in chain[1:]:
            tr = check.tfs[child].transform
            c, s = math.cos(at[2]), math.sin(at[2])
            at = (at[0] + c * tr.translation.x - s * tr.translation.y, at[1] + s * tr.translation.x + c * tr.translation.y,
                  at[2] + bm.yaw_of(tr.rotation.w, tr.rotation.x, tr.rotation.y, tr.rotation.z))
        want = bm.lidar_pose(odom[2])
        gap = math.hypot(at[0] - want[0], at[1] - want[1])
        ok["tf lidar place"] = gap <= TF_LIDAR and abs(bm.wrap(at[2] - want[2])) <= 0.001
    deg = math.degrees
    table = {
        "forward_m": dict(command=sent[0], truth=go_true[0], odom=go_odom[0], truth_side=go_true[1],
                          truth_yaw_deg=deg(go_true[2])),
        "turn_deg": dict(command=deg(sent[1]), truth=deg(turn_true[2]), odom=deg(turn_odom[2]),
                         truth_drift_m=math.hypot(*turn_true[:2])),
    }
    return dict(verdict="PASS" if all(ok.values()) else "FAIL", checks=ok, table=table, phases=phases, rates_hz=rates,
                longest_gap_s=gaps, publishers=publishers,
                tf_chain=chain, tf_lidar_gap_m=gap, joints=check.joint_names, scan=check.scan_info, scans=scans)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--ns", default="")
    p.add_argument("--wait", type=float, default=300.0, help="주제를 기다리는 시간(s)")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "verdict.json").unlink(missing_ok=True)  # 앞 판 결과가 남지 않게
    rclpy.init()
    check = DriveCheck(a.ns)
    try:
        missing = check.wait(a.wait)
        if missing:
            result = dict(verdict="FAIL", missing_topics=missing)
        else:
            try:
                phases, window = check.drive()
            finally:
                check.send(0.0, 0.0)
            result = judge(check, phases, window)
    except Exception as e:  # 판정까지 못 간 까닭도 파일로 남긴다
        result = dict(verdict="FAIL", error=repr(e))
    scans = result.pop("scans", None)
    if scans:
        (a.out / "scans.json").write_text(json.dumps(scans), encoding="utf-8")
        result["scans"] = {n: {k: v for k, v in s.items() if k != "ranges"} for n, s in scans.items()}
    with (a.out / "received.csv").open("w", newline="") as f:
        rows = csv.writer(f)
        rows.writerow(("t", "topic", "x", "y", "yaw"))
        rows.writerows((round(t, 3), n, *(round(v, 6) for v in pose)) for t, n, pose in check.poses)
    (a.out / "verdict.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(json.dumps(result, indent=1))
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
