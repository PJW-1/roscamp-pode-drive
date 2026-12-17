#!/usr/bin/env python3
"""녹화한 바퀴 odom · 자이로를 진짜 ekf_node에 시계를 밀며 흘려 EKF odom을 남긴다. 이어서 코너 회전량을 채점한다.

    ROS_DOMAIN_ID=<쓰지 않는 번호> python3 ekf.py run <bag> <로봇 이름> <out.npz> [--scale 1.035] [--clean]
    python3 ekf.py score <자료 폴더> <ekf 폴더> <bag 이름 ...>

--clean은 튄 값을 미리 빼고 넣는다(EKF의 이상값 문턱이 막았는지 견줄 때).
"""
from __future__ import annotations

import argparse
import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import bagdata as bd
import numpy as np

CONFIG = Path(__file__).resolve().parents[1] / "ekf.yaml"
SCALE = 1.035


def run(bag, ns, scale=SCALE, clean=False, config=CONFIG, early=0.0):
    """(시각, x, y, yaw, vx, w) 배열을 돌려준다. 시작 자세는 바퀴 odom에 맞춘다."""
    import imu_check as ic
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu

    d = bd.load(bag, ns)
    imu = (d.imu[~ic.spikes(d.imu)] if clean else d.imu).copy()
    imu[:, 0] -= early
    stamp = lambda t: Time(nanoseconds=int(round(t * 1e9))).to_msg()  # noqa: E731
    rclpy.init()
    node = rclpy.create_node("ekf_replay", namespace=ns)
    out = []

    def on_odom(m):
        p, v = m.pose.pose, m.twist.twist
        out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                    bd.yaw_of(p.orientation), v.linear.x, v.angular.z))
    node.create_subscription(Odometry, "odometry/filtered", on_odom, 100)
    pub_o = node.create_publisher(Odometry, "odom_wheel", 100)
    pub_i = node.create_publisher(Imu, "imu_ekf", 100)
    pub_c = node.create_publisher(Clock, "/clock", 10)
    with tempfile.TemporaryDirectory() as tmp:
        log = (Path(tmp) / "log").open("w")
        p = subprocess.Popen(["/opt/ros/jazzy/lib/robot_localization/ekf_node", "--ros-args", "-r", f"__ns:=/{ns}",
                              "--params-file", str(config), "-p", "use_sim_time:=true",
                              "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static"],
                             stdout=log, stderr=log, start_new_session=True)
        try:
            end = time.monotonic() + 20
            while (pub_o.get_subscription_count() < 1 or pub_i.get_subscription_count() < 1
                   or node.count_publishers("odometry/filtered") < 1 or pub_c.get_subscription_count() < 1):
                pub_c.publish(Clock(clock=stamp(d.odom[0, 0] - 1.0)))  # 시계가 흘러야 준비를 마친다
                rclpy.spin_once(node, timeout_sec=0.05)
                if time.monotonic() > end or p.poll() is not None:
                    raise RuntimeError("ekf_node가 뜨지 않음: " + (Path(tmp) / "log").read_text()[-800:])
            i = np.searchsorted(imu[:, 0], d.odom[0, 0])
            for o in d.odom:
                m = Odometry()
                m.header.stamp, m.header.frame_id, m.child_frame_id = stamp(o[0]), "odom", "base_footprint"
                m.twist.twist.linear.x, m.twist.twist.angular.z = float(o[4]), float(o[5])
                m.pose.pose.orientation.w = 1.0
                while i < len(imu) and imu[i, 0] <= o[0]:
                    g = Imu()
                    g.header.stamp, g.header.frame_id = stamp(imu[i, 0]), "base_footprint"
                    g.angular_velocity.z = float(imu[i, 3] / scale)
                    g.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
                    g.orientation.w = 1.0
                    pub_i.publish(g)
                    i += 1
                pub_o.publish(m)
                time.sleep(0.001)  # 센서 값이 시계보다 먼저 닿게
                n = len(out)
                pub_c.publish(Clock(clock=stamp(o[0] + 0.002)))
                a = time.monotonic()
                while len(out) == n and time.monotonic() - a < 0.02:
                    rclpy.spin_once(node, timeout_sec=0.005)
            text = (Path(tmp) / "log").read_text()
        finally:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
            node.destroy_node()
            rclpy.shutdown()
    E = np.array(out)
    E = E[np.unique(E[:, 0], return_index=True)[1]]
    w0 = bd.interp_pose(E[0, 0], d.odom[:, 0], d.odom[:, 1:4])
    E[:, 1:4] = bd.compose(bd.compose(w0, bd.inverse(E[0, 1:4])), E[:, 1:4])
    E[:, 3] = np.unwrap(E[:, 3])
    return E, text


def corners(d, T, t1, *odoms):
    """바퀴 기록으로 찾은 코너. 견주는 odom이 모두 있는 시간에서만 고른다."""
    import events as ev
    return ev.corners(d, max(T[0, 0], *(o[0, 0] for o in odoms)), min(t1, *(o[-1, 0] for o in odoms)))


def turn_errors(T, odom, C):
    """코너마다 (odom 회전량 - 라이다 회전량), 도."""
    import events as ev
    return np.degrees(ev.turned(odom[:, 0], np.unwrap(odom[:, 3]), C) - ev.turned(*ev.truth_yaw(T), C))


def metre_errors(T, odom, t1, step=1.0):
    """정답으로 1 m 달릴 때마다 벌어진 자리(cm)."""
    ok = T[(T[:, 6] > 0) & (T[:, 0] >= odom[0, 0]) & (T[:, 0] <= min(t1, odom[-1, 0]))]
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(ok[:, 1:3], axis=0).T))])
    k = [int(np.searchsorted(s, x)) for x in np.arange(0, s[-1], step)]
    P, O = ok[k, 1:4], bd.interp_pose(ok[k, 0], odom[:, 0], odom[:, 1:4])
    a, b = bd.compose(bd.inverse(P[:-1]), P[1:]), bd.compose(bd.inverse(O[:-1]), O[1:])
    return 100 * np.hypot(*(a - b)[:, :2].T)


def median_diff(a, b, n=10000):
    """짝지은 |a|, |b|의 중앙값 차이와 표준오차(코너를 다시 뽑아)."""
    a, b = np.abs(a), np.abs(b)
    k = np.random.default_rng(0).integers(0, len(a), (n, len(a)))
    return float(np.median(a) - np.median(b)), float((np.median(a[k], 1) - np.median(b[k], 1)).std())


def score(data, ekf, names):
    import sweep
    import truth as tr
    print("| bag | 코너 | 바퀴만 중앙값 · 90 % (도) | EKF 중앙값 · 90 % (도) | 차이(EKF - 바퀴) ± 표준오차 | 판정 |"
          " 1 m 자리 오차 중앙값 바퀴 · EKF (cm) |\n|---|---|---|---|---|---|---|")
    for b in names:
        d, T = tr.load(data / "bags" / b, b[-5:]), np.load(data / "truth" / f"{b}.npz")["truth"]
        t1 = sweep.T1.get(b, math.inf)
        E = np.load(ekf / f"{b}.npz")["odom"]
        C = corners(d, T, t1, d.odom, E)
        w, e = turn_errors(T, d.odom, C), turn_errors(T, E, C)
        diff, se = median_diff(e, w)
        ok = "작음" if diff < -2 * se else "같음" if diff <= 2 * se else "큼"
        q = lambda x: f"{np.median(abs(x)):.2f} · {np.percentile(abs(x), 90):.2f}"  # noqa: E731
        print(f"| {b} | {len(w)} | {q(w)} | {q(e)} | {diff:+.2f} ± {se:.2f} | {ok} |"
              f" {np.median(metre_errors(T, d.odom, t1)):.2f} · {np.median(metre_errors(T, E, t1)):.2f} |")
        c = ekf / f"{b}_clean.npz"
        if c.exists():
            x = np.abs(turn_errors(T, np.load(c)["odom"], C) - e)
            print(f"  {b}: 튄 값을 미리 뺀 EKF와 코너 회전량 차이 최대 {x.max():.2f}도")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("bag")
    r.add_argument("ns")
    r.add_argument("out")
    r.add_argument("--scale", type=float, default=SCALE)
    r.add_argument("--clean", action="store_true")
    r.add_argument("--early", type=float, default=0.0, help="자이로 시각을 이만큼(s) 당긴다(늦음을 볼 때)")
    s = sub.add_parser("score")
    s.add_argument("data", type=Path)
    s.add_argument("ekf", type=Path)
    s.add_argument("names", nargs="+")
    a = ap.parse_args()
    if a.cmd == "run":
        b0 = time.monotonic()
        odom, text = run(a.bag, a.ns, a.scale, a.clean, early=a.early)
        np.savez_compressed(a.out, odom=odom, scale=a.scale, clean=a.clean)
        print(f"{Path(a.out).stem}: EKF {len(odom)}개, {time.monotonic() - b0:.0f} s", text[-300:])
    else:
        score(a.data, a.ekf, a.names)
