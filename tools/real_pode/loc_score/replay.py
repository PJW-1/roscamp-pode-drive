#!/usr/bin/env python3
"""녹화한 scan · odom을 진짜 nav2_amcl 노드에 다시 흘려 스캔마다의 map → odom을 남긴다.

스캔 하나를 넣고 AMCL의 답(tf)을 받은 뒤 다음 것을 넣는다. 그래서 PC 부하와 관계없이 같은 결과가 나온다.

    ROS_DOMAIN_ID=<쓰지 않는 번호> python3 replay.py <bag> <로봇 이름> <out.npz> \\
        ['{"sigma_hit": 0.03}'] [--skip 초] [--t1 끝 시각]

AMCL 값이 아닌 이 도구의 스위치(밑줄로 시작):
  "_deskew": true      입력 스캔을 바퀴 기록으로 편다
  "_ekf": <npz>        바퀴 odom 대신 ekf.py run이 쓴 odom을 넣는다
  "_scan": <npz>       deskew.py run이 쓴 스캔을 넣는다
  "_refresh": {"period_s": 2.0, "still_s": 1.0}
                       pode_fsm의 amcl_refresh와 같은 판단(pode_fsm/amcl_refresh.py)으로, 서 있는 동안
                       request_nomotion_update를 부른다. 노드처럼 bag의 odom마다 판단한다
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import bagdata as bd
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
PARAMS = HERE.parents[2] / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
FSM = HERE.parents[2] / "pode" / "pode_fsm"  # amcl_refresh.py(ROS 없음)를 그대로 쓴다
MAP = HERE.parent / "maps" / "arena_v7_fine.yaml"


def start_nodes(ns, over, pose, tmp):
    amcl = yaml.safe_load(PARAMS.read_text())["amcl"]["ros__parameters"]
    amcl.update(over)
    amcl.update(use_sim_time=True, set_initial_pose=True,
                initial_pose=dict(x=float(pose[0]), y=float(pose[1]), z=0.0, yaw=float(pose[2])))
    f = Path(tmp) / "p.yaml"
    f.write_text(yaml.safe_dump({f"/{ns}/amcl": {"ros__parameters": amcl}, f"/{ns}/map_server": {
        "ros__parameters": dict(use_sim_time=True, yaml_filename=str(MAP), topic_name=amcl["map_topic"],
                                frame_id="map")}}))
    log = (Path(tmp) / "log").open("w")
    rm = ["--params-file", str(f), "-r", f"__ns:=/{ns}", "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static"]
    return [subprocess.Popen([f"/opt/ros/jazzy/lib/{p}/{e}", "--ros-args", "-r", f"__node:={e}", *rm],
                             stdout=log, stderr=log, start_new_session=True)
            for p, e in (("nav2_map_server", "map_server"), ("nav2_amcl", "amcl"))]


def flat(d, k):
    """도는 동안 번진 스캔을 바퀴 기록으로 펴서, 스캔 시작 시각에 한꺼번에 찍은 것처럼 바꾼다."""
    import truth as tr
    r = d.ranges[k].astype(float)
    n = len(r)
    ok = np.isfinite(r) & (r > 0.05)
    ang = d.head[0] + d.head[1] * np.arange(n)[ok] + math.pi
    p = np.stack([r[ok] * np.cos(ang) + tr.LIDAR_X, r[ok] * np.sin(ang)], -1)
    t0 = d.scan_t[k, 0]
    tau = t0 + min(d.scan_t[k, 1], 0.15) * (1 - np.arange(n)[ok] / n)
    od = lambda t: bd.interp_pose(t, d.odom[:, 0], d.odom[:, 1:4])  # noqa: E731
    rel = bd.compose(bd.inverse(od(t0)), od(tau))
    c, s = np.cos(rel[:, 2]), np.sin(rel[:, 2])
    x, y = rel[:, 0] + c * p[:, 0] - s * p[:, 1] - tr.LIDAR_X, rel[:, 1] + s * p[:, 0] + c * p[:, 1]
    i = np.round((bd.wrap(np.arctan2(y, x) - math.pi) - d.head[0]) / d.head[1]).astype(int) % n
    out = np.full(n, np.inf)
    np.minimum.at(out, i, np.hypot(x, y))
    return out.astype(np.float32)


def replay(bag, ns, over, skip=0.0, t1=math.inf):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from lifecycle_msgs.srv import ChangeState
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    over = dict(over)
    deskew = over.pop("_deskew", False)  # AMCL 값이 아니라 입력 스캔을 펴는 이 도구의 스위치
    ekf = over.pop("_ekf", None)  # ekf.py run이 쓴 npz. 주면 바퀴 odom 대신 넣는다
    scan = over.pop("_scan", None)  # deskew.py run이 쓴 npz. 주면 노드가 편 스캔을 넣는다
    refresh = over.pop("_refresh", None)  # 주면 서 있는 동안 움직임 없는 갱신을 부른다(pode_fsm과 같은 판단)
    d = bd.load(bag, ns)
    if scan:
        d.ranges = np.load(scan)["ranges"]
    if ekf:
        d = bd.with_odom(d, np.load(ekf)["odom"])
    stamp = lambda t: Time(nanoseconds=int(round(t * 1e9))).to_msg()  # noqa: E731
    s0 = max(d.m2o[0, 0], d.odom[1, 0]) + 0.5 + skip
    ks = [k for k, t in enumerate(d.scan_t[:, 0]) if s0 <= t <= min(t1, d.odom[-1, 0] - 0.05)]
    first = d.scan_t[ks[0], 0]
    j = np.searchsorted(d.m2o[:, 0], first, "right") - 1
    pose = bd.compose(d.m2o[j, 1:4], bd.interp_pose(first, d.odom[:, 0], d.odom[:, 1:4]))
    rclpy.init()
    node = rclpy.create_node("loc_replay", namespace=ns)
    got = {}

    def on_tf(m):
        for g in m.transforms:
            if g.child_frame_id == "odom":
                q = g.transform
                key = round(g.header.stamp.sec + g.header.stamp.nanosec * 1e-9 - 1.0, 3)
                got[key] = (q.translation.x, q.translation.y, bd.yaw_of(q.rotation))
    node.create_subscription(TFMessage, f"/{ns}/tf", on_tf, 100)
    pub_tf = node.create_publisher(TFMessage, f"/{ns}/tf", 100)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_st = node.create_publisher(TFMessage, f"/{ns}/tf_static", latched)
    pub_ck = node.create_publisher(Clock, "/clock", 10)
    pub_sc = node.create_publisher(LaserScan, f"/{ns}/scan", 10)
    ref, ref_cli, ref_at = None, None, []
    if refresh is not None:
        import sys
        sys.path.insert(0, str(FSM))
        from pode_fsm.amcl_refresh import AmclRefresh, RefreshParams
        from std_srvs.srv import Empty
        ref = AmclRefresh(RefreshParams(**refresh))
        ref_cli = node.create_client(Empty, f"/{ns}/request_nomotion_update")
        ref_i = max(np.searchsorted(d.odom[:, 0], first) - 30, 0)

        def ref_advance(until):
            """until까지의 odom을 노드처럼 하나씩 see()에 넣고 due()를 묻는다. 부른 때가 있으면 참."""
            nonlocal ref_i
            hit = False
            while ref_i < len(d.odom) and d.odom[ref_i, 0] <= until:
                o = d.odom[ref_i]
                ref.see(o[0], o[4], o[5])
                if ref.due(o[0]):
                    ref.mark(o[0])
                    hit = True
                ref_i += 1
            return hit

    def tf(parent, child, t, x, y, yaw):
        m = TransformStamped()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp(t), parent, child
        m.transform.translation.x, m.transform.translation.y = float(x), float(y)
        m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return m

    rows, lost, took = [], 0, []
    with tempfile.TemporaryDirectory() as tmp:
        procs = start_nodes(ns, over, pose, tmp)
        try:
            pub_st.publish(TFMessage(transforms=[tf("base_footprint", "rplidar_link", first - 1, -0.017, 0, math.pi)]))
            for n in ("map_server", "amcl"):
                cli = node.create_client(ChangeState, f"/{ns}/{n}/change_state")
                if not cli.wait_for_service(20.0):
                    raise RuntimeError(f"{n} 서비스 없음")
                for tr in (1, 3):  # configure, activate
                    req = ChangeState.Request()
                    req.transition.id = tr
                    fut = cli.call_async(req)
                    end = time.monotonic() + 20
                    while not fut.done() and time.monotonic() < end:
                        pub_ck.publish(Clock(clock=stamp(first - 0.5)))
                        rclpy.spin_once(node, timeout_sec=0.02)
                    if not (fut.done() and fut.result().success):
                        raise RuntimeError(f"{n} 전환 {tr} 실패: " + (Path(tmp) / "log").read_text()[-800:])
            end = time.monotonic() + 1.0  # 지도 받을 틈
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            i = max(np.searchsorted(d.odom[:, 0], first) - 30, 0)
            for n, k in enumerate(ks):
                t = d.scan_t[k, 0]
                while i < len(d.odom) and (i == 0 or d.odom[i - 1, 0] <= t):
                    o = d.odom[i]
                    pub_tf.publish(TFMessage(transforms=[tf("odom", "base_footprint", o[0], *o[1:4])]))
                    i += 1
                m = LaserScan()
                m.header.stamp, m.header.frame_id = stamp(t), "rplidar_link"
                m.angle_min, m.angle_increment = float(d.head[0]), float(d.head[1])
                m.angle_max = -m.angle_min
                m.scan_time, m.range_min, m.range_max = 0.1, 0.05, 40.0
                m.ranges = (flat(d, k) if deskew else d.ranges[k]).tolist()
                pub_ck.publish(Clock(clock=stamp(t + 0.1)))
                if ref is not None and ref_advance(t):
                    # 부른 것이 다음 스캔보다 먼저 AMCL에 닿게 답을 받고 스캔을 넣는다
                    if not ref_cli.wait_for_service(5.0):
                        raise RuntimeError("request_nomotion_update 서비스 없음")
                    fut = ref_cli.call_async(Empty.Request())
                    end = time.monotonic() + 5.0
                    while not fut.done() and time.monotonic() < end:
                        rclpy.spin_once(node, timeout_sec=0.01)
                    if not fut.done():
                        raise RuntimeError("request_nomotion_update 답 없음")
                    ref_at.append(t)
                # 시작 때는 tf가 아직 안 닿았을 수 있어 조금 기다린다
                if n < 5:
                    time.sleep(0.1)
                a = time.monotonic()
                pub_sc.publish(m)
                key = round(t, 3)
                while time.monotonic() - a < (2.0 if n < 5 else 0.5) and not any(
                        x in got for x in (key, round(key - 0.001, 3), round(key + 0.001, 3))):
                    rclpy.spin_once(node, timeout_sec=0.05)
                hit = next((got[x] for x in (key, round(key - 0.001, 3), round(key + 0.001, 3)) if x in got), None)
                if hit is None:
                    lost += 1
                    continue
                took.append(time.monotonic() - a)
                rows.append((t, *hit))
            cpu = amcl_cpu_s(procs[1].pid)
        finally:
            for p in procs:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
            node.destroy_node()
            rclpy.shutdown()
    return np.array(rows), lost, np.array(took), np.array(ref_at), cpu


def amcl_cpu_s(pid):
    """그 프로세스가 지금까지 쓴 CPU 시간(사용자 + 커널, s). 못 읽으면 nan."""
    try:
        f = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")
    except (OSError, ValueError, IndexError):
        return math.nan


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("ns")
    ap.add_argument("out")
    ap.add_argument("over", nargs="?", default="{}")
    ap.add_argument("--skip", type=float, default=0.0)
    ap.add_argument("--t1", type=float, default=math.inf)
    a = ap.parse_args()
    b0 = time.monotonic()
    rows, lost, took, ref_at, cpu = replay(a.bag, a.ns, json.loads(a.over), a.skip, a.t1)
    np.savez_compressed(a.out, m2o=rows, lost=lost, took=took, over=a.over, ns=a.ns, skip=a.skip,
                        refresh=ref_at, amcl_cpu_s=cpu)
    print(f"{Path(a.out).stem}: 스캔 {len(rows)}, 답 없음 {lost}, 스캔마다 {1e3 * np.median(took):.1f} ms,"
          f" 움직임 없는 갱신 {len(ref_at)}, AMCL CPU {cpu:.1f} s, {time.monotonic() - b0:.0f} s", flush=True)
