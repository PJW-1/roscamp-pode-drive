"""명령 유실(H1 · H2) Gazebo 판의 가짜 관제(기준 4절). trial.py를 Gazebo에 맞춘다.

gz.launch.py fleet:=false로 pode3 한 대를 띄운 뒤 돈다(run_gz.sh). 남쪽 통로(y 0.24)에서
짝수 판은 동쪽, 홀수 판은 서쪽으로 A를 보내고, A가 움직이기 시작한 뒤 1~2 s에 B로 바꾼다
(V0: A 취소 → 간격 0 → B, V2: 취소 없이 B). B 끝 자세가 다음 판 시작 자세다.
되돌리기(bench_reset)가 없으므로 시작 자세에서 벗어나 있으면 MoveTo로 돌아간 뒤 시작한다.
자세는 Gazebo 참값(/pode3/sim/truth, 지도 좌표), 실시간 비는 /clock으로 판마다 잰다.
"""
import argparse
import json
import math
import os
import random
import signal
import sys
import threading
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import trial as tb  # noqa: E402
from analyze import classify  # noqa: E402

Y = 0.24  # 남쪽 통로(E-1 ~ GAP_S)
WEST, EAST = 0.30, 0.95  # 판 시작 · B 끝
A_FAR = {1: 1.10, -1: 0.20}  # A 목표(닿기 전에 B로 바뀐다)
# 목표 허용 오차(xy 0.05 m)보다 넓게: 안쪽이면 pode_fsm이 움직이지 않고 도착으로 끝낸다
HOME_XY, HOME_YAW = 0.08, 0.35
DELAY_S = (1.0, 2.0)  # A가 움직이기 시작한 뒤 B까지(기준 4절)
B_CAP_S = 30.0
RTF_MIN = 0.9


def leg(k):
    """판 k의 (시작, A 목표, B 목표). 자세는 (x, y, yaw)."""
    if k % 2 == 0:
        return (WEST, Y, 0.0), (A_FAR[1], Y, 0.0), (EAST, Y, math.pi)
    return (EAST, Y, math.pi), (A_FAR[-1], Y, math.pi), (WEST, Y, 0.0)


def yaw_gap(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def rtf(s0, s1):
    """(벽 monotonic, Gazebo 초) 두 점 사이의 실시간 비."""
    if s0 is None or s1 is None or s1[0] - s0[0] <= 0:
        return None
    return (s1[1] - s0[1]) / (s1[0] - s0[0])


class FleetGz(tb.Fleet):
    def __init__(self):
        super().__init__()
        self.sim = None  # (monotonic, Gazebo 초)
        self.create_subscription(Odometry, f"/{tb.NS}/sim/truth", self._on_truth, 100)
        self.create_subscription(Clock, "/clock", self._on_clock,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _on_odom(self, msg):
        # odom 틀 대신 Gazebo 참값(지도 좌표)을 쓴다
        pass

    def _on_truth(self, msg):
        tb.Fleet._on_odom(self, msg)

    def _on_clock(self, msg):
        self.sim = (time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9)

    def odom_age(self):
        return None


class BenchGz(tb.Bench):
    def __init__(self, node, variant, log, seed):
        super().__init__(node, variant, log)
        self.rng = random.Random(seed)

    def at(self, pose):
        p = self.n.pose()
        return (p is not None and math.hypot(p[0] - pose[0], p[1] - pose[1]) < HOME_XY
                and yaw_gap(p[2], pose[2]) < HOME_YAW)

    def go(self, target, timeout=40.0):
        p = self.n.pose()
        h = self.send_move(self.goal_plain([(p[0], p[1]), target[:2]], target))
        if h is None or not h.accepted:
            return None
        r = tb.wait_future(h.get_result_async(), timeout)
        if r is None:
            tb.wait_future(h.cancel_goal_async(), 2.0)
        return r

    def ready(self, timeout=240.0):
        n = self.n
        end = time.monotonic() + timeout
        for c in (n.move, n.follow):
            while not c.wait_for_server(timeout_sec=1.0):
                if time.monotonic() > end:
                    return False
        if not self.set_mode(end - time.monotonic()):
            return False
        # pode_fsm이 LOCALIZING을 벗어날 때까지 첫 판 시작 자세로 보내 본다
        while time.monotonic() < end:
            if n.pose() is not None and n.sim is not None:
                r = self.go(leg(0)[0])
                if r is not None and r.result.reason != "NAV_UNAVAILABLE":
                    self.idle()
                    return True
            time.sleep(1.0)
        return False

    def home(self, start):
        homes = 0
        while not self.at(start) and homes < 3:
            homes += 1
            self.go(start)
            self.idle()
        return homes

    def trial(self, case, k):
        n = self.n
        start, a_t, b_t = leg(k)
        delay = self.rng.uniform(*DELAY_S)  # 판이 못 재어져도 같은 순서로 뽑는다
        rec = {"variant": self.variant, "case": case, "trial": k, "error": "",
               "load1": round(os.getloadavg()[0], 1), "delay_s": round(delay, 3)}
        rec["pre_kicks"], _ = self.idle()
        rec["homes"] = self.home(start)
        if not self.at(start):
            rec["error"] = "not at start"
            return self.finish(rec, None, None, time.time(), time.monotonic())
        _, ok = self.idle()
        if not ok:
            rec["error"] = "not idle before trial"
            return self.finish(rec, None, None, time.time(), time.monotonic())
        t_a, wall_a, s_a = time.monotonic(), time.time(), n.sim
        n.prune(t_a - 1.0)
        p0 = n.pose()
        ha = self.send_move(self.goal_plain([(p0[0], p0[1]), a_t[:2]], a_t))
        if ha is None or not ha.accepted:
            rec["error"] = "A not accepted"
            return self.finish(rec, None, None, wall_a, t_a)
        a_res = ha.get_result_async()
        # A 피드백 + 그 뒤 0 아닌 cmd_vel + 1 cm 움직임, 그다음 1~2 s 더 간다
        end = t_a + 15.0
        t_go = None
        while time.monotonic() < end and not a_res.done():
            with n.lock:
                fb = [g["fb"][0] for g in n.goals.values()
                      if g["first"] >= t_a and g["fb"] is not None]
                moving = bool(fb) and any(nz and t > min(fb) for t, nz in n.cmds)
                p = n.odom[-1] if n.odom else None
            if t_go is None and moving and p is not None and \
                    math.hypot(p[1] - p0[0], p[2] - p0[1]) >= tb.MOVED_M:
                t_go = time.monotonic()
            if t_go is not None and time.monotonic() - t_go >= delay:
                break
            time.sleep(0.001)
        if t_go is None or a_res.done() or time.monotonic() - t_go < delay:
            rec["error"] = ("A ended before B" if a_res.done() else
                            "A did not start" if t_go is None else "A start timeout")
            return self.finish(rec, ha, None, wall_a, t_a)
        with n.lock:
            known = set(n.goals)
        p = n.pose()
        gb = self.goal_plain([(p[0], p[1]), b_t[:2]], b_t)
        t0 = time.monotonic()
        if self.variant == "V0":
            ha.cancel_goal_async()
        t_b, wall_b = time.monotonic(), time.time()
        fb_fut = n.move.send_goal_async(gb)
        rec["cancel_to_b_s"] = round(t_b - t0, 6)
        rec["a_sent"] = round(t_a - t_b, 4)
        rec["b_from"] = [round(v, 4) for v in p]
        rec["b_target"] = [round(b_t[0], 4), round(b_t[1], 4)]
        # 보기: B MoveTo 끝까지(궤적 기록, 판정은 analyze의 3.0 s 창)
        hb, b_res, b_acc_t = None, None, None
        while True:
            now = time.monotonic()
            rel = now - t_b
            if hb is None and fb_fut.done():
                hb = fb_fut.result()
                b_acc_t = now - t_b
                if hb is not None and hb.accepted:
                    b_res = hb.get_result_async()
                    b_res.add_done_callback(lambda f: setattr(f, "_fpcr_t", time.monotonic()))
            if hb is not None and not hb.accepted and rel >= 1.0:
                break
            if b_res is not None and b_res.done():
                break
            if rel >= B_CAP_S:
                break
            time.sleep(0.002)
        t_end = time.monotonic()
        rec["rtf"] = rtf(s_a, n.sim)  # 반올림하지 않는다(0.9 경계)
        rec["obs_end"] = round(t_end - t_b, 4)
        rec["b_moveto"] = {"accepted": None if hb is None else bool(hb.accepted),
                           "accept_t": None if b_acc_t is None else round(b_acc_t, 4)}
        if b_res is not None and b_res.done():
            r = b_res.result()
            rec["b_moveto"].update(result_t=round(self._done_at(b_res, t_b), 4),
                                   success=bool(r.result.success), reason=r.result.reason,
                                   status=int(r.status))
        self.fill(rec, t_b, known, t_end, True)
        if b_res is not None and not b_res.done():
            hb.cancel_goal_async()
            tb.wait_future(b_res, 3.0)
        if not a_res.done():
            ha.cancel_goal_async()
            tb.wait_future(a_res, 3.0)
        if a_res.done():
            r = a_res.result()
            rec["a_moveto"] = {"success": bool(r.result.success), "reason": r.result.reason}
        return self.finish(rec, None, None, wall_a, t_a, wall_b)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--variant", required=True, choices=["V0", "V2"])
    ap.add_argument("--n", type=int, required=True)
    ap.add_argument("--seed", type=int, default=1203)
    a = ap.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    node = FleetGz()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    bench = BenchGz(node, a.variant, Path(a.log), a.seed)
    if not bench.ready():
        print("stack not ready", flush=True)
        return 3
    print(f"ready {time.strftime('%T')} pose {node.pose()}", flush=True)
    tally = {"h1": 0, "h2": 0, "unaccepted": 0, "unmeasured": 0, "low_rtf": 0}
    t0 = time.monotonic()
    with open(a.out, "a", encoding="utf-8") as f:
        for k in range(a.n):
            rec = bench.trial("g0", k)
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            f.flush()
            c = classify(rec)
            for key in ("h1", "h2", "unaccepted"):
                tally[key] += bool(c[key])
            tally["unmeasured"] += bool(c["unmeasured"])
            tally["low_rtf"] += rec.get("rtf") is not None and rec["rtf"] < RTF_MIN
            if (k + 1) % 10 == 0 or k + 1 == a.n:
                print(f"g0 {k + 1}/{a.n} {tally} {time.monotonic() - t0:.0f}s", flush=True)
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
