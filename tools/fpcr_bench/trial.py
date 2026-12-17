"""가짜 관제: pode_fsm의 MoveTo로 A를 보내고 B로 바꾸며 FollowPath status · feedback · cmd_vel을 잰다.

판 하나에 JSON 한 줄(trials.jsonl). 판정은 analyze.py가 한다(기준 문서 2.4).
경우: g0 · g1 · g5 · g20(간격 ms), near(도착 직전), order(주문 바꾸기, 간격 0), single(단독 주행).
V0은 A의 MoveTo를 취소한 뒤 간격을 두고 B를 보낸다. V1 · V2는 취소 없이 간격만큼 기다렸다 B를 보낸다.
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatusArray
from fleet_interfaces.action import MoveTo
from fleet_interfaces.srv import SetMode
from fleet_interfaces.msg import Segment
from geometry_msgs.msg import Pose, Pose2D, PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as NavPath
from pode_fsm.contract import default_contract_path, load_contract, to_ros_qos
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze import FORGOT, LOG_RE, LOST, classify, fp_cancel_seen  # noqa: E402

# ---- 판 설정(기준 문서 2.3 · 2.6) ----
NS = "pode3"
GAPS = {"g0": 0.0, "g1": 0.001, "g5": 0.005, "g20": 0.020, "order": 0.0, "near": 0.0}
A_LONG = (1.0, 0.0)  # 앞으로 1.0 m
A_SHORT = (0.3, 0.0)  # 도착 직전 경우의 짧은 A
B_LEN = 0.6  # 지금 자리에서 왼쪽(+y)으로
SINGLE = [(0.0, 0.0), (0.4, 0.0), (0.4, 0.4)]  # 0.8 m, 꺾임 하나
GOAL_TOL = 0.05  # general_goal_checker xy_goal_tolerance
NEAR_M = GOAL_TOL + 0.01
MOVED_M = 0.01  # "로봇이 움직이기 시작"
WIN_S = 3.0
FULL_CASES = ("g0", "order")  # B의 MoveTo 끝까지 보고 궤적을 남기는 경우(덮어쓰기 세트)
B_CAP_S = 20.0
TERMINAL = (4, 5, 6)


def pose_msg(x, y, yaw=0.0):
    p = Pose()
    p.position.x, p.position.y = float(x), float(y)
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def nav_path(points, yaw):
    path = NavPath()
    path.header.frame_id = "map"
    for x, y in points:
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.pose = pose_msg(x, y, yaw)
        path.poses.append(ps)
    return path


class Fleet(Node):
    def __init__(self):
        super().__init__("fpcr_fleet")
        c = load_contract(default_contract_path())
        self.move = ActionClient(self, MoveTo, c.name("move_to", pode=NS))
        self.follow = ActionClient(self, FollowPath, f"/{NS}/follow_path")
        self.mode = self.create_client(SetMode, c.name("robot_set_mode", robot=NS))
        self.reset = self.create_client(Trigger, f"/{NS}/bench_reset")
        self.hb = self.create_publisher(Header, c.name("heartbeat"), to_ros_qos(c.qos("heartbeat")))
        self.create_timer(0.5, lambda: self.hb.publish(Header(stamp=self.get_clock().now().to_msg())))
        self.lock = threading.Lock()
        self.goals = {}  # id → {"first", "st": [(t, s)], "fb": [첫, 끝, 수]}
        self.cmds = []  # (t, 0 아님)
        self.odom = []  # (받은 t, x, y, yaw, 메시지 시각 wall)
        status_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, f"/{NS}/follow_path/_action/status",
                                 self._on_status, status_qos)
        self.create_subscription(FollowPath.Impl.FeedbackMessage,
                                 f"/{NS}/follow_path/_action/feedback", self._on_fb, 100)
        self.create_subscription(Twist, f"/{NS}/cmd_vel", self._on_cmd, 100)
        self.create_subscription(Odometry, f"/{NS}/odom", self._on_odom, 100)

    # ---- 관찰 콜백 ----
    def _on_status(self, msg):
        now = time.monotonic()
        with self.lock:
            for s in msg.status_list:
                gid = bytes(s.goal_info.goal_id.uuid).hex()
                g = self.goals.setdefault(gid, {"first": now, "st": [], "fb": None})
                if not g["st"] or g["st"][-1][1] != s.status:
                    g["st"].append((now, int(s.status)))

    def _on_fb(self, msg):
        now = time.monotonic()
        gid = bytes(msg.goal_id.uuid).hex()
        with self.lock:
            g = self.goals.setdefault(gid, {"first": now, "st": [], "fb": None})
            if g["fb"] is None:
                g["fb"] = [now, now, 1]
            else:
                g["fb"][1] = now
                g["fb"][2] += 1

    def _on_cmd(self, msg):
        nz = abs(msg.linear.x) > 1e-6 or abs(msg.angular.z) > 1e-6
        with self.lock:
            self.cmds.append((time.monotonic(), nz))

    def _on_odom(self, msg):
        p = msg.pose.pose
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        with self.lock:
            self.odom.append((time.monotonic(), p.position.x, p.position.y, yaw,
                              msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))

    # ---- 조회 ----
    def pose(self):
        with self.lock:
            return self.odom[-1][1:4] if self.odom else None

    def odom_age(self):
        # 마지막으로 처리한 odom이 얼마나 묵었나(바쁜 PC에서 콜백이 밀리면 커진다)
        with self.lock:
            return time.time() - self.odom[-1][4] if self.odom else None

    def active_goals(self):
        with self.lock:
            return [k for k, g in self.goals.items() if g["st"] and g["st"][-1][1] not in TERMINAL]

    def prune(self, before):
        with self.lock:
            self.cmds = [c for c in self.cmds if c[0] >= before]
            self.odom = self.odom[-5:] + [o for o in self.odom[:-5] if o[0] >= before]
            self.odom.sort()
            old = [k for k, g in self.goals.items() if g["first"] < before - 30.0]
            for k in old:
                del self.goals[k]


def wait_future(fut, timeout):
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.002)
    return fut.result() if fut.done() else None


class Bench:
    def __init__(self, node: Fleet, variant: str, log: Path):
        self.n, self.variant = node, variant
        self.log = open(log, encoding="utf-8", errors="replace") if log.exists() else None
        if self.log:
            self.log.seek(0, 2)

    # ---- 준비: 서버와 pode_fsm 준비 ----
    def set_mode(self, timeout):
        """pode_fsm은 모드를 받기 전에는 목표를 거절한다."""
        if not self.n.mode.wait_for_service(timeout_sec=max(0.0, timeout)):
            return False
        r = wait_future(self.n.mode.call_async(SetMode.Request(request_id="fpcr", mode="NORMAL")), 5.0)
        return r is not None and r.accepted

    def ready(self, timeout=120.0):
        n = self.n
        end = time.monotonic() + timeout
        for c in (n.move, n.follow):
            while not c.wait_for_server(timeout_sec=1.0):
                if time.monotonic() > end:
                    return False
        while not n.reset.wait_for_service(timeout_sec=1.0):
            if time.monotonic() > end:
                return False
        if not self.set_mode(end - time.monotonic()):
            return False
        # pode_fsm이 LOCALIZING을 벗어날 때까지 시험 goal(제자리)을 보내 본다
        while time.monotonic() < end:
            self.reset_pose()
            h = self.send_move(self.goal_plain([(0.0, 0.0), (0.05, 0.0)], (0.05, 0.0, 0.0)))
            if h is not None and h.accepted:
                res = wait_future(h.get_result_async(), 10.0)
                if res is not None and res.result.reason != "NAV_UNAVAILABLE":
                    self.idle()
                    return True
            time.sleep(1.0)
        return False

    # ---- goal 만들기 ----
    @staticmethod
    def goal_plain(points, target):
        g = MoveTo.Goal()
        g.target_id = "T"
        g.target_pose = Pose2D(x=float(target[0]), y=float(target[1]), theta=float(target[2]))
        g.path = [pose_msg(x, y) for x, y in points]
        g.final_goal = True
        g.mode = MoveTo.Goal.MODE_FOLLOW_PATH
        return g

    @staticmethod
    def goal_order(order_id, points, target):
        g = Bench.goal_plain(points, target)
        g.order_id, g.order_update_id = order_id, 0
        seg = Segment(seq_id=1, mode=Segment.MODE_FOLLOW_PATH, controller_id="FollowPath",
                      path=nav_path(points, target[2]), end_node_id=f"N_{order_id}")
        g.base = [seg]
        g.horizon = []
        return g

    def send_move(self, goal, timeout=2.0):
        return wait_future(self.n.move.send_goal_async(goal), timeout)

    def reset_pose(self):
        # 되돌린 뒤 찍힌 odom이 원점에 올 때까지 기다린다(밀린 옛 odom을 쓰지 않게)
        t0 = time.time()
        wait_future(self.n.reset.call_async(Trigger.Request()), 2.0)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            with self.n.lock:
                o = self.n.odom[-1] if self.n.odom else None
            if o is not None and o[4] >= t0 and math.hypot(o[1], o[2]) < 0.005:
                time.sleep(0.1)
                return True
            time.sleep(0.005)
        return False

    # ---- 남은 goal 끝내기: 대기 칸에 남은 goal은 새 goal 하나로 밀어낸다 ----
    def kick(self):
        p = self.n.pose() or (0.0, 0.0, 0.0)
        g = FollowPath.Goal(path=nav_path([(p[0], p[1]), (p[0], p[1])], p[2]),
                            controller_id="FollowPath", goal_checker_id="general_goal_checker",
                            progress_checker_id="progress_checker")
        h = wait_future(self.n.follow.send_goal_async(g), 2.0)
        if h is not None and h.accepted:
            if wait_future(h.get_result_async(), 2.0) is None:
                wait_future(h.cancel_goal_async(), 1.0)
        return h is not None

    def idle(self, timeout=2.0):
        kicks = 0
        for _ in range(3):
            end = time.monotonic() + timeout
            while time.monotonic() < end and self.n.active_goals():
                time.sleep(0.01)
            if not self.n.active_goals():
                break
            kicks += 1
            self.kick()
        # cmd_vel이 0이 되도록 잠깐 둔다
        time.sleep(0.1)
        return kicks, not self.n.active_goals()

    def read_log(self, wall_from, wall_to):
        hits = {"forgot": [], "lost": [], "lines": []}
        if not self.log:
            return hits
        for line in self.log.readlines():
            m = LOG_RE.search(line.strip())
            if not m:
                continue
            t = float(m.group(2))
            rel = round(t - wall_from, 4)
            if not wall_from <= t <= wall_to:
                continue
            if FORGOT in line:
                hits["forgot"].append(rel)
            if LOST in line:
                hits["lost"].append(rel)
            if "controller_server" in m.group(3) or "pode_fsm" in m.group(3):
                if len(hits["lines"]) < 25:
                    hits["lines"].append(f"{rel:+.3f} {m.group(3)}: {m.group(4)[:160]}")
        return hits

    # ---- 판 하나 ----
    def trial(self, case, k):
        n = self.n
        rec = {"variant": self.variant, "case": case, "trial": k, "error": "",
               "load1": round(os.getloadavg()[0], 1)}
        kicks0, ok = self.idle()
        rec["pre_kicks"] = kicks0
        if not self.reset_pose():
            rec["error"] = "no fresh odom after reset"
            return self.finish(rec, None, None, time.time(), time.monotonic())
        if not ok:
            # 앞 판의 goal이 남아 있으면 goal을 가릴 수 없다: 못 잰 판
            rec["error"] = "not idle before trial"
            return self.finish(rec, None, None, time.time(), time.monotonic())
        t_a = time.monotonic()
        wall_a = time.time()
        n.prune(t_a - 1.0)
        if case == "single":
            return self.single(rec, t_a, wall_a)
        ax, ay = A_SHORT if case == "near" else A_LONG
        if case == "order":
            ga = self.goal_order(f"A{k}", [(0.0, 0.0), (ax, ay)], (ax, ay, 0.0))
        else:
            ga = self.goal_plain([(0.0, 0.0), (ax, ay)], (ax, ay, 0.0))
        ha = self.send_move(ga)
        if ha is None or not ha.accepted:
            rec["error"] = "A not accepted"
            return self.finish(rec, None, None, wall_a, t_a)
        a_res = ha.get_result_async()
        # A 피드백 + 움직임(+ 도착 직전이면 남은 거리) 기다리기
        end = t_a + 8.0
        started = False
        while time.monotonic() < end and not a_res.done():
            with n.lock:
                fb = [g["fb"][0] for g in n.goals.values()
                      if g["first"] >= t_a and g["fb"] is not None]
                moving = bool(fb) and any(nz and t > min(fb) for t, nz in n.cmds)
                p = n.odom[-1] if n.odom else None
            if moving and p is not None and math.hypot(p[1], p[2]) >= MOVED_M:
                if case != "near" or math.hypot(p[1] - ax, p[2] - ay) < NEAR_M:
                    started = True
                    break
            time.sleep(0.001)
        if not started:
            rec["error"] = "A did not start" if not a_res.done() else "A ended before B"
            return self.finish(rec, ha, None, wall_a, t_a)
        with n.lock:
            known = set(n.goals)
        p = n.pose()
        rec["b_from_age"] = round(n.odom_age(), 4)
        bx, by = p[0], p[1] + B_LEN
        pts = [(p[0], p[1]), (bx, by)]
        gb = (self.goal_order(f"B{k}", pts, (bx, by, math.pi / 2)) if case == "order"
              else self.goal_plain(pts, (bx, by, math.pi / 2)))
        gap = GAPS[case]
        t0 = time.monotonic()
        if self.variant == "V0":
            ha.cancel_goal_async()
        while time.monotonic() - t0 < gap:
            pass
        t_b = time.monotonic()
        wall_b = time.time()
        fb_fut = n.move.send_goal_async(gb)
        rec["cancel_to_b_s"] = round(t_b - t0, 6)
        rec["a_sent"] = round(t_a - t_b, 4)
        rec["b_from"] = [round(p[0], 4), round(p[1], 4), round(p[2], 4)]
        rec["b_target"] = [round(bx, 4), round(by, 4)]
        # 보기: 3.0 s 또는 B MoveTo 끝(g0 · order는 끝까지)
        hb, b_res, b_acc_t = None, None, None
        full = case in FULL_CASES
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
            if full and rel >= B_CAP_S:
                break
            if not full and rel >= WIN_S:
                break
            time.sleep(0.002)
        t_end = time.monotonic()
        rec["obs_end"] = round(t_end - t_b, 4)
        rec["b_moveto"] = {"accepted": None if hb is None else bool(hb.accepted),
                           "accept_t": None if b_acc_t is None else round(b_acc_t, 4)}
        if b_res is not None and b_res.done():
            r = b_res.result()
            rec["b_moveto"].update(result_t=round(self._done_at(b_res, t_b), 4),
                                   success=bool(r.result.success), reason=r.result.reason,
                                   status=int(r.status))
        self.fill(rec, t_b, known, t_end, full)
        # 정리: B MoveTo 취소, 남은 FollowPath 끝내기
        if b_res is not None and not b_res.done():
            hb.cancel_goal_async()
            wait_future(b_res, 3.0)
        if not a_res.done():
            ha.cancel_goal_async()
            wait_future(a_res, 3.0)
        if a_res.done():
            r = a_res.result()
            rec["a_moveto"] = {"success": bool(r.result.success), "reason": r.result.reason}
        return self.finish(rec, None, None, wall_a, t_a, wall_b)

    def _done_at(self, fut, t_b):
        # 결과 future가 끝난 때를 따로 적어 둔다(콜백)
        return getattr(fut, "_fpcr_t", time.monotonic()) - t_b

    def fill(self, rec, t_b, known, t_end, full):
        n = self.n
        with n.lock:
            goals = []
            for gid, g in n.goals.items():
                if g["first"] < t_b - 15.0:
                    continue
                goals.append({
                    "id": gid[:8], "known": gid in known, "first": round(g["first"] - t_b, 4),
                    "st": [(round(t - t_b, 4), s) for t, s in g["st"]],
                    "fb_first": None if g["fb"] is None else round(g["fb"][0] - t_b, 4),
                    "fb_last": None if g["fb"] is None else round(g["fb"][1] - t_b, 4),
                    "fb_n": 0 if g["fb"] is None else g["fb"][2]})
            nz = [round(t - t_b, 4) for t, z in n.cmds if z and t_b <= t <= t_end]
            traj = ([(round(t - t_b, 3), round(x, 4), round(y, 4)) for t, x, y, *_ in n.odom
                     if t_b <= t <= t_end] if full else [])
        rec["goals"] = goals
        rec["cmd_nonzero"] = nz[:80]
        rec["first_cmd"] = nz[0] if nz else None
        rec["fp_cancel_seen"] = fp_cancel_seen(rec)
        if full:
            rec["traj"] = traj

    def single(self, rec, t_a, wall_a):
        n = self.n
        target = (SINGLE[-1][0], SINGLE[-1][1], math.pi / 2)
        h = self.send_move(self.goal_plain(SINGLE, target))
        if h is None or not h.accepted:
            rec["error"] = "single not accepted"
            return self.finish(rec, None, None, wall_a, t_a)
        res = wait_future(h.get_result_async(), 30.0)
        t_end = time.monotonic()
        with n.lock:
            traj = [(round(t - t_a, 3), round(x, 4), round(y, 4)) for t, x, y, *_ in n.odom
                    if t_a <= t <= t_end]
        if res is None:
            rec["error"] = "single timeout"
            wait_future(h.cancel_goal_async(), 1.0)
        else:
            rec["single"] = {"success": bool(res.result.success), "reason": res.result.reason,
                             "arrival_s": round(t_end - t_a, 4), "traj": traj}
        return self.finish(rec, None, None, wall_a, t_a)

    def finish(self, rec, ha, hb, wall_a, t_a, wall_b=None):
        for h in (ha, hb):
            if h is not None:
                wait_future(h.cancel_goal_async(), 1.0)
        kicks, idle = self.idle()
        rec["clean_kicks"] = kicks
        rec["clean_idle"] = idle
        wall_end = time.time()
        rec["wall"] = {"a": round(wall_a, 4), "b": None if wall_b is None else round(wall_b, 4),
                       "clean_end": round(wall_end, 4)}
        hits = self.read_log(wall_b or wall_a, wall_b + rec.get("obs_end", 0) if wall_b else wall_end)
        rec["log"] = hits
        return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--variant", required=True, choices=["V0", "V1", "V2"])
    ap.add_argument("--cases", required=True)
    ap.add_argument("--n", type=int, required=True)
    ap.add_argument("--n-order", type=int)
    ap.add_argument("--n-single", type=int)
    a = ap.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    node = Fleet()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    bench = Bench(node, a.variant, Path(a.log))
    if not bench.ready():
        print("stack not ready", flush=True)
        return 3
    print(f"ready {time.strftime('%T')}", flush=True)
    counts = {"order": a.n_order, "single": a.n_single}
    t0 = time.monotonic()
    with open(a.out, "a", encoding="utf-8") as f:
        for case in a.cases.split(","):
            n_case = counts.get(case) or a.n
            tally = {"h1": 0, "h2": 0, "unaccepted": 0, "unmeasured": 0}
            for k in range(n_case):
                rec = bench.trial(case, k)
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
                f.flush()
                if case != "single" and "goals" in rec:
                    c = classify(rec)
                    for key in ("h1", "h2", "unaccepted"):
                        tally[key] += bool(c[key])
                    tally["unmeasured"] += bool(c["unmeasured"])
                elif rec.get("error"):
                    tally["unmeasured"] += 1
                if (k + 1) % 50 == 0 or k + 1 == n_case:
                    print(f"{case} {k + 1}/{n_case} {tally} {time.monotonic() - t0:.0f}s",
                          flush=True)
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
