"""막힌 자세에 로봇을 놓고 controller 하나로 원래 길을 따라가게 해, 빠져나오는지 참 자세로 잰다(Gazebo 하나, 로봇 하나, 관제 없음).
tools/nav_bench/run_bench.sh가 띄운다(BENCH_NODE). 시나리오 이름이 막힘의 종류(shelf · box · keepout)다.
빠져나옴 = 몸과 벽 · 진열대 · 상자의 틈이 0.05 m 이상이고 중심이 금지 구역 밖(Isaac 평가와 같음). 그 순간 멈춘다. 10 s가 시한이다.
닿음 = 틈이 0.005 m보다 작아짐(Isaac의 충돌 기준). 닿으면 그 판을 끝낸다."""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import FollowPath
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile

NB = Path(__file__).resolve().parents[3] / "tools" / "nav_bench"
sys.path.insert(0, str(NB))
import bench_node as bn  # noqa: E402
import movers as mv  # noqa: E402

LIMIT_S, SETTLE_S, STOP_S, TRIES = 10.0, 2.0, 5.0, 3
START_M, START_RAD = 0.01, math.radians(3.0)
AMCL_M, AMCL_RAD = 0.03, math.radians(5.0)  # 위치 추정이 이보다 틀린 판은 세지 않는다


# ---- 참 자세로 재는 것 ----
class Judge:
    def __init__(self, meta, site):
        from fleet_core.fleet_map.keepout import in_keepout
        (x0, x1), (y0, y1) = meta["footprint_x"], meta["footprint_y"]
        self.body = mv.rect(x0, y0, x1, y1)
        self.fixed = [mv.rect(*r) for r in meta["static_old"]]
        self.graze, self.free = meta["graze_m"], meta["escape_clear_m"]
        self.in_keepout = lambda x, y: in_keepout(site, x, y)

    def clear(self, pose, boxes):
        body = mv.to_world(self.body, *pose)
        rects = self.fixed + [mv.rect(x - s / 2, y - s / 2, x + s / 2, y + s / 2) for x, y, s in boxes]
        return min(mv.poly_dist(body, r) for r in rects)

    def escaped(self, pose, clear):
        return clear >= self.free and not self.in_keepout(pose[0], pose[1])


# ---- 노드: 놓기 · 상자 · 길 보내기는 nav_bench의 것을 쓴다 ----
class Escape(bn.Bench):
    def __init__(self, data, out, controllers):
        self.sizes = sorted({b[2] for r in data["rows"] for b in r["boxes"]})
        most = {s: max(sum(b[2] == s for b in r["boxes"]) for r in data["rows"]) for s in self.sizes}
        names = [(f"esc_{int(s * 1000)}_{k}", s) for s in self.sizes for k in range(most[s])]
        cfg = {"robot": "pode1", "world": "arena", "settle_s": 0.5, "park": {"x": 5.0, "y": 5.0},
               "movers": {n: mv.Mover(n, "box", (s, s, 0.25), ((5.0, 5.0),), 0.0) for n, s in names},
               "scenarios": {"escape": [n for n, _ in names]}, "controllers": controllers}
        super().__init__(cfg, "escape", out)
        self.follow = ActionClient(self, FollowPath, "/pode1/follow_path")
        self.clear_map = self.create_client(ClearEntireCostmap, "/pode1/local_costmap/clear_entirely_local_costmap")
        from fleet_core.fleet_map import load_fleet_map
        self.judge = Judge(data["meta"], load_fleet_map("v7"))
        self.amcl = None
        self.create_subscription(PoseWithCovarianceStamped, "/pode1/amcl_pose", self.on_amcl,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_amcl(self, msg):
        p = msg.pose.pose
        self.amcl = [p.position.x, p.position.y, 2.0 * math.atan2(p.orientation.z, p.orientation.w)]

    def amcl_off(self, at):
        """(위치 m, 방향 rad) 차이. 추정이 안 왔으면 None."""
        if self.amcl is None:
            return None
        return [math.dist(self.amcl[:2], at[:2]), abs(math.remainder(self.amcl[2] - at[2], math.tau))]

    def put_boxes(self, boxes):
        left = {s: [m.name for m in self.active if m.size[0] == s] for s in self.sizes}
        for i, m in enumerate(self.active):
            self.poses[m.name] = self._park(i)
        for x, y, s in boxes:
            self.poses[left[s].pop()] = (x, y, 0.0)
        for _ in range(TRIES):
            before = self.pose_errors
            self.push_poses()
            if self.pose_errors == before:
                return True
        return False

    def put_robot(self, pose):
        self.cfg["start"] = {"x": pose[0], "y": pose[1], "yaw_deg": math.degrees(pose[2])}
        self.cfg["start_tol_m"], self.cfg["start_tol_deg"] = START_M, math.degrees(START_RAD)
        for _ in range(TRIES):
            if self.teleport_to_start():
                return True
        return False

    def path_of(self, points):
        path = NavPath()
        path.header.frame_id, path.header.stamp = "map", self.get_clock().now().to_msg()
        for k, (x, y) in enumerate(points):
            a, b = (points[k], points[k + 1]) if k + 1 < len(points) else (points[k - 1], points[k])
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = bn.quat(math.atan2(b[1] - a[1], b[0] - a[0]))
            path.poses.append(ps)
        return path

    def one(self, row, controller):
        self.put_boxes([])
        self.wait(0.3)
        self.amcl = None
        placed = self.put_robot(row["pose"])
        boxed = self.put_boxes(row["boxes"])
        self.wait(0.3)
        cleared = self.clear_map.call_async(ClearEntireCostmap.Request())  # 앞 자리에서 본 것이 남지 않게(MPPI 칸이 쓴다)
        self.wait(SETTLE_S)  # local costmap이 새 자리와 상자를 본다
        at = self.pose()
        clear0 = self.judge.clear(at, row["boxes"])
        off = self.amcl_off(at)
        rec = {"row": row["row"], "kind": row["kind"], "controller": controller, "start": at, "clear0": clear0,
               "wanted": row["pose"], "isaac": row["isaac"], "amcl_off": off, "status": "", "escape_s": None,
               "touch_s": None, "min_clear": clear0}
        # 놓은 뒤 자리나 위치 추정이 틀렸거나, 상자를 못 놓았거나, 벌써 닿았거나, 벌써 빠져나온 자리는 세지 않는다
        rec["void"] = ("boxes" if not boxed else "costmap" if not cleared.done()
                       else "amcl" if off is None or off[0] > AMCL_M or off[1] > AMCL_RAD else "" if placed and not self.start_off() and clear0 >= self.judge.graze
                       and not self.judge.escaped(at, clear0) else "start")
        if not rec["void"]:
            self.drive(row, controller, rec)
        return rec

    def drive(self, row, controller, rec):
        self.rec = self.new_rec()
        goal = FollowPath.Goal(path=self.path_of(row["path"]), controller_id=controller,
                               goal_checker_id="general_goal_checker", progress_checker_id="progress_checker")
        if not self.follow.wait_for_server(timeout_sec=30.0):
            rec["void"] = "no server"
            return
        t0, wall0 = self.now(), time.monotonic()
        fut = self.follow.send_goal_async(goal)
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.02)
        handle = fut.result()
        if not handle.accepted:
            rec["void"], self.rec = "rejected", None
            return
        done, seen = handle.get_result_async(), 0
        while rclpy.ok() and self.now() - t0 < LIMIT_S:
            rclpy.spin_once(self, timeout_sec=0.02)
            truth = self.rec["truth"]
            for t, *pose in truth[seen:]:
                if t - t0 > LIMIT_S:
                    break
                clear = self.judge.clear(pose, row["boxes"])
                rec["min_clear"] = min(rec["min_clear"], clear)
                if clear < self.judge.graze:
                    rec["touch_s"] = t - t0
                elif self.judge.escaped(pose, clear):
                    rec["escape_s"] = t - t0
                if rec["touch_s"] is not None or rec["escape_s"] is not None:
                    break
            seen = len(truth)
            if rec["touch_s"] is not None or rec["escape_s"] is not None or done.done():
                break
        rec["status"] = bn.STATUS.get(done.result().status, "?") if done.done() else "RUNNING"
        if not done.done():
            stop = handle.cancel_goal_async()
            end = self.now() + STOP_S
            while rclpy.ok() and not (stop.done() and done.done()) and self.now() < end:
                rclpy.spin_once(self, timeout_sec=0.02)
            if not done.done():  # 앞 목표가 아직 명령을 낼 수 있으면 다음 판을 믿을 수 없다
                raise RuntimeError(f"{controller} did not stop in {STOP_S} s after the cancel")
        self.wait(0.5)  # 멈추는 동안 더 간 거리까지 본다
        log, self.rec = self.rec, None
        after = [self.judge.clear(p, row["boxes"]) for _, *p in log["truth"][seen:]]
        rec["min_clear_after"] = min(after, default=None)
        rec["dt_s"], rec["wall_s"], rec["t0"] = self.now() - t0, time.monotonic() - wall0, t0
        rec["truth"], rec["cmd"] = [[round(v, 4) for v in p] for p in log["truth"]], [[round(v, 4) for v in p] for p in log["cmd"]]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--config", required=True, help="poses.json")
    ap.add_argument("--scenario", required=True, choices=["shelf", "box", "keepout"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--repeats", type=int, default=0, help="only the first N poses (0 = all)")
    ap.add_argument("--controllers", nargs="+", required=True)
    args = ap.parse_args()
    data = json.loads(Path(args.config).read_text(encoding="utf-8"))
    rows = [r for r in data["rows"] if r["kind"] == args.scenario][:args.repeats or None]
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Escape(data, out, args.controllers)
    node.wait(1.0)
    node.spawn()
    wall = time.monotonic()
    first = node.now()
    try:
        for i, row in enumerate(rows):
            k = i % len(args.controllers)  # 자세마다 먼저 도는 쪽을 바꾼다
            for controller in args.controllers[k:] + args.controllers[:k]:
                name = out / f"{row['kind']}_{row['row']}_{controller}.json"
                if name.exists() and not json.loads(name.read_text(encoding="utf-8"))["void"]:
                    continue  # 무효 판은 이어 돌릴 때 다시 잰다
                rec = node.one(row, controller)
                name.with_suffix(".tmp").write_text(json.dumps(rec), encoding="utf-8")
                name.with_suffix(".tmp").replace(name)
                node.get_logger().info(f"{name.stem}: void {rec['void'] or '-'} escape {rec['escape_s']} touch {rec['touch_s']} "
                                       f"{rec['status']}")
        print(f"{args.scenario}: {len(rows)} poses, rtf {(node.now() - first) / (time.monotonic() - wall):.3f}", flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
