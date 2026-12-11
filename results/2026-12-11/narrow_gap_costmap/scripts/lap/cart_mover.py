#!/usr/bin/env python3
"""회전 안전 판 하나의 카트 놓기와 판 끝. python3 cart_mover.py --run cartn_new_1 --out <판 폴더> [--dry-run]

board_mover.py(12-09)를 장면(scenes.RS_SCENES)에 맞게 넓혔다. 시간은 모두 시뮬 시간이다.
- 카트(scenes.CART)를 장면 자리에 놓고 치우지 않는다(판 끝 기록 뒤에만 치움).
  trigger CLEAN_LAP_START: 첫 바퀴 시작(또는 바로 뒤 청소 로봇의 첫 나가기 다리) 뒤 청소 로봇 중심이 0.35 m 밖일 때(board_mover와 같다).
  trigger start: 판 처음, 장면의 모든 로봇 참 위치를 1 s 안에 받았고 중심과 카트 사각형 거리가 REACH + CART_CLEAR 넘을 때.
- 판 끝: 청소 장면은 CLEAN_LAPS_END 3 s 뒤(laps_end), 운반 장면은 ORDER_SHIPPED가 장면 수를 채운 3 s 뒤(orders_done),
  또는 시뮬 900 s(limit).
기록(board_mover.jsonl, box_judge.box_present · gz_common.end_record가 읽는 꼴): place · model · event · end.
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import board_mover as bm  # noqa: E402 - sdf, is_trigger, GZ 경로
import scenes  # noqa: E402

HZ = 20.0
CART_NAME = "rs_cart"


def cart_box():
    return scenes.Box(name=CART_NAME, xy=(0.0, 0.0), half=scenes.CART.half, half_y=scenes.CART.half_y,
                      height=scenes.CART.height)


def rect_center_gap(rect, x, y):
    x0, y0, x1, y1 = rect
    return math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))


def clear_to_place(scene, poses, now):
    """놓아도 되는가. poses: {로봇: (x, y, 받은 시각)}. 1 s 안 위치가 없는 로봇이 있으면 거짓."""
    sc = scenes.RS_SCENES[scene]
    if sc.cart is None:
        return False
    if sc.trigger == "start":
        rect = scenes.rs_cart_rect(scene)
        for r in sc.robots:
            p = poses.get(r)
            if p is None or now - p[2] > 1.0 or rect_center_gap(rect, p[0], p[1]) <= scenes.REACH + scenes.CART_CLEAR:
                return False
        return True
    p = poses.get(scenes.CLEANER)
    if p is None or now - p[2] > 1.0:
        return False
    return math.hypot(p[0] - sc.cart[0], p[1] - sc.cart[1]) > scenes.SPAWN_CLEAR


def end_due(scene, laps_end_t, shipped_t, t):
    """판을 끝낼 까닭 또는 None. shipped_t는 장면 수째 ORDER_SHIPPED 시각."""
    sc = scenes.RS_SCENES[scene]
    if sc.cleaner and laps_end_t is not None and t - laps_end_t >= scenes.END_AFTER_S:
        return "laps_end"
    if not sc.cleaner and shipped_t is not None and t - shipped_t >= scenes.END_AFTER_S:
        return "orders_done"
    return "limit" if t >= scenes.LIMIT_S else None


def plan(run: str) -> list[str]:
    scene, cell, _ = scenes.rs_run(run)
    sc = scenes.RS_SCENES[scene]
    out = [f"run {run}: scene {scene} (scenario {sc.scenario}, robots {' '.join(sc.robots)}), cell {cell}"]
    if sc.cart is None:
        out.append("no cart in this scene")
    elif sc.trigger == "start":
        out.append(f"place {CART_NAME} ({2 * scenes.CART.half} x {2 * scenes.CART.hy} x {scenes.CART.height} m) at"
                   f" {sc.cart} at the start when every robot centre is over {scenes.REACH + scenes.CART_CLEAR:.3f} m"
                   " from the cart, never removed")
    else:
        out.append(f"place {CART_NAME} ({2 * scenes.CART.half} x {2 * scenes.CART.hy} x {scenes.CART.height} m) at"
                   f" {sc.cart} after the first {sc.trigger} when {scenes.CLEANER} is {scenes.SPAWN_CLEAR} m away,"
                   " never removed")
    what = f"{scenes.CLEANER} CLEAN_LAPS_END" if sc.cleaner else f"ORDER_SHIPPED #{sc.shipped}"
    out.append(f"end {scenes.END_AFTER_S:.0f} s after {what}, or at sim {scenes.LIMIT_S:.0f} s")
    return out


def run(run_name: str, out: str) -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    sys.path[:0] = [p for p in bm.GZ_PY if p not in sys.path]
    from fleet_interfaces.msg import FleetEvent
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode

    scene = scenes.rs_run(run_name)[0]
    sc = scenes.RS_SCENES[scene]
    box = cart_box()

    class Mover(Node):
        def __init__(self):
            super().__init__("cart_mover", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.gz = GzNode()
            self.log = open(Path(out) / "board_mover.jsonl", "w", encoding="utf-8")
            # wait_event -> wait_spawn -> placed (카트 없는 장면은 wait_event에 머문다)
            self.state = "wait_spawn" if sc.cart is not None and sc.trigger == "start" else "wait_event"
            self.poses = {}
            self.model = None
            self.model_logged = None
            self.laps_end_t = None
            self.shipped = 0
            self.shipped_t = None
            self.end = None
            self.wait_logged = False
            self.gz.subscribe(Pose_V, f"/world/{bm.WORLD}/pose/info", self._on_gz_poses)
            self.create_subscription(FleetEvent, "/central/events", self._on_event,
                                     QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
            for r in sc.robots:
                self.create_subscription(Odometry, f"/{r}/sim/truth", lambda m, r=r: self._on_truth(r, m),
                                         qos_profile_sensor_data)
            self.create_timer(1.0 / HZ, self._tick)
            self.rec(ev="start", run=run_name, plan=plan(run_name))

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rec(self, **kw):
            self.log.write(json.dumps({"t": round(self.now(), 3), **kw}, ensure_ascii=False) + "\n")
            self.log.flush()

        def _on_truth(self, robot, m):
            self.poses[robot] = (m.pose.pose.position.x, m.pose.pose.position.y, self.now())

        def _on_gz_poses(self, m):
            for p in m.pose:
                if p.name == box.name:
                    tm = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
                    self.model = (p.position.x, p.position.y, p.position.z, tm)
                    return

        def _on_event(self, m):
            self.rec(ev="event", code=m.code, source=m.source, detail=m.detail)
            if m.code == "CLEAN_LAPS_END" and m.source == scenes.CLEANER and self.laps_end_t is None:
                self.laps_end_t = self.now()
            if m.code == "ORDER_SHIPPED":
                self.shipped += 1
                if self.shipped == sc.shipped and self.shipped_t is None:
                    self.shipped_t = self.now()
            if (self.state == "wait_event" and sc.cart is not None
                    and bm.is_trigger(m.code, m.source, m.detail, sc.trigger)):
                self.state = "wait_spawn"
                self.rec(ev="trigger", code=m.code, detail=m.detail)

        def _call(self, svc, req, rtype):
            ok, rep = self.gz.request(f"/world/{bm.WORLD}/{svc}", req, rtype, Boolean, 5000)
            return bool(ok and rep.data)

        def _place(self):
            req = EntityFactory()
            req.sdf = bm.sdf(box)
            req.pose.position.x, req.pose.position.y = sc.cart
            ok = self._call("create", req, EntityFactory)
            self.rec(ev="place", name=box.name, ok=ok, x=sc.cart[0], y=sc.cart[1])
            self.state = "placed" if ok else "wait_spawn"

        def _remove(self):
            req = Entity()
            req.name, req.type = box.name, Entity.MODEL
            self.rec(ev="remove", name=box.name, ok=self._call("remove", req, Entity))

        def _tick(self):
            t = self.now()
            if self.state == "wait_spawn" and t > 0:
                if clear_to_place(scene, self.poses, t):
                    self._place()
                elif not self.wait_logged:
                    self.wait_logged = True
                    self.rec(ev="wait_spawn", poses={r: [round(v, 3) for v in p[:2]] for r, p in self.poses.items()})
            got, was = self.model, self.model_logged
            if got is not None and (was is None or got[3] > was[3]):
                if was is None or got[3] - was[3] >= 1.0 or math.dist(got[:3], was[:3]) > 1e-4:
                    self.model_logged = got
                    self.rec(ev="model", tm=round(got[3], 3), x=round(got[0], 4),
                             y=round(got[1], 4), z=round(got[2], 4))
            self.end = end_due(scene, self.laps_end_t, self.shipped_t, t)

    rclpy.init()
    node = Mover()
    try:
        while rclpy.ok() and node.end is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.rec(ev="end", why=node.end, shipped=node.shipped)
    except KeyboardInterrupt:
        node.rec(ev="end", why="interrupted", shipped=node.shipped)
    finally:
        if node.state == "placed":
            try:
                node._remove()
            except Exception:
                pass
        node.log.close()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="판 이름 <장면>_<칸>_<번호>, 예: cartn_new_1")
    ap.add_argument("--out", default=".")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    if a.dry_run:
        for i, s in enumerate(plan(a.run), 1):
            print(f"{i}. {s}")
        return
    run(a.run, a.out)


if __name__ == "__main__":
    main()
