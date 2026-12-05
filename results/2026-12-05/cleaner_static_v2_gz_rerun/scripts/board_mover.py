#!/usr/bin/env python3
"""TT-75 v2 판 하나의 물체 놓기 · 치우기와 판 끝. python3 board_mover.py --run v1_1 --out <판 폴더> [--dry-run]

12-04 results/2026-12-04/cleaner_static/scripts/board_mover.py를 그대로 옮겼다(판 이름만 v2). FollowWall 브랜치 results/2026-12-02/cleaner_c2c4_gz/ref_mover.py를 본떴다. 시간은 모두 시뮬 시간이다.
- 장면(scenes.SCENES)의 trigger 사건 첫 번째 뒤, 모든 로봇 중심이 놓을 점에서 0.35 m 밖이면 놓는다.
  1 s 안에 참 위치를 받지 못한 로봇이 있으면 가깝다고 보고 놓지 않는다.
- 치우는 판: 그 물체에서 0.10 m 안의 점을 알린 첫 CLEAN_OBSTACLE 뒤 5 s에 치운다.
- 판 끝: pode3의 CLEAN_LAPS_END를 받고(운반 판은 ORDER_SHIPPED 8개도) 3 s 뒤, 또는 시뮬 900 s에 끝낸다.
기록(board_mover.jsonl): place · remove는 요청과 응답, model은 Gazebo가 알린 모델의 실제 자세(tm은 Gazebo 시각),
event는 받은 관제 사건, end는 끝낸 까닭이다.
"""
import argparse
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenes  # noqa: E402

WORLD = "arena"
HZ = 20.0
CLEANER = "pode3"
TRANSPORTS = ("pode1", "pode2")
SHIPPED_NEEDED = 8
AT = re.compile(r"at \(([-\d.]+), ([-\d.]+)\)")
GZ_PY = ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
         "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python")


def plan(run: str) -> list[str]:
    b = scenes.board_of(run)
    out = [f"run {run}: group {b.group}, scene {b.scene}, clean_edge_every {b.edge_every},"
           f" cleaner_static_watch {b.watch}, fleet {b.fleet}"]
    if b.scene != "none":
        s = scenes.SCENES[b.scene]
        size = (f"box {2 * scenes.BOX_HALF} x {2 * scenes.BOX_HALF} x {scenes.BOX_HEIGHT} m"
                if s.shape == "box" else f"cylinder r {scenes.CYLINDER_R} h {scenes.CYLINDER_HEIGHT} m")
        out.append(f"place {s.name} ({size}) at {s.xy} after the first {s.trigger}"
                   f"{' ' + repr(s.detail) if s.detail else ''} when every robot is"
                   f" {scenes.SPAWN_CLEAR} m away")
        if b.clear:
            out.append(f"remove it {scenes.CLEAR_AFTER_S} s after the first CLEAN_OBSTACLE within"
                       f" {scenes.ALERT_NEAR} m of it")
    need = f" and {SHIPPED_NEEDED} ORDER_SHIPPED" if b.fleet else ""
    out.append(f"end 3 s after {CLEANER} CLEAN_LAPS_END{need}, or at sim {scenes.LIMIT_S:.0f} s")
    return out


def object_gap(scene, x, y) -> float:
    """점과 물체 겉면의 거리(안이면 0)."""
    cx, cy = scene.xy
    if scene.shape == "cylinder":
        return max(0.0, math.hypot(x - cx, y - cy) - scenes.CYLINDER_R)
    h = scenes.BOX_HALF
    return math.hypot(max(abs(x - cx) - h, 0.0), max(abs(y - cy) - h, 0.0))


def sdf(scene) -> str:
    if scene.shape == "box":
        s = 2 * scenes.BOX_HALF
        geom, h = f"<box><size>{s} {s} {scenes.BOX_HEIGHT}</size></box>", scenes.BOX_HEIGHT
    else:
        geom = (f"<cylinder><radius>{scenes.CYLINDER_R}</radius>"
                f"<length>{scenes.CYLINDER_HEIGHT}</length></cylinder>")
        h = scenes.CYLINDER_HEIGHT
    return (f"<?xml version='1.0'?><sdf version='1.9'><model name='{scene.name}'>"
            f"<static>true</static><link name='link'><pose>0 0 {h / 2} 0 0 0</pose>"
            f"<collision name='c'><geometry>{geom}</geometry></collision>"
            f"<visual name='v'><geometry>{geom}</geometry>"
            f"<material><diffuse>0.9 0.4 0.1 1</diffuse></material></visual>"
            f"</link></model></sdf>")


def run(run_name: str, out: str) -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    sys.path[:0] = [p for p in GZ_PY if p not in sys.path]
    from fleet_interfaces.msg import FleetEvent
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode

    board = scenes.board_of(run_name)
    scene = scenes.SCENES.get(board.scene)
    robots = (*TRANSPORTS, CLEANER) if board.fleet else (CLEANER,)

    class Mover(Node):
        def __init__(self):
            super().__init__("board_mover", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.gz = GzNode()
            self.log = open(Path(out) / "board_mover.jsonl", "w", encoding="utf-8")
            # wait_event -> wait_spawn -> placed -> removed ; 물체 없는 판은 none
            self.state = "wait_event" if scene else "none"
            self.robots = {}
            self.model = None
            self.model_logged = None
            self.alert_t = None
            self.laps_end_t = None
            self.shipped = 0
            self.end = None
            self.wait_logged = False
            if scene:
                self.gz.subscribe(Pose_V, f"/world/{WORLD}/pose/info", self._on_gz_poses)
            self.create_subscription(FleetEvent, "/central/events", self._on_event,
                                     QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
            for r in robots:
                self.create_subscription(Odometry, f"/{r}/sim/truth",
                                         lambda m, r=r: self._on_truth(r, m), qos_profile_sensor_data)
            self.create_timer(1.0 / HZ, self._tick)
            self.rec(ev="start", run=run_name, plan=plan(run_name))

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rec(self, **kw):
            self.log.write(json.dumps({"t": round(self.now(), 3), **kw}, ensure_ascii=False) + "\n")
            self.log.flush()

        def _on_truth(self, r, m):
            self.robots[r] = (m.pose.pose.position.x, m.pose.pose.position.y, self.now())

        def _on_gz_poses(self, m):
            for p in m.pose:
                if p.name == scene.name:
                    tm = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
                    self.model = (p.position.x, p.position.y, p.position.z, tm)
                    return

        def _on_event(self, m):
            self.rec(ev="event", code=m.code, source=m.source, detail=m.detail)
            if m.code == "ORDER_SHIPPED":
                self.shipped += 1
            if m.code == "CLEAN_LAPS_END" and m.source == CLEANER and self.laps_end_t is None:
                self.laps_end_t = self.now()
            if (self.state == "wait_event" and m.code == scene.trigger
                    and m.detail.startswith(scene.detail)):
                self.state = "wait_spawn"
                self.rec(ev="trigger", code=m.code, detail=m.detail)
            if (self.state == "placed" and board.clear and self.alert_t is None
                    and m.code == "CLEAN_OBSTACLE" and (got := AT.search(m.detail))
                    and object_gap(scene, float(got.group(1)), float(got.group(2)))
                    <= scenes.ALERT_NEAR):
                self.alert_t = self.now()
                self.rec(ev="alert", detail=m.detail)

        def _min_dist(self, p):
            t = self.now()
            if any(r not in self.robots or t - self.robots[r][2] > 1.0 for r in robots):
                return 0.0
            return min(math.hypot(x - p[0], y - p[1]) for x, y, _ in self.robots.values())

        def _call(self, svc, req, rtype):
            ok, rep = self.gz.request(f"/world/{WORLD}/{svc}", req, rtype, Boolean, 5000)
            return bool(ok and rep.data)

        def _place(self):
            req = EntityFactory()
            req.sdf = sdf(scene)
            req.pose.position.x, req.pose.position.y = scene.xy
            ok = self._call("create", req, EntityFactory)
            self.rec(ev="place", name=scene.name, ok=ok, x=scene.xy[0], y=scene.xy[1])
            self.state = "placed" if ok else "wait_spawn"

        def _remove(self):
            req = Entity()
            req.name, req.type = scene.name, Entity.MODEL
            ok = self._call("remove", req, Entity)
            self.rec(ev="remove", name=scene.name, ok=ok)
            if ok:
                self.state = "removed"
                self.model = None

        def _tick(self):
            t = self.now()
            if self.state == "wait_spawn":
                d = self._min_dist(scene.xy)
                if d > scenes.SPAWN_CLEAR:
                    self._place()
                elif not self.wait_logged:
                    self.wait_logged = True
                    self.rec(ev="wait_spawn", min_dist=round(d, 3))
            elif (self.state == "placed" and self.alert_t is not None
                    and t - self.alert_t >= scenes.CLEAR_AFTER_S):
                self._remove()
            got, was = self.model, self.model_logged
            if got is not None and (was is None or got[3] > was[3]):
                if was is None or got[3] - was[3] >= 1.0 or math.dist(got[:3], was[:3]) > 1e-4:
                    self.model_logged = got
                    self.rec(ev="model", tm=round(got[3], 3), x=round(got[0], 4),
                             y=round(got[1], 4), z=round(got[2], 4))
            done = self.laps_end_t is not None and (not board.fleet or self.shipped >= SHIPPED_NEEDED)
            if done and t - self.laps_end_t >= 3.0:
                self.end = "laps_end"
            elif t >= scenes.LIMIT_S:
                self.end = "limit"

    rclpy.init()
    node = Mover()
    try:
        while rclpy.ok() and node.end is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.rec(ev="end", why=node.end, shipped=node.shipped)
    except KeyboardInterrupt:
        node.rec(ev="end", why="interrupted", shipped=node.shipped)
    finally:
        if scene and node.state == "placed":
            try:
                node._remove()
            except Exception:
                pass
        node.log.close()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="판 이름 <묶음>_<번호>, 예: v1_1")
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
