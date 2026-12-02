#!/usr/bin/env python3
"""기준 2판의 움직이는 장애물. python3 ref_mover.py --mode box|person --out <판 폴더> [--dry-run]

box: CLEAN_SENT "edge 1" 뒤 3 s에 정지 상자를 두고, 60 s 뒤 치운다.
person: CLEAN_SENT "edge 2" 뒤 6 s에 원기둥을 두고 (1.78,0.46)->(1.78,0.18)로 0.20 m/s로 한 번 옮긴다.
        로봇이 중심에서 0.25 m 안이면 멈춰 기다리고, 끝에서 5 s 뒤 치운다. 시간은 모두 시뮬 시간.
"""
import argparse
import json
import math
import sys
from pathlib import Path

WORLD = "arena"
HZ = 20.0
BOX = {"name": "ref_box", "trigger": "edge 1", "delay": 3.0, "hold": 60.0,
       "shape": "box", "size": (0.12, 0.12, 0.25), "xy": (1.30, 0.086)}
PERSON = {"name": "ref_person", "trigger": "edge 2", "delay": 6.0, "end_wait": 5.0,
          "shape": "cylinder", "size": (0.08, 0.5), "start": (1.78, 0.46), "end": (1.78, 0.18),
          "speed": 0.20, "yield_r": 0.25}
GZ_PY = ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
         "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python")


def plan(mode):
    if mode == "box":
        c = BOX
        return [f"CLEAN_SENT detail '{c['trigger']}*' 첫 사건 후 {c['delay']} s",
                f"{c['name']} 상자 {c['size']} m 생성 xy={c['xy']} yaw 0",
                f"생성 {c['hold']} s 뒤 제거 (/world/{WORLD}/remove)"]
    c = PERSON
    return [f"CLEAN_SENT detail '{c['trigger']}*' 첫 사건 후 {c['delay']} s",
            f"{c['name']} 원기둥 r={c['size'][0]} h={c['size'][1]} m 생성 xy={c['start']}",
            f"{c['start']} -> {c['end']} {c['speed']} m/s, {HZ:.0f} Hz set_pose_vector",
            f"로봇이 중심 {c['yield_r']} m 안이면 멈춤(양보)",
            f"끝 도달 {c['end_wait']} s 뒤 제거"]


def sdf(c):
    if c["shape"] == "box":
        geom = f"<box><size>{c['size'][0]} {c['size'][1]} {c['size'][2]}</size></box>"
        h = c["size"][2]
    else:
        geom = f"<cylinder><radius>{c['size'][0]}</radius><length>{c['size'][1]}</length></cylinder>"
        h = c["size"][1]
    return (f"<?xml version='1.0'?><sdf version='1.9'><model name='{c['name']}'>"
            f"<static>true</static><link name='link'><pose>0 0 {h / 2} 0 0 0</pose>"
            f"<collision name='c'><geometry>{geom}</geometry></collision>"
            f"<visual name='v'><geometry>{geom}</geometry>"
            f"<material><diffuse>0.9 0.4 0.1 1</diffuse></material></visual>"
            f"</link></model></sdf>")


def run(mode, out):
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

    cfg = BOX if mode == "box" else PERSON

    class Mover(Node):
        def __init__(self):
            super().__init__("ref_mover", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.gz = GzNode()
            self.log = open(Path(out) / "ref_mover.jsonl", "w", encoding="utf-8")
            self.state = "wait_event"  # wait_event -> wait_place -> active -> done
            self.t_next = 0.0
            self.t_place = 0.0
            self.pos = None
            self.robot = None
            self.travelled = 0.0
            self.t_end = None
            self.last = None
            self.create_subscription(FleetEvent, "/central/events", self._on_event,
                                     QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(Odometry, "/pode3/sim/truth", self._on_truth,
                                     qos_profile_sensor_data)
            self.create_timer(1.0 / HZ, self._tick)

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rec(self, **kw):
            self.log.write(json.dumps({"t": round(self.now(), 3), **kw}, ensure_ascii=False) + "\n")
            self.log.flush()

        def _on_truth(self, m):
            self.robot = (m.pose.pose.position.x, m.pose.pose.position.y)

        def _on_event(self, m):
            if self.state == "wait_event" and m.code == "CLEAN_SENT" and m.detail.startswith(cfg["trigger"]):
                self.t_next = self.now() + cfg["delay"]
                self.state = "wait_place"
                self.rec(ev="trigger", code=m.code, detail=m.detail)

        def _call(self, svc, req, rtype):
            ok, rep = self.gz.request(f"/world/{WORLD}/{svc}", req, rtype, Boolean, 5000)
            return bool(ok and rep.data)

        def _place(self):
            req = EntityFactory()
            req.sdf = sdf(cfg)
            self.pos = cfg["xy"] if mode == "box" else cfg["start"]
            req.pose.position.x, req.pose.position.y = self.pos
            ok = self._call("create", req, EntityFactory)
            self.t_place = self.now()
            self.rec(ev="place", name=cfg["name"], ok=ok, x=self.pos[0], y=self.pos[1])

        def _remove(self):
            req = Entity()
            req.name, req.type = cfg["name"], Entity.MODEL
            ok = self._call("remove", req, Entity)
            self.rec(ev="remove", name=cfg["name"], ok=ok)
            self.pos = None

        def _push(self):
            req = Pose_V()
            p = req.pose.add()
            p.name = cfg["name"]
            p.position.x, p.position.y = self.pos
            p.orientation.w = 1.0
            self.gz.request(f"/world/{WORLD}/set_pose_vector", req, Pose_V, Boolean, 500)

        def _tick(self):
            t = self.now()
            dt = 0.0 if self.last is None else max(0.0, t - self.last)
            self.last = t
            if self.state == "wait_place" and t >= self.t_next:
                self._place()
                self.state = "active"
            elif self.state == "active":
                if mode == "box":
                    if t - self.t_place >= cfg["hold"]:
                        self._remove()
                        self.state = "done"
                else:
                    self._move_person(dt, t)
            if self.pos is not None:
                self.rec(ev="pose", x=round(self.pos[0], 4), y=round(self.pos[1], 4))

        def _move_person(self, dt, t):
            sx, sy = cfg["start"]
            ex, ey = cfg["end"]
            length = math.hypot(ex - sx, ey - sy)
            if self.t_end is None:
                near = (self.robot is not None
                        and math.hypot(self.robot[0] - self.pos[0], self.robot[1] - self.pos[1]) < cfg["yield_r"])
                if not near:
                    self.travelled = min(length, self.travelled + cfg["speed"] * dt)
                f = self.travelled / length
                self.pos = (sx + (ex - sx) * f, sy + (ey - sy) * f)
                self._push()
                if self.travelled >= length:
                    self.t_end = t
            elif t - self.t_end >= cfg["end_wait"]:
                self._remove()
                self.state = "done"

    rclpy.init()
    node = Mover()
    try:
        while rclpy.ok() and node.state != "done":
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if node.pos is not None:
            try:
                node._remove()
            except Exception:
                pass
        node.log.close()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=("box", "person"), required=True)
    ap.add_argument("--out", default=".")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    if a.dry_run:
        print(f"mode={a.mode} world={WORLD} out={a.out}")
        for i, s in enumerate(plan(a.mode), 1):
            print(f"{i}. {s}")
        return
    run(a.mode, a.out)


if __name__ == "__main__":
    main()
