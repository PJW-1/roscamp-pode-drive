#!/usr/bin/env python3
"""기준 2판의 움직이는 장애물. python3 ref_mover.py --mode box|person --out <판 폴더> [--dry-run]

공통: CLEAN_SENT "edge 1" 첫 사건 뒤에 시작. 놓기 전에 모든 로봇 중심이 놓을 점에서 0.35 m 밖이어야 한다.
box: pode3 x < 1.20이고 놓기 검사를 통과하면 바로 놓고 60 s 뒤 치운다. 그 전에 x >= 1.20이면 놓지 않고 skipped를 적는다.
person: pode3 x >= 1.00이 되면 (1.45,0.29)에 원기둥을 두고 (1.45,0.15)로 0.15 m/s로 걷고, 12 s 서 있다가
        돌아와 치운다. 어떤 로봇이든 중심이 0.183 m 안이면 그 동안 멈춘다. 시간은 모두 시뮬 시간.
기록(ref_mover.jsonl): pose는 요청한 자리, push는 위치 요청의 응답, model은 Gazebo가 알린 모델의 실제 자세다.
model의 tm은 Gazebo 메시지의 시뮬 시각이다. 새 메시지가 오지 않으면 model을 적지 않는다.
"""
import argparse
import json
import math
import sys
from pathlib import Path

WORLD = "arena"
HZ = 20.0
ROBOTS = ("pode1", "pode2", "pode3")
SPAWN_CLEAR = 0.35
BOX = {"name": "ref_box", "trigger": "edge 1", "hold": 60.0, "x_max": 1.20,
       "shape": "box", "size": (0.12, 0.12, 0.25), "xy": (1.30, 0.086)}
PERSON = {"name": "ref_person", "trigger": "edge 1", "x_min": 1.00, "stay": 12.0,
          "shape": "cylinder", "size": (0.05, 0.30), "start": (1.45, 0.29), "end": (1.45, 0.15),
          "speed": 0.15, "hold_r": 0.05 + 0.083 + 0.05}
GZ_PY = ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
         "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python")


def plan(mode):
    if mode == "box":
        c = BOX
        return [f"CLEAN_SENT detail '{c['trigger']}*' 첫 사건 뒤, 모든 로봇 중심이 {c['xy']}에서 {SPAWN_CLEAR} m 밖이고 pode3 x < {c['x_max']}이면 바로 놓음",
                f"pode3 x >= {c['x_max']}가 먼저면 놓지 않고 skipped 기록",
                f"{c['name']} 상자 {c['size']} m 생성 xy={c['xy']} yaw 0",
                f"생성 {c['hold']} s 뒤 제거 (/world/{WORLD}/remove)"]
    c = PERSON
    return [f"CLEAN_SENT detail '{c['trigger']}*' 첫 사건 뒤 pode3 x >= {c['x_min']}까지 기다림",
            f"모든 로봇 중심이 {c['start']}에서 {SPAWN_CLEAR} m 밖일 때까지 {HZ:.0f} Hz로 검사(wait_spawn 한 번 기록)",
            f"{c['name']} 원기둥 r={c['size'][0]} h={c['size'][1]} m 생성 xy={c['start']}",
            f"{c['start']} -> {c['end']} {c['speed']} m/s, {HZ:.0f} Hz set_pose_vector",
            f"{c['stay']} s 서 있다가 {c['end']} -> {c['start']} {c['speed']} m/s로 돌아온 뒤 제거",
            f"어떤 로봇이든 중심이 원기둥 중심 {c['hold_r']:.3f} m 안이면 멈춤(hold 기록)"]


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
            # wait_event -> wait_x(person) -> wait_spawn -> active -> done
            self.state = "wait_event"
            self.t_place = 0.0
            self.pos = None
            self.robots = {}
            self.leg = "out"  # person: out -> stay -> back
            self.travelled = 0.0
            self.t_stay = None
            self.holding = False
            self.wait_logged = False
            self.last = None
            # Gazebo가 알리는 모델 자세(gz 쪽 스레드가 채운다)와 마지막으로 적은 값
            self.model = None
            self.model_logged = None
            self.gz.subscribe(Pose_V, f"/world/{WORLD}/pose/info", self._on_gz_poses)
            self.create_subscription(FleetEvent, "/central/events", self._on_event,
                                     QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
            for r in ROBOTS:
                self.create_subscription(Odometry, f"/{r}/sim/truth",
                                         lambda m, r=r: self._on_truth(r, m), qos_profile_sensor_data)
            self.create_timer(1.0 / HZ, self._tick)

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rec(self, **kw):
            self.log.write(json.dumps({"t": round(self.now(), 3), **kw}, ensure_ascii=False) + "\n")
            self.log.flush()

        def _on_truth(self, r, m):
            self.robots[r] = (m.pose.pose.position.x, m.pose.pose.position.y, self.now())

        def _on_gz_poses(self, m):
            for p in m.pose:
                if p.name == cfg["name"]:
                    tm = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
                    self.model = (p.position.x, p.position.y, p.position.z,
                                  p.orientation.z, p.orientation.w, tm)
                    return

        def _on_event(self, m):
            if self.state == "wait_event" and m.code == "CLEAN_SENT" and m.detail.startswith(cfg["trigger"]):
                self.state = "wait_spawn" if mode == "box" else "wait_x"
                self.rec(ev="trigger", code=m.code, detail=m.detail)

        def _min_dist(self, p):
            # 1 s 안에 위치를 받지 못한 로봇이 하나라도 있으면 가깝다고 본다(놓지 않고 움직이지 않음)
            t = self.now()
            if any(r not in self.robots or t - self.robots[r][2] > 1.0 for r in ROBOTS):
                return 0.0
            return min(math.hypot(x - p[0], y - p[1]) for x, y, _ in self.robots.values())

        def _call(self, svc, req, rtype):
            ok, rep = self.gz.request(f"/world/{WORLD}/{svc}", req, rtype, Boolean, 5000)
            return bool(ok and rep.data)

        def _place(self, xy):
            req = EntityFactory()
            req.sdf = sdf(cfg)
            self.pos = xy
            req.pose.position.x, req.pose.position.y = xy
            ok = self._call("create", req, EntityFactory)
            self.t_place = self.now()
            self.rec(ev="place", name=cfg["name"], ok=ok, x=xy[0], y=xy[1])

        def _remove(self):
            req = Entity()
            req.name, req.type = cfg["name"], Entity.MODEL
            ok = self._call("remove", req, Entity)
            self.rec(ev="remove", name=cfg["name"], ok=ok)
            self.pos = None
            self.model = None

        def _push(self):
            req = Pose_V()
            p = req.pose.add()
            p.name = cfg["name"]
            p.position.x, p.position.y = self.pos
            p.orientation.w = 1.0
            ok, rep = self.gz.request(f"/world/{WORLD}/set_pose_vector", req, Pose_V, Boolean, 500)
            self.rec(ev="push", ok=bool(ok), data=bool(ok and rep.data),
                     x=round(self.pos[0], 4), y=round(self.pos[1], 4))

        def _tick(self):
            t = self.now()
            dt = 0.0 if self.last is None else max(0.0, t - self.last)
            self.last = t
            p3 = self.robots.get("pode3")
            if self.state == "wait_x":
                if p3 is not None and p3[0] >= cfg["x_min"]:
                    self.state = "wait_spawn"
            if self.state == "wait_spawn":
                self._try_spawn(p3)
            elif self.state == "active":
                if mode == "box":
                    if t - self.t_place >= cfg["hold"]:
                        self._remove()
                        self.state = "done"
                else:
                    self._move_person(dt, t)
            if self.pos is not None:
                self.rec(ev="pose", x=round(self.pos[0], 4), y=round(self.pos[1], 4))
            # 모델의 실제 자세: 새 메시지이고, 자리가 바뀌었거나 앞 기록보다 1 s 뒤면 적는다
            got = self.model
            was = self.model_logged
            if got is not None and (was is None or got[5] > was[5]):
                if was is None or got[5] - was[5] >= 1.0 or math.dist(got[:3], was[:3]) > 1e-4:
                    self.model_logged = got
                    self.rec(ev="model", tm=round(got[5], 3), x=round(got[0], 4), y=round(got[1], 4),
                             z=round(got[2], 4), qz=round(got[3], 4), qw=round(got[4], 4))

        def _try_spawn(self, p3):
            xy = cfg["xy"] if mode == "box" else cfg["start"]
            if mode == "box" and p3 is not None and p3[0] >= cfg["x_max"]:
                self.rec(ev="skipped", reason="pode3 x >= x_max", x=round(p3[0], 3))
                self.state = "done"
                return
            if self._min_dist(xy) > SPAWN_CLEAR:
                self._place(xy)
                self.state = "active"
            elif not self.wait_logged:
                self.wait_logged = True
                self.rec(ev="wait_spawn", min_dist=round(self._min_dist(xy), 3))

        def _move_person(self, dt, t):
            hold = self._min_dist(self.pos) <= cfg["hold_r"]
            if hold != self.holding:
                self.holding = hold
                self.rec(ev="hold", on=hold, min_dist=round(self._min_dist(self.pos), 3))
            sx, sy = cfg["start"]
            ex, ey = cfg["end"]
            length = math.hypot(ex - sx, ey - sy)
            if self.leg == "stay":
                if t - self.t_stay >= cfg["stay"]:
                    self.leg = "back"
                return
            if hold:
                return
            step = cfg["speed"] * dt
            if self.leg == "out":
                self.travelled = min(length, self.travelled + step)
                if self.travelled >= length:
                    self.leg, self.t_stay = "stay", t
            else:
                self.travelled = max(0.0, self.travelled - step)
            f = self.travelled / length
            self.pos = (sx + (ex - sx) * f, sy + (ey - sy) * f)
            self._push()
            if self.leg == "back" and self.travelled <= 0.0:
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
