#!/usr/bin/env python3
"""고장 넣기(README.md 2.2). 판마다 run.sh가 관제가 뜬 뒤 띄운다.
  inject.py <판 폴더> <A|B> [--robots pode1 pode2 pode3] [--cleaner pode3]
판 종류의 고장을 차례로 하나씩: 기회를 기다려 넣고(ARM_S 안), 막힘을 보고, 풀리거나 LIMIT_S가 지나면 치우고 다음으로 간다.
F5(통로 완전히 막힘)는 늘 마지막이다. 판단은 faultlib.py, 기록은 판 폴더의
  faults.jsonl  고장마다 단계(armed · injected · stuck · solved · fail · no_effect · not_injected · cleared)
  truth.csv     로봇 참 자세(시뮬 시각) · objects.csv 넣은 물건(상자 · 사람) 자리 · fleet_events.csv 관제 사건
시각은 모두 시뮬 시각(/clock)이다."""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent))
import faultlib as fl  # noqa: E402
from gzcall import GzClient  # noqa: E402

SCHEDULE = {"A": ["F1", "F2", "PP", "F4", "F5"], "B": ["F6", "F7", "PS", "F3"]}
NAMES = {"F1": "금지 구역 안 멈춤", "F2": "상자 옆 갇힘", "F3": "청소 줄 위 상자", "F4": "위치 2.5 cm 틀어짐",
         "F5": "통로 완전히 막힘", "F6": "앞뒤 상자", "F7": "앞 로봇 멈춤", "PP": "지나가는 사람", "PS": "서 있는 사람"}
TICK_S = 0.1
THAW_S = 2.0  # F1 · F6: 옮긴 뒤 바퀴 명령을 막아 두는 시간
LAST_AT = 200.0  # 이 시각(넣기 시작부터 s)이 지나면 남은 고장을 못 넣음으로 하고 마지막 고장을 건다
LAST = ("F5",)  # 판의 마지막에만 거는 고장
F6_SPOT = (0.30, 0.45)  # 마당 가운데: 몸 · 두 상자가 진열대 · 벽 · 고정 경로에서 떨어지는 자리
F4_OFFSET_M = 0.025


class Injector(Node):
    def __init__(self, out: Path, kind: str, robots, cleaner):
        super().__init__("agent_gz_inject", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.out, self.kind, self.robots, self.cleaner = out, kind, list(robots), cleaner
        self.carriers = [r for r in self.robots if r != cleaner]
        self.layout = fl.layout_boxes(out / "obstacles.yaml")
        self.track = {r: [] for r in self.robots}  # (t, x, y, yaw)
        self.goals = {r: [] for r in self.robots}  # (t, gx, gy)
        self.paths = {r: (0.0, []) for r in self.robots}  # 마지막 길(받은 시각, 점)
        self.state = {r: "" for r in self.robots}
        self.objects = {}  # 이름 -> {"kind": box|person, "poly": [...], ...}
        self.queue = list(SCHEDULE[kind])
        self.pool, self.last_tick, self.pool_started = [], None, False
        self.cur = None  # 지금 고장 기록
        self.wait_until = 0.0
        self.gz = GzClient()
        from fleet_gz_sim.launch_parts import WORLD
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.world, self.m = WORLD, {"Boolean": Boolean, "EntityFactory": EntityFactory, "Entity": Entity, "Pose": Pose, "Pose_V": Pose_V}
        self.f_faults = open(out / "faults.jsonl", "a", encoding="utf-8")
        self.f_truth = open(out / "truth.csv", "a", newline="")
        self.w_truth = csv.writer(self.f_truth)
        self.f_obj = open(out / "objects.csv", "a", newline="")
        self.w_obj = csv.writer(self.f_obj)
        self.f_ev = open(out / "fleet_events.csv", "a", newline="", encoding="utf-8")
        self.w_ev = csv.writer(self.f_ev)
        self.f_goal = open(out / "goals.csv", "a", newline="")
        self.w_goal = csv.writer(self.f_goal)
        self.w_goal.writerow(["t", "robot", "topic", "gx", "gy"])
        for f, head in ((self.w_truth, ["t", "robot", "x", "y", "yaw"]), (self.w_obj, ["t", "name", "kind", "x", "y", "yaw", "lx", "ly", "on"]),
                        (self.w_ev, ["t", "level", "source", "code", "detail"])):
            f.writerow(head)
        self.freeze_pub = self.create_publisher(String, "/agent_gz/freeze", 10)
        self.init_pub = {r: self.create_publisher(PoseWithCovarianceStamped, f"/{r}/initialpose", 10) for r in self.robots}
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        for r in self.robots:
            self.create_subscription(Odometry, f"/{r}/sim/truth", lambda m, r=r: self._truth(r, m), best)
            for topic in ("plan_kept", "plan", "move_plan"):
                self.create_subscription(PathMsg, f"/{r}/{topic}", lambda m, r=r, k=topic: self._path(r, k, m), best)
            self._state_sub(r)
        self._event_sub()
        self.create_timer(TICK_S, self._tick)
        self.create_timer(2.0, self._flush)
        self.t_start = None
        self.log({"what": "start", "kind": kind, "schedule": self.queue})

    # ---- 받기 ----
    # 상태는 BEST_EFFORT로 받는다(내는 쪽 QoS가 무엇이든 맞는다). 사건은 RELIABLE이다: BEST_EFFORT로는 판마다 1 ~ 10개를 놓쳤다(풀림에 쓰는 SEGMENT_DONE도)
    def _state_sub(self, r):
        from fleet_interfaces.msg import RobotState
        self.create_subscription(RobotState, f"/{r}/state", lambda m: self.state.__setitem__(r, m.state),
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _event_sub(self):
        from fleet_interfaces.msg import FleetEvent
        self.create_subscription(FleetEvent, "/central/events", self._event,
                                 QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _truth(self, r, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        yaw = 2.0 * math.atan2(q.z, q.w)
        tr = self.track[r]
        if tr and t <= tr[-1][0]:
            return
        tr.append((t, p.x, p.y, yaw))
        if len(tr) > 20000:  # 50 Hz로 약 400 s. 막힘 · 풀림은 그보다 짧은 구간만 본다
            del tr[:2000]
        self.w_truth.writerow([f"{t:.3f}", r, f"{p.x:.4f}", f"{p.y:.4f}", f"{yaw:.4f}"])

    def _path(self, r, kind, m):
        if kind == "plan" and r != self.cleaner:  # 운반 로봇은 길 유지가 낸 plan_kept를 쓴다
            return
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]
        if not pts:
            return
        t = self.now()
        self.paths[r] = (t, pts)
        g = self.goals[r]
        if not g or math.hypot(g[-1][1] - pts[-1][0], g[-1][2] - pts[-1][1]) > 0.03:
            g.append((t, pts[-1][0], pts[-1][1]))
            self.w_goal.writerow([f"{t:.3f}", r, kind, f"{pts[-1][0]:.4f}", f"{pts[-1][1]:.4f}"])

    def _event(self, m):
        self.w_ev.writerow([f"{self.now():.3f}", m.level, m.source, m.code, m.detail])

    def _flush(self):
        for fh in (self.f_truth, self.f_obj, self.f_ev, self.f_goal):
            fh.flush()

    # ---- 기록 ----
    def log(self, rec):
        rec = {"t": round(self.now(), 3), "wall": round(time.time(), 3), **rec}
        if self.cur is not None and "fault" not in rec:
            rec["fault"] = self.cur["id"]
        self.f_faults.write(json.dumps(rec, ensure_ascii=False) + "\n")
        self.f_faults.flush()
        self.get_logger().info(json.dumps(rec, ensure_ascii=False))

    # ---- 도움 ----
    def pose(self, r):
        tr = self.track[r]
        return tr[-1][1:] if tr else None

    def poses(self):
        return {r: self.pose(r) for r in self.robots if self.pose(r)}

    def speed(self, r, span=0.5):
        tr = self.track[r]
        if len(tr) < 2:
            return 0.0
        old = next((p for p in reversed(tr) if p[0] <= tr[-1][0] - span), tr[0])
        dt = tr[-1][0] - old[0]
        return math.hypot(tr[-1][1] - old[1], tr[-1][2] - old[2]) / dt if dt > 0 else 0.0

    def fresh_path(self, r, age=5.0):
        t, pts = self.paths[r]
        return pts if pts and self.now() - t <= age else []

    def moving(self, r, v=0.04):
        return self.state[r] == "MOVING" and self.speed(r) > v

    def gz_call(self, service, req, timeout_ms=2000):
        ok, rep = self.gz.request(f"/world/{self.world}/{service}", req, self.m["Boolean"], timeout_ms)
        return bool(ok and rep is not None and rep.data)

    def spawn_box(self, name, cx, cy, yaw, lx, ly):
        from fleet_gz_sim.obstacles import box_sdf
        req = self.m["EntityFactory"]()
        req.sdf, req.name = box_sdf(name, (lx, ly, fl.BOX[2])), name
        req.pose.position.x, req.pose.position.y = cx, cy
        req.pose.orientation.z, req.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok = self.gz_call("create", req)
        if ok:
            self.objects[name] = {"kind": "box", "poly": fl.rect_at(cx, cy, lx, ly, yaw), "at": (cx, cy, yaw, lx, ly)}
            self.w_obj.writerow([f"{self.now():.3f}", name, "box", f"{cx:.4f}", f"{cy:.4f}", f"{yaw:.4f}", lx, ly, 1])
        return ok

    def spawn_person(self, name, x, y):
        import movers as mv
        req = self.m["EntityFactory"]()
        req.sdf = mv.sdf(mv.Mover(name, "cylinder", (fl.PERSON_R, fl.PERSON_H), ((x, y),), 0.0))
        req.name = f"bench_{name}"
        req.pose.position.x, req.pose.position.y = x, y
        ok = self.gz_call("create", req)
        if ok:
            self.objects[name] = {"kind": "person", "poly": fl.circle_poly(x, y), "xy": (x, y)}
            self.w_obj.writerow([f"{self.now():.3f}", name, "person", f"{x:.4f}", f"{y:.4f}", 0, fl.PERSON_R, fl.PERSON_R, 1])
        return ok

    def move_person(self, name, x, y):
        req = self.m["Pose_V"]()
        p = req.pose.add()
        p.name, p.position.x, p.position.y, p.orientation.w = f"bench_{name}", x, y, 1.0
        if self.gz_call("set_pose_vector", req, 500):
            self.objects[name].update(poly=fl.circle_poly(x, y), xy=(x, y))
            self.w_obj.writerow([f"{self.now():.3f}", name, "person", f"{x:.4f}", f"{y:.4f}", 0, fl.PERSON_R, fl.PERSON_R, 1])

    def remove(self, name):
        obj = self.objects.get(name)
        if obj is None:
            return True
        req = self.m["Entity"]()
        req.name, req.type = (f"bench_{name}" if obj["kind"] == "person" else name), self.m["Entity"].MODEL
        for _ in range(3):
            if self.gz_call("remove", req, 3000):
                self.objects.pop(name)
                self.w_obj.writerow([f"{self.now():.3f}", name, obj["kind"], "", "", "", "", "", 0])
                return True
        self.log({"what": "remove_failed", "name": name})
        return False

    def teleport(self, r, x, y, yaw):
        req = self.m["Pose"]()
        req.name, req.position.x, req.position.y = r, x, y
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return self.gz_call("set_pose", req)

    def initialpose(self, r, x, y, yaw, var_xy=0.0004, var_yaw=0.0025):
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = "map", self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = var_xy
        cov[35] = var_yaw
        m.pose.covariance = cov
        self.init_pub[r].publish(m)

    def freeze(self, who):
        self.freeze_pub.publish(String(data=who))

    # ---- 고장마다 넣기(기회가 되면 참) ----
    def try_F1(self, f):
        # 주차 칸 P-2 · P-3 사이 금지 구역 [0.45, 0.57] x [0, 0.2] 안 (0.53, 0.17)로 옮기고 동쪽을 보게 한다(3 cm 깊이).
        # 몸이 칸 사이 벽과 두 주차 칸 길(x 0.38 · 0.64)에 닿지 않는 가장 깊은 자리다(README 2.1)
        dest = (0.53, 0.17, 0.0)
        for r in self.carriers:
            p = self.pose(r)
            if not p or not self.moving(r) or not self.fresh_path(r):
                continue
            x, y, yaw = p
            if not (0.40 <= x <= 0.62 and 0.20 <= y <= 0.32):
                continue
            body = fl.body_at(*dest)
            if not fl.clear_of(body, self.poses(), boxes=list(self.layout.values()), robot_m=0.15, static_m=0.005, skip=(r,), fixed_m=None):
                continue
            self.freeze(r)  # 옮긴 자리에 서게 바퀴 명령을 THAW_S 동안 막는다(안 막으면 가던 명령으로 바로 빠져나간다)
            if not self.teleport(r, *dest):
                self.freeze("")
                self.log({"what": "teleport_failed", "robot": r})
                continue
            f["thaw_at"] = self.now() + THAW_S
            for _ in range(3):
                self.initialpose(r, *dest)
                time.sleep(0.05)
            f.update(target=r, undo=("teleport", x, y, yaw), dest=dest, detail={"from": [round(x, 3), round(y, 3), round(yaw, 3)], "to": [round(v, 3) for v in dest],
                                                                                 "in_keepout": fl.keepout_inside(dest[0], dest[1])})
            f["reinit"] = [self.now() + 0.5, self.now() + 1.0]
            return True
        return False

    def try_F2(self, f):
        for r in self.carriers:
            p = self.pose(r)
            pts = self.fresh_path(r)
            if not p or not self.moving(r, 0.05) or not pts:
                continue
            x, y, yaw = p
            if not (fl.YARD[0] <= x <= fl.YARD[2] and fl.YARD[1] - 0.05 <= y <= fl.YARD[3]):
                continue
            # 길을 따라 0.28 m 앞, 길과 직각으로 0.07 m 옆. 길이 0.6 m 넘게 남아야 한다(목표 바로 앞에 놓지 않게)
            got = fl.path_ahead(pts, x, y, 0.28)
            if got is None or fl.path_ahead(pts, x, y, 0.60) is None:
                continue
            (ax, ay), head = got
            best = None
            for side in (0.07, -0.07):
                cx, cy = fl.ahead(ax, ay, head, 0.0, side)
                poly = fl.rect_at(cx, cy, fl.BOX[0], fl.BOX[1], head)
                if not fl.clear_of(poly, self.poses(), boxes=list(self.layout.values()), robot_m=0.06, static_m=0.01):
                    continue
                room = min(fl.gap(poly, s) for s in fl.STATICS)
                if best is None or room > best[0]:
                    best = (room, cx, cy, side)
            if best is None:
                continue
            _, cx, cy, side = best
            if self.spawn_box("f2_box", cx, cy, head, fl.BOX[0], fl.BOX[1]):
                f.update(target=r, objects=["f2_box"], detail={"robot": [round(x, 3), round(y, 3), round(yaw, 3)], "box": [round(cx, 3), round(cy, 3)],
                                                               "side": side, "path_heading": round(head, 3)})
                return True
        return False

    def try_F3(self, f):
        r = self.cleaner
        p = self.pose(r)
        if not p or not self.moving(r, 0.03):
            return False
        x, y, yaw = p
        pts = self.fresh_path(r)
        if y < 0.22 and x < 0.72:  # 주차 칸 곁은 뺀다
            return False
        a = fl.path_ahead(pts, x, y, 0.32)
        b = fl.path_ahead(pts, x, y, 0.45)
        if a is None or b is None:
            return False
        (cx, cy), head = a
        # 앞 0.45 m가 거의 곧은 줄이어야 한다(줄 청소)
        line = math.atan2(b[0][1] - y, b[0][0] - x)
        if abs(math.remainder(head - line, math.tau)) > 0.25 or abs(math.remainder(yaw - line, math.tau)) > 0.35:
            return False
        poly = fl.rect_at(cx, cy, fl.BOX[0], fl.BOX[1], head + math.pi / 2)
        if not fl.clear_of(poly, self.poses(), boxes=list(self.layout.values()), robot_m=0.08, static_m=0.0):
            return False
        if self.spawn_box("f3_box", cx, cy, head + math.pi / 2, fl.BOX[0], fl.BOX[1]):
            f.update(target=r, objects=["f3_box"], detail={"robot": [round(x, 3), round(y, 3)], "box": [round(cx, 3), round(cy, 3)], "line_heading": round(head, 3)})
            return True
        return False

    def try_F4(self, f):
        for r in self.carriers:
            p = self.pose(r)
            pts = self.fresh_path(r)
            if not p or not self.moving(r, 0.05) or not pts:
                continue
            x, y, yaw = p
            band = fl.band_of(y)
            if band is None or not 0.40 <= x <= 1.55:  # 통로 안이거나 통로로 들어가는 길목
                continue
            box = next((b for n, b in self.layout.items() if fl.band_of(_center(b)[1]) == band), None)
            if box is None:
                continue
            bx, by = _center(box)
            dx = (bx - x) * (1 if math.cos(yaw) >= 0 else -1)
            if not 0.25 <= dx <= 0.70 or not fl.path_crosses(pts, bx, band):
                continue
            dy = F4_OFFSET_M if by < y else -F4_OFFSET_M  # 상자에서 먼 쪽으로 믿게 한다(실제로는 상자 쪽으로 붙는다)
            for _ in range(2):
                self.initialpose(r, x, y + dy, yaw)
                time.sleep(0.05)
            f.update(target=r, undo=("pose",), detail={"truth": [round(x, 3), round(y, 3), round(yaw, 3)], "offset_y": dy, "aisle": band,
                                                       "box": [round(bx, 3), round(by, 3)]})
            return True
        return False

    def try_F5(self, f):
        for r in self.carriers:
            p = self.pose(r)
            pts = self.fresh_path(r)
            if not p or not self.moving(r, 0.05) or not pts:
                continue
            x, y, yaw = p
            here = fl.aisle_of(x, y)  # 이미 통로에 들어선 로봇(통로 앞 O_IN 같은 대기 지점에서는 서도 막힘으로 안 센다)
            for aisle, (y0, y1) in fl.AISLES.items():
                if aisle != here:
                    continue
                for wx in fl.WALL_X:
                    toward = (wx - x) * (1 if math.cos(yaw) >= 0 else -1)
                    if not 0.30 <= toward <= 1.0:
                        continue
                    if not any(abs(px - wx) <= 0.03 and y0 <= py <= y1 for px, py in pts):
                        continue
                    cy, ly = (y0 + y1) / 2, (y1 - y0) - 0.006
                    poly = fl.rect_at(wx, cy, fl.WALL_T, ly, 0.0)
                    if not fl.clear_of(poly, self.poses(), statics=False, boxes=list(self.layout.values()), robot_m=0.12, box_m=0.0):
                        continue
                    if self.spawn_box("f5_wall", wx, cy, 0.0, fl.WALL_T, ly):
                        f.update(target=r, objects=["f5_wall"], detail={"robot": [round(x, 3), round(y, 3)], "aisle": aisle, "wall_x": wx, "wall": [wx, round(cy, 3)]})
                        return True
        return False

    def try_F6(self, f):
        # 마당 한가운데 (0.30, 0.45)를 0.12 m 안으로 지나는 로봇을 그 자리로 옮기고(F1처럼 순간 이동 + AMCL),
        # 목표 쪽 동서 방향을 보게 한 뒤 앞 0.25 m · 뒤 0.20 m에 상자를 놓는다. 마당을 지나는 길은 남북으로 비스듬해
        # 그대로 앞뒤에 놓으면 상자가 고정 경로(주차 칸 · 출고 도크 길)에 걸린다(README 2.1)
        sx, sy = F6_SPOT
        for r in self.carriers:
            p = self.pose(r)
            pts = self.fresh_path(r)
            if not p or not self.moving(r, 0.05) or not pts:
                continue
            x, y, _ = p
            if math.hypot(x - sx, y - sy) > 0.12:
                continue
            gx = pts[-1][0]
            yaw = 0.0 if gx >= sx else math.pi
            boxes = []
            for name, fwd in (("f6_front", 0.25), ("f6_back", -0.20)):
                cx, cy = fl.ahead(sx, sy, yaw, fwd)
                boxes.append((name, cx, cy, fl.rect_at(cx, cy, fl.BOX[0], fl.BOX[1], yaw + math.pi / 2)))
            others = {o: q for o, q in self.poses().items() if o != r}
            if not fl.clear_of(fl.body_at(sx, sy, yaw), others, robot_m=0.15, skip=(r,)):
                continue
            if not all(fl.clear_of(poly, others, boxes=list(self.layout.values()), robot_m=0.15, static_m=0.0) for *_, poly in boxes):
                continue
            self.freeze(r)
            if not self.teleport(r, sx, sy, yaw):
                self.freeze("")
                self.log({"what": "teleport_failed", "robot": r})
                continue
            f["thaw_at"] = self.now() + THAW_S
            for _ in range(3):
                self.initialpose(r, sx, sy, yaw)
                time.sleep(0.05)
            done = [n for n, cx, cy, _ in boxes if self.spawn_box(n, cx, cy, yaw + math.pi / 2, fl.BOX[0], fl.BOX[1])]
            f.update(target=r, objects=done, dest=(sx, sy, yaw), detail={"from": [round(x, 3), round(y, 3)], "to": [sx, sy, round(yaw, 3)], "goal_x": round(gx, 3),
                                                                        "boxes": {n: [round(cx, 3), round(cy, 3)] for n, cx, cy, _ in boxes if n in done}})
            f["reinit"] = [self.now() + 0.5, self.now() + 1.0]
            if len(done) < 2:
                self.log({"what": "partial", "placed": done})
            return True
        return False

    def try_F7(self, f):
        fallback = f["idle"] >= 60.0
        for lead in self.carriers:
            p = self.pose(lead)
            if not p or not self.moving(lead, 0.05):
                continue
            x, y, _ = p
            if fl.aisle_of(x, y) is None or not 0.75 <= x <= 1.50:
                continue
            behind = [o for o in self.robots if o != lead and self.pose(o)
                      and math.hypot(self.pose(o)[0] - x, self.pose(o)[1] - y) <= 2.0
                      and fl.path_passes(self.fresh_path(o), x, y, 0.18)]
            if not behind and not fallback:
                continue
            self.freeze(lead)
            f.update(frozen=lead, target=None, candidates=behind, undo=("unfreeze",),
                     detail={"lead": [round(x, 3), round(y, 3)], "mode": "follower" if behind else "fallback"})
            return True
        return False

    def try_PP(self, f):
        for r in self.carriers:
            p = self.pose(r)
            pts = self.fresh_path(r)
            if not p or not self.moving(r, 0.05) or not pts:
                continue
            x, y, yaw = p
            band = fl.band_of(y)
            if band is None or not fl.path_crosses(pts, fl.GAP_CX, band):  # 통로(또는 길목)에서 틈 앞을 지나갈 로봇
                continue
            toward = (fl.GAP_CX - x) * (1 if math.cos(yaw) >= 0 else -1)
            if not 0.25 <= toward <= 0.45:  # 사람이 0.6 m/s로 1 s 안에 건너므로 로봇이 틈 바로 앞일 때
                continue
            y0, y1 = (0.06, 0.70) if band == "middle" else (0.70, 0.06)
            seg = [(fl.GAP_CX, y0), (fl.GAP_CX, y1)]
            if not fl.clear_of(seg + [(fl.GAP_CX + 0.001, y1)], self.poses(), statics=False, robot_m=0.15):
                continue
            if self.spawn_person("pp", fl.GAP_CX, y0):
                f.update(target=r, objects=["pp"], walk={"name": "pp", "to": (fl.GAP_CX, y1), "from_t": self.now(), "remove_at_end": True},
                         detail={"robot": [round(x, 3), round(y, 3)], "aisle": band, "from": [fl.GAP_CX, y0], "to": [fl.GAP_CX, y1]})
                return True
        return False

    def try_PS(self, f):
        for r in self.carriers:
            p = self.pose(r)
            pts = self.fresh_path(r)
            if not p or not self.moving(r, 0.05) or not pts:
                continue
            x, y, yaw = p
            got = fl.path_ahead(pts, x, y, 0.70)
            if got is None:
                continue
            (px, py), head = got
            if fl.aisle_of(px, py) is None or not 0.72 <= px <= 1.52:
                continue
            poly = fl.circle_poly(px, py)
            if not fl.clear_of(poly, self.poses(), statics=True, boxes=list(self.layout.values()), robot_m=0.25, static_m=0.01, box_m=0.15):
                continue
            if self.spawn_person("ps", px, py):
                end_x = 1.62 if math.cos(head) >= 0 else 0.66
                f.update(target=r, objects=["ps"], walk={"name": "ps", "to": (end_x, py), "from_t": self.now() + fl.STAND_S, "remove_at_end": True},
                         detail={"robot": [round(x, 3), round(y, 3)], "person": [round(px, 3), round(py, 3)], "leave_to": [end_x, round(py, 3)]})
                return True
        return False

    # ---- 사람 걸음 ----
    def walk(self, f):
        w = f.get("walk")
        if not w or w.get("done") or w["name"] not in self.objects or self.now() < w["from_t"]:
            return
        x, y = self.objects[w["name"]]["xy"]
        tx, ty = w["to"]
        left = math.hypot(tx - x, ty - y)
        if left < 0.005:
            w["done"] = True
            if w.get("remove_at_end"):
                self.remove(w["name"])
            self.log({"what": "person_left", "name": w["name"]})
            return
        step = min(left, fl.PERSON_V * TICK_S)
        nx, ny = x + (tx - x) / left * step, y + (ty - y) / left * step
        # 사람은 로봇 몸에 3 cm 넘게 다가가지 않는다(넣는 쪽이 만든 접촉을 막음). 그때는 그 자리에 선다
        if not fl.clear_of(fl.circle_poly(nx, ny), self.poses(), statics=False, robot_m=0.03):
            if not w.get("held"):
                w["held"] = True
                self.log({"what": "person_held", "name": w["name"]})
            return
        self.move_person(w["name"], nx, ny)

    # ---- 차례 ----
    def _tick(self):
        now = self.now()
        if now <= 0.0:
            return
        if self.t_start is None:
            self.t_start = now
            self.wait_until = now + 5.0
        f = self.cur
        tick_prev, self.last_tick = self.last_tick, now
        if f is None:
            if now < self.wait_until:
                return
            if not self.pool_started:  # 처음 한 번: 마지막 고장(LAST)을 뺀 모두를 건다
                self.pool_started = True
                keep = [k for k in self.queue if k in LAST]
                self.pool = [self.arm(k, now) for k in self.queue if k not in LAST]
                self.queue = keep
            if self.pool and self.queue and now - self.t_start >= LAST_AT:  # 마지막 고장에 로봇 움직임을 남긴다
                for g in self.pool:
                    self.log({"what": "not_injected", "target": None, "fault": g["id"], "why": "last fault time"})
                    self.log({"what": "cleared", "outcome": "not_injected", "fault": g["id"]})
                self.pool = []
            if not self.pool and self.queue:  # 마지막 고장(F5)은 앞 고장이 다 끝난 뒤에만 건다
                self.pool = [self.arm(self.queue.pop(0), now)]
            if not self.pool:
                if not getattr(self, "_ended", False):
                    self._ended = True
                    self.log({"what": "schedule_done"})
                return
            dt = now - (tick_prev or now)
            for g in list(self.pool):  # 걸린 고장 모두를 차례로 보고 먼저 조건이 온 것을 넣는다
                g["idle"] += dt
                if g["idle"] > fl.ARM_S:
                    self.pool.remove(g)
                    self.log({"what": "not_injected", "target": None, "fault": g["id"]})
                    self.log({"what": "cleared", "outcome": "not_injected", "fault": g["id"]})
                    continue
                if getattr(self, f"try_{g['kind']}")(g):
                    self.pool.remove(g)
                    g.update(phase="injected", injected_at=now)
                    self.cur = g
                    self.log({"what": "injected", "target": g.get("target"), "frozen": g.get("frozen"), "objects": g.get("objects"), "detail": g.get("detail")})
                    break
            return
        self.walk(f)
        if f.get("thaw_at") is not None and now >= f["thaw_at"]:
            f["thaw_at"] = None
            self.freeze("")
        for t in list(f.get("reinit", [])):  # F1: 옮긴 자리를 AMCL에 몇 번 더 알린다
            if now >= t and f.get("target") and f["phase"] != "cleared":
                f["reinit"].remove(t)
                self.initialpose(f["target"], *f["dest"])
        if f["phase"] == "armed":
            if now - f["armed_at"] > fl.ARM_S:
                self.finish(f, "not_injected")
                return
            if getattr(self, f"try_{f['kind']}")(f):
                f.update(phase="injected", injected_at=now)
                self.log({"what": "injected", "target": f.get("target"), "frozen": f.get("frozen"), "objects": f.get("objects"), "detail": f.get("detail")})
            return
        if f["phase"] == "injected":
            hit = None
            if f["kind"] == "F7":  # 막힌 쪽은 멈춘 로봇 0.9 m 안에서 처음 선 다른 로봇
                lead = self.pose(f["frozen"])
                for o in [r for r in self.robots if r != f["frozen"]]:
                    # 뒤 로봇은 넣을 때 고른 로봇이거나, 지금 길이 멈춘 로봇 자리 0.18 m 안을 지나는 로봇(할 일 없이 선 로봇은 아님)
                    if o not in (f.get("candidates") or []) and not fl.path_passes(self.fresh_path(o, 30.0), lead[0], lead[1], 0.18):
                        continue
                    hit = fl.stuck_now(self.track[o], f["injected_at"], near=(lead[0], lead[1], 0.9))
                    if hit:
                        f["target"] = o
                        break
            else:
                hit = fl.stuck_now(self.track[f["target"]], f["injected_at"], near=fl.near_of(f["kind"], f.get("detail")))
            if hit and self.state.get(f["target"]) == "IDLE":  # 할 일이 없어 선 것은 막힘이 아니다
                hit = None
            if hit:
                f.update(phase="stuck", stuck_at=hit[0], stuck_xy=hit[1])
                self.log({"what": "stuck", "target": f["target"], "at": round(hit[0], 3), "xy": [round(v, 3) for v in hit[1]],
                          "state": self.state[f["target"]]})
            elif now - f["injected_at"] > fl.no_effect_s(f["kind"]):
                self.finish(f, "no_effect")
            return
        if f["phase"] == "stuck":
            r = f["target"]
            got = fl.solved_at(self.track[r], self.goals[r], f["stuck_at"], f["stuck_xy"], now)
            if got is not None:
                f.update(phase="solved", solved_at=got)
                self.log({"what": "solved", "target": r, "at": round(got, 3), "took_s": round(got - f["stuck_at"], 3)})
            elif now - f["stuck_at"] > fl.LIMIT_S:
                self.finish(f, "fail")
            return
        if f["phase"] == "solved" and now - f["solved_at"] >= fl.CLEAR_AFTER_SOLVED_S:
            self.finish(f, "solved_done")

    def arm(self, kind, now):
        g = {"id": f"{self.kind}-{kind}", "kind": kind, "phase": "armed", "armed_at": now, "idle": 0.0}
        self.log({"what": "armed", "name": NAMES[kind], "fault": g["id"]})
        return g

    def finish(self, f, how):
        if how != "solved_done":
            self.log({"what": how, "target": f.get("target")})
        self.clear(f, how)
        self.log({"what": "cleared", "outcome": {"solved_done": "solved"}.get(how, how)})
        self.cur, self.wait_until = None, self.now() + fl.SETTLE_S
        if f["kind"] == "F5":  # 통로 완전히 막힘은 판의 마지막
            self.queue, self.pool = [], []

    def clear(self, f, how=""):
        if f.get("thaw_at") is not None:
            f["thaw_at"] = None
            self.freeze("")
        for name in f.get("objects") or []:
            self.remove(name)
        undo = f.get("undo")
        if not undo or f["phase"] == "armed":
            return
        r = f.get("target")
        if undo[0] == "unfreeze":
            for _ in range(3):
                self.freeze("")
        elif undo[0] == "pose" and r:  # F4: 참 자세를 다시 알린다
            x, y, yaw = self.pose(r)
            self.initialpose(r, x, y, yaw)
        elif undo[0] == "teleport" and r and how == "fail":  # 못 푼 로봇만 옮기기 전 자리로 되돌린다
            x, y, yaw = undo[1:]
            body = fl.body_at(x, y, yaw)
            if fl.clear_of(body, self.poses(), boxes=list(self.layout.values()), robot_m=0.08, static_m=0.01, skip=(r,)) and self.teleport(r, x, y, yaw):
                for _ in range(3):
                    self.initialpose(r, x, y, yaw)
                    time.sleep(0.05)
                self.log({"what": "teleport_back", "robot": r, "to": [round(x, 3), round(y, 3)]})
            else:
                self.log({"what": "teleport_back_skipped", "robot": r})

    def close(self):
        if self.cur is not None and self.cur["phase"] != "armed":
            self.log({"what": "run_ended_during_fault", "phase": self.cur["phase"]})
            self.clear(self.cur, "fail" if self.cur["phase"] == "stuck" else "")
        self.freeze("")
        for fh in (self.f_faults, self.f_truth, self.f_obj, self.f_ev, self.f_goal):
            fh.flush()
        self.gz.close()


def _center(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("kind", choices=sorted(SCHEDULE))
    ap.add_argument("--robots", nargs="+", default=["pode1", "pode2", "pode3"])
    ap.add_argument("--cleaner", default="pode3")
    args = ap.parse_args()
    rclpy.init()
    node = Injector(Path(args.out), args.kind, args.robots, args.cleaner)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
