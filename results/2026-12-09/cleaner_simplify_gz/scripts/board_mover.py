#!/usr/bin/env python3
"""상자 판 하나의 상자 놓기와 판 끝. python3 board_mover.py --run box_1 --out <판 폴더> [--dry-run]

G9 results/2026-12-06/cleaner_static_v3_gz/scripts/board_mover.py에서 상자 장면 하나만 남겼다(치우기 · 원기둥 · 운반 판 뺌).
시간은 모두 시뮬 시간이다.
- 첫 CLEAN_LAP_START 뒤, 청소 로봇 중심이 놓을 점에서 0.35 m 밖이면 놓는다.
  1 s 안에 참 위치를 받지 못했으면 가깝다고 보고 놓지 않는다.
- 판 끝: pode3의 CLEAN_LAPS_END를 받고 3 s 뒤, 또는 시뮬 900 s.
기록(board_mover.jsonl): place는 요청과 응답, model은 Gazebo가 알린 모델의 실제 자세(tm은 Gazebo 시각),
event는 받은 관제 사건, end는 끝낸 까닭이다.
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenes  # noqa: E402

WORLD = "arena"
HZ = 20.0
GZ_PY = ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
         "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python")


def plan(run: str) -> list[str]:
    cell = scenes.box_run(run)
    b = scenes.box_for(cell)
    params = ", ".join(f"{k} {v}" for k, v in scenes.cell_params("box", cell).items())
    if cell in scenes.NO_BOX_CELLS:
        return [f"run {run}: cell {cell} ({params}; launch {' '.join(scenes.CELL_LAUNCH.get(cell, ()))})",
                "no box in this cell",
                f"end {scenes.END_AFTER_S:.0f} s after {scenes.CLEANER} CLEAN_LAPS_END,"
                f" or at sim {scenes.LIMIT_S:.0f} s"]
    return [f"run {run}: cell {cell} ({params})",
            f"place {b.name} (box {2 * b.half} x {2 * b.hy} x {b.height} m) at {b.xy} after the first"
            f" {b.trigger} when {scenes.CLEANER} is {scenes.SPAWN_CLEAR} m away, never removed",
            f"end {scenes.END_AFTER_S:.0f} s after {scenes.CLEANER} CLEAN_LAPS_END, or at sim {scenes.LIMIT_S:.0f} s"]


def is_trigger(code: str, source: str, detail: str, trigger: str) -> bool:
    """상자를 놓을 신호: trigger 사건. trigger가 바퀴 시작이면 그 바로 뒤 청소 로봇의 첫 나가기 다리도 받는다
    (구독이 맞기 전에 바퀴 시작 사건이 지나간 판이 있었다, 12-09 boxr_2 첫 시도)."""
    if code == trigger:
        return True
    return (trigger == "CLEAN_LAP_START" and code == "CLEAN_SENT" and source == scenes.CLEANER
            and detail.startswith("out to "))


def sdf(b) -> str:
    geom = f"<box><size>{2 * b.half} {2 * b.hy} {b.height}</size></box>"
    return (f"<?xml version='1.0'?><sdf version='1.9'><model name='{b.name}'>"
            f"<static>true</static><link name='link'><pose>0 0 {b.height / 2} 0 0 0</pose>"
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

    place_box = scenes.box_run(run_name) not in scenes.NO_BOX_CELLS
    box = scenes.box_for(scenes.box_run(run_name))

    class Mover(Node):
        def __init__(self):
            super().__init__("board_mover", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.gz = GzNode()
            self.log = open(Path(out) / "board_mover.jsonl", "w", encoding="utf-8")
            # wait_event -> wait_spawn -> placed
            self.state = "wait_event"
            self.cleaner = None
            self.model = None
            self.model_logged = None
            self.laps_end_t = None
            self.end = None
            self.wait_logged = False
            self.gz.subscribe(Pose_V, f"/world/{WORLD}/pose/info", self._on_gz_poses)
            self.create_subscription(FleetEvent, "/central/events", self._on_event,
                                     QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(Odometry, f"/{scenes.CLEANER}/sim/truth", self._on_truth,
                                     qos_profile_sensor_data)
            self.create_timer(1.0 / HZ, self._tick)
            self.rec(ev="start", run=run_name, plan=plan(run_name))

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rec(self, **kw):
            self.log.write(json.dumps({"t": round(self.now(), 3), **kw}, ensure_ascii=False) + "\n")
            self.log.flush()

        def _on_truth(self, m):
            self.cleaner = (m.pose.pose.position.x, m.pose.pose.position.y, self.now())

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
            if self.state == "wait_event" and is_trigger(m.code, m.source, m.detail, box.trigger) and place_box:
                self.state = "wait_spawn"
                self.rec(ev="trigger", code=m.code, detail=m.detail)

        def _dist(self):
            if self.cleaner is None or self.now() - self.cleaner[2] > 1.0:
                return 0.0
            return math.hypot(self.cleaner[0] - box.xy[0], self.cleaner[1] - box.xy[1])

        def _call(self, svc, req, rtype):
            ok, rep = self.gz.request(f"/world/{WORLD}/{svc}", req, rtype, Boolean, 5000)
            return bool(ok and rep.data)

        def _place(self):
            req = EntityFactory()
            req.sdf = sdf(box)
            req.pose.position.x, req.pose.position.y = box.xy
            ok = self._call("create", req, EntityFactory)
            self.rec(ev="place", name=box.name, ok=ok, x=box.xy[0], y=box.xy[1])
            self.state = "placed" if ok else "wait_spawn"

        def _remove(self):
            req = Entity()
            req.name, req.type = box.name, Entity.MODEL
            self.rec(ev="remove", name=box.name, ok=self._call("remove", req, Entity))

        def _tick(self):
            t = self.now()
            if self.state == "wait_spawn":
                d = self._dist()
                if d > scenes.SPAWN_CLEAR:
                    self._place()
                elif not self.wait_logged:
                    self.wait_logged = True
                    self.rec(ev="wait_spawn", min_dist=round(d, 3))
            got, was = self.model, self.model_logged
            if got is not None and (was is None or got[3] > was[3]):
                if was is None or got[3] - was[3] >= 1.0 or math.dist(got[:3], was[:3]) > 1e-4:
                    self.model_logged = got
                    self.rec(ev="model", tm=round(got[3], 3), x=round(got[0], 4),
                             y=round(got[1], 4), z=round(got[2], 4))
            if self.laps_end_t is not None and t - self.laps_end_t >= scenes.END_AFTER_S:
                self.end = "laps_end"
            elif t >= scenes.LIMIT_S:
                self.end = "limit"

    rclpy.init()
    node = Mover()
    try:
        while rclpy.ok() and node.end is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.rec(ev="end", why=node.end)
    except KeyboardInterrupt:
        node.rec(ev="end", why="interrupted")
    finally:
        # 다음 판에 남지 않게 판 끝에 치운다(판 끝 기록 뒤)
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
    ap.add_argument("--run", required=True, help="판 이름 <칸>_<번호>, 예: box_1")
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
