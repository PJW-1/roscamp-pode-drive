#!/usr/bin/env python3
# [final_h4 사본] 창 1 feat/clean-avoid-only-1213 ae4fdb0a1의 results/2026-12-13/clean_avoid/ca_mover.py에 --hold 하나만 더했다
"""clean_avoid 판 하나의 물체 놓기와 판 끝. python3 ca_mover.py --run s1_1 --out <판 폴더> [--dry-run]

12-11 lap/cart_mover.py(board_mover.py의 sdf · is_trigger · Gazebo 경로를 씀)를 장면 물체 여럿으로 넓혔다. 시간은 모두 시뮬 시간.
- 첫 CLEAN_LAP_START(또는 바로 뒤 청소 로봇의 첫 "out to" 다리) 뒤, 청소 로봇 중심이 물체 중심에서 SPAWN_CLEAR 밖이면 그 물체를
  놓는다(참 자세를 1 s 안에 받지 못했으면 놓지 않음). 판 동안 치우지 않는다(판 끝 기록 뒤에만 치움).
- 판 끝: pode3 CLEAN_LAPS_END 3 s 뒤(laps_end), 또는 시뮬 900 s(limit).
기록(ca_mover.jsonl): start · trigger · wait_spawn · place(name, ok) · model(name, Gazebo 자세) · event · end(why) · remove.
"""
import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAP = HERE.parents[1] / "2026-12-11" / "narrow_gap_costmap" / "scripts" / "lap"
sys.path[:0] = [str(HERE), str(LAP)]
import board_mover as bm  # noqa: E402 - sdf, is_trigger, WORLD, GZ_PY(12-11 lap 도구 그대로)
import ca_scenes as cs  # noqa: E402

HZ = 20.0
HOLD = False  # final_h4: main()의 --hold가 켠다


def plan(run: str) -> list[str]:
    scene, _ = cs.parse_run(run)
    sc = cs.SCENES[scene]
    out = [f"run {run}: scene {scene} ({sc.note}), scenario {cs.SCENARIO}, params {cs.PARAMS}"]
    for o in sc.objects:
        out.append(f"place {o.name} ({2 * o.half:.2f} x {2 * o.half_y:.2f} x {o.height} m) at {o.xy} on line {o.line}"
                   f" after the first {cs.TRIGGER} when {cs.CLEANER} is {cs.SPAWN_CLEAR} m away, never removed")
    out.append(f"end {cs.END_AFTER_S:.0f} s after {cs.CLEANER} CLEAN_LAPS_END, or at sim {cs.LIMIT_S:.0f} s")
    return out


def end_due(laps_end_t, t):
    if laps_end_t is not None and t - laps_end_t >= cs.END_AFTER_S:
        return "laps_end"
    return "limit" if t >= cs.LIMIT_S else None


def clear_to_place(obj, pose, now) -> bool:
    """pose: (x, y, 받은 시각) 또는 None."""
    if pose is None or now - pose[2] > 1.0:
        return False
    return math.hypot(pose[0] - obj.xy[0], pose[1] - obj.xy[1]) > cs.SPAWN_CLEAR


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

    sc = cs.SCENES[cs.parse_run(run_name)[0]]
    names = {o.name for o in sc.objects}

    class Mover(Node):
        def __init__(self):
            super().__init__("ca_mover", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.gz = GzNode()
            self.log = open(Path(out) / "ca_mover.jsonl", "w", encoding="utf-8")
            self.triggered = False
            self.placed = set()
            self.pose = None
            self.model, self.model_logged = {}, {}
            self.laps_end_t = None
            self.end = None
            self.wait_logged = False
            self.gz.subscribe(Pose_V, f"/world/{bm.WORLD}/pose/info", self._on_gz_poses)
            self.create_subscription(FleetEvent, "/central/events", self._on_event,
                                     QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(Odometry, f"/{cs.CLEANER}/sim/truth", self._on_truth, qos_profile_sensor_data)
            self.create_timer(1.0 / HZ, self._tick)
            self.rec(ev="start", run=run_name, plan=plan(run_name))

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rec(self, **kw):
            self.log.write(json.dumps({"t": round(self.now(), 3), **kw}, ensure_ascii=False) + "\n")
            self.log.flush()

        def _on_truth(self, m):
            self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, self.now())

        def _on_gz_poses(self, m):
            tm = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
            for p in m.pose:
                if p.name in names:
                    self.model[p.name] = (p.position.x, p.position.y, p.position.z, tm)

        def _on_event(self, m):
            self.rec(ev="event", code=m.code, source=m.source, detail=m.detail)
            if m.code == "CLEAN_LAPS_END" and m.source == cs.CLEANER and self.laps_end_t is None:
                self.laps_end_t = self.now()
            if not self.triggered and bm.is_trigger(m.code, m.source, m.detail, cs.TRIGGER):
                self.triggered = True
                self.rec(ev="trigger", code=m.code, detail=m.detail)

        def _call(self, svc, req, rtype):
            ok, rep = self.gz.request(f"/world/{bm.WORLD}/{svc}", req, rtype, Boolean, 5000)
            return bool(ok and rep.data)

        def _place(self, o):
            req = EntityFactory()
            req.sdf = bm.sdf(o)
            req.pose.position.x, req.pose.position.y = o.xy
            ok = self._call("create", req, EntityFactory)
            self.rec(ev="place", name=o.name, ok=ok, x=o.xy[0], y=o.xy[1])
            if ok:
                self.placed.add(o.name)

        def _remove(self, name):
            req = Entity()
            req.name, req.type = name, Entity.MODEL
            self.rec(ev="remove", name=name, ok=self._call("remove", req, Entity))

        def _tick(self):
            t = self.now()
            if self.triggered:
                for o in sc.objects:
                    if o.name in self.placed:
                        continue
                    if clear_to_place(o, self.pose, t):
                        self._place(o)
                    elif not self.wait_logged:
                        self.wait_logged = True
                        self.rec(ev="wait_spawn", name=o.name, pose=None if self.pose is None else
                                 [round(v, 3) for v in self.pose[:2]])
            for name, got in self.model.items():
                was = self.model_logged.get(name)
                if was is None or (got[3] > was[3] and (got[3] - was[3] >= 1.0 or math.dist(got[:3], was[:3]) > 1e-4)):
                    self.model_logged[name] = got
                    self.rec(ev="model", name=name, tm=round(got[3], 3), x=round(got[0], 4), y=round(got[1], 4),
                             z=round(got[2], 4))
            # final_h4(창 2): --hold면 판 끝(실행기가 끈다)까지 물체를 두고 스스로 끝내지 않는다
            self.end = None if HOLD else end_due(self.laps_end_t, t)

    rclpy.init()
    node = Mover()
    try:
        while rclpy.ok() and node.end is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.rec(ev="end", why=node.end)
    except KeyboardInterrupt:
        node.rec(ev="end", why="interrupted")
    finally:
        for name in sorted(node.placed):  # 다음 판에 남지 않게 판 끝 기록 뒤에 치운다
            try:
                node._remove(name)
            except Exception:
                pass
        node.log.close()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="판 이름 <장면>_<번호>, 예: s1_1")
    ap.add_argument("--out", default=".")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--hold", action="store_true",
                    help="H4 판(final_h4): CLEAN_LAPS_END · 시뮬 900 s에 끝내지 않고 실행기가 끌 때까지 물체를 둔다")
    a = ap.parse_args()
    global HOLD
    HOLD = a.hold
    if a.dry_run:
        for i, s in enumerate(plan(a.run), 1):
            print(f"{i}. {s}")
        return
    run(a.run, a.out)


if __name__ == "__main__":
    main()
