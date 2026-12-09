#!/usr/bin/env python3
"""G 칸 판 하나의 끝. python3 end_watch.py --run fleet8_g_1 --out <판 폴더> [--dry-run]

출처: a1207/g9b(681b6a04) results/2026-12-06/cleaner_yield_gz/scripts/end_watch.py를 고쳤다
(청소 로봇이 없는 장면 d2, 장면마다 다른 상한).
시간은 모두 시뮬 시간이다.
- fleet8: 청소 로봇의 CLEAN_LAPS_END와 ORDER_SHIPPED 8건을 모두 본 뒤 3 s(laps_end), 또는 시뮬 900 s(limit).
- d2: ORDER_SHIPPED 8건 뒤 3 s(shipped), 또는 시뮬 1800 s(limit).
기록(end_watch.jsonl): event는 받은 관제 사건, end는 끝낸 까닭이다.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenes  # noqa: E402

HZ = 10.0


def end_due(scene, laps_end_t, shipped_t, shipped, t):
    """판을 끝낼 까닭 또는 None. shipped_t는 scene.shipped째 출고 시각.
    청소 로봇이 있으면 바퀴 끝과 출고를 모두 채운 늦은 시각에서 END_AFTER_S 뒤 laps_end,
    없으면 출고를 채운 시각에서 END_AFTER_S 뒤 shipped. 그 전에 시뮬 limit_s면 limit."""
    if shipped >= scene.shipped and shipped_t is not None:
        if scene.cleaner:
            if laps_end_t is not None and t - max(laps_end_t, shipped_t) >= scenes.END_AFTER_S:
                return "laps_end"
        elif t - shipped_t >= scenes.END_AFTER_S:
            return "shipped"
    return "limit" if t >= scene.limit_s else None


def plan(run: str) -> list[str]:
    scene_name, cell, _ = scenes.parse_run(run)
    scene = scenes.SCENES[scene_name]
    need = f"{scene.cleaner} CLEAN_LAPS_END and " if scene.cleaner else ""
    return [f"run {run}: scene {scene_name} (scenario {scene.scenario}), cell {cell}",
            f"end {scenes.END_AFTER_S:.0f} s after {need}{scene.shipped} ORDER_SHIPPED,"
            f" or at sim {scene.limit_s:.0f} s"]


def run(run_name: str, out: str) -> None:
    import rclpy
    from fleet_interfaces.msg import FleetEvent
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    scene = scenes.SCENES[scenes.parse_run(run_name)[0]]

    class Watch(Node):
        def __init__(self):
            super().__init__("end_watch", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.log = open(Path(out) / "end_watch.jsonl", "w", encoding="utf-8")
            self.laps_end_t = None
            self.shipped = 0
            self.shipped_t = None
            self.end = None
            self.create_subscription(FleetEvent, "/central/events", self._on_event,
                                     QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
            self.create_timer(1.0 / HZ, self._tick)
            self.rec(ev="start", run=run_name, plan=plan(run_name))

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rec(self, **kw):
            self.log.write(json.dumps({"t": round(self.now(), 3), **kw}, ensure_ascii=False) + "\n")
            self.log.flush()

        def _on_event(self, m):
            self.rec(ev="event", code=m.code, source=m.source, detail=m.detail)
            if m.code == "ORDER_SHIPPED":
                self.shipped += 1
                if self.shipped == scene.shipped:
                    self.shipped_t = self.now()
            if (scene.cleaner and m.code == "CLEAN_LAPS_END" and m.source == scene.cleaner
                    and self.laps_end_t is None):
                self.laps_end_t = self.now()

        def _tick(self):
            self.end = end_due(scene, self.laps_end_t, self.shipped_t, self.shipped, self.now())

    rclpy.init()
    node = Watch()
    try:
        while rclpy.ok() and node.end is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.rec(ev="end", why=node.end, shipped=node.shipped)
    except KeyboardInterrupt:
        node.rec(ev="end", why="interrupted", shipped=node.shipped)
    finally:
        node.log.close()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="판 이름 <장면>_<칸>_<번호>, 예: fleet8_g_1")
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
