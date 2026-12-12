#!/usr/bin/env python3
"""좁은 곳 판 하나의 끝. python3 end_watch.py --run fleet8_keep_1 --out <판 폴더> [--dry-run]

G9b results/2026-12-06/cleaner_yield_gz/scripts/end_watch.py 그대로(scenes만 이 폴더의 것). 시간은 시뮬 시간이다.
- 판 끝: pode3의 CLEAN_LAPS_END와 장면의 ORDER_SHIPPED 수(fleet8: 8, p3park: 0)를 모두 채운 뒤 3 s,
  또는 시뮬 900 s(end_due).
기록(end_watch.jsonl): event는 받은 관제 사건, end는 끝낸 까닭이다.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenes  # noqa: E402

HZ = 10.0


def end_due(laps_end_t, shipped_t, need, shipped, t):
    """판을 끝낼 까닭 또는 None. 바퀴 끝과 출고 need건을 모두 채운 늦은 시각에서 END_AFTER_S 뒤면 laps_end,
    그 전에 시뮬 LIMIT_S면 limit. shipped_t는 need째 출고 시각(need 0이면 None)."""
    if laps_end_t is not None and shipped >= need:
        done_t = max(laps_end_t, shipped_t if need and shipped_t is not None else laps_end_t)
        if t - done_t >= scenes.END_AFTER_S:
            return "laps_end"
    return "limit" if t >= scenes.LIMIT_S else None


def plan(run: str) -> list[str]:
    scene_name, cell, _ = scenes.parse_run(run)
    scene = scenes.SCENES[scene_name]
    params = ", ".join(f"{k} {v}" for k, v in scenes.cell_params("narrow", cell).items())
    need = f" and {scene.shipped} ORDER_SHIPPED" if scene.shipped else ""
    return [f"run {run}: scene {scene_name} (scenario {scene.scenario}), cell {cell} ({params})",
            f"end {scenes.END_AFTER_S:.0f} s after {scenes.CLEANER} CLEAN_LAPS_END{need},"
            f" or at sim {scenes.LIMIT_S:.0f} s"]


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
            if m.code == "CLEAN_LAPS_END" and m.source == scenes.CLEANER and self.laps_end_t is None:
                self.laps_end_t = self.now()

        def _tick(self):
            self.end = end_due(self.laps_end_t, self.shipped_t, scene.shipped, self.shipped, self.now())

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
    ap.add_argument("--run", required=True, help="판 이름 <장면>_<칸>_<번호>, 예: fleet8_keep_1")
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
