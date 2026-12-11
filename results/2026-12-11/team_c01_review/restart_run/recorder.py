"""Records fleet events, robot status and assignments as JSON lines for judge.py.

python3 recorder.py <out_dir>   (stop with SIGINT/SIGTERM)
Each line: {"t": wall seconds, ...}. Robots and assignments are written only when they change.
"""
import json
import signal
import sys
import time

import rclpy
from fleet_core.common.contract import to_ros_qos
from fleet_interfaces.msg import AssignmentArray, FleetEvent, RobotStatusArray
from rclpy.node import Node
from service_bridge.tools.common import load_default_contract


class Recorder(Node):
    def __init__(self, out_dir):
        super().__init__("restart_run_recorder")
        c = load_default_contract()
        self._files = {k: open(f"{out_dir}/{k}.jsonl", "a", encoding="utf-8")
                       for k in ("events", "robots", "assignments")}
        self._last = {}
        self.create_subscription(FleetEvent, c.name("events"), self._event, to_ros_qos(c.qos("events")))
        self.create_subscription(RobotStatusArray, c.name("robots"), self._robots,
                                 to_ros_qos(c.qos("robots")))
        self.create_subscription(AssignmentArray, c.name("assignments"), self._assign,
                                 to_ros_qos(c.qos("assignments")))

    def _write(self, kind, row):
        row = {"t": round(time.time(), 3), **row}
        self._files[kind].write(json.dumps(row, ensure_ascii=False) + "\n")
        self._files[kind].flush()

    def _event(self, m):
        self._write("events", {"level": m.level, "source": m.source, "code": m.code, "detail": m.detail})

    def _robots(self, m):
        rows = [{"robot": r.robot_id, "fsm": r.fsm_state, "order": r.order_id, "fault": r.fault,
                 "reason": r.fault_reason, "wait_zone": r.wait_zone, "wait_robots": list(r.wait_robots),
                 "x": round(r.x, 2), "y": round(r.y, 2)} for r in m.robots]
        key = json.dumps([{k: v for k, v in r.items() if k not in ("x", "y")} for r in rows])
        if self._last.get("robots") != key:
            self._last["robots"] = key
            self._write("robots", {"robots": rows})

    def _assign(self, m):
        rows = [{"robot": a.robot_id, "order": a.order_id, "station": a.station_id,
                 "task": a.task_type} for a in m.assignments]
        key = json.dumps(rows)
        if self._last.get("assignments") != key:
            self._last["assignments"] = key
            self._write("assignments", {"assignments": rows})


def main():
    rclpy.init()
    node = Recorder(sys.argv[1])
    signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    try:
        rclpy.spin(node)
    except Exception:  # noqa: BLE001 - shutdown by signal
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
