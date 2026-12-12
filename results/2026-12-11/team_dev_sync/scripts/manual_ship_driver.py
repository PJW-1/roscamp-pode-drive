"""G5 수동 출고 헤드리스 판의 운영자 역할. 팀 코드는 바꾸지 않고, 가짜 시나리오 옆에서 /fleet 서비스를 부른다.

경우(--case):
  take_full  시나리오가 arm_ship swap_fail=TAKE_FULL을 걸어 둔다. 처음 SWAP_FAILED가 난 Pode에
             --delay 뒤 /fleet/manual_ship. 받으면 swap_fail을 지운다(운영자가 팔을 고친 것으로 본다).
  put_empty  시나리오가 swap_fail=PUT_EMPTY. 처리는 take_full과 같다.
  lock       강제 고장 없음. 처음 ORDER_BOUND가 난 Pode가 담는 동안 /fleet/set_lock으로 arm_ship 락을 푼다.
             그 Pode의 첫 SWAP_RETRY나 출고 도킹(DOCKED at OUTBOUND) + --delay 가운데 먼저 오는 때에
             /fleet/manual_ship. 락은 다시 잠그지 않는다(주문은 하나).
부른 것과 답, 받은 사건은 --log(jsonl)에 벽시계 시각과 함께 적는다. 사건의 시뮬 시각은 events.csv에 있다.
"""
import argparse
import json
import sys
import threading
import time
import uuid

import rclpy
from ament_index_python.packages import get_package_share_directory
from fleet_core.common.contract import load_contract, to_ros_qos
from fleet_interfaces.msg import FleetEvent
from fleet_interfaces.srv import ForceInput, RobotCommand, SetLock
from rclpy.node import Node

SHIP_ARM = "arm_ship"


class Driver(Node):
    def __init__(self, case: str, delay_s: float, log_path: str):
        super().__init__("g5_manual_ship_driver")
        c = load_contract(get_package_share_directory("fleet_interfaces") + "/contract.yaml")
        self.case, self.delay_s = case, delay_s
        self._log = open(log_path, "a", encoding="utf-8")
        self._lock = threading.Lock()
        self.target = ""  # 수동 출고할 Pode
        self.shipped_called = False
        self.unlock_called = False
        self._ship = self.create_client(RobotCommand, c.name("manual_ship"))
        self._force = self.create_client(ForceInput, c.name("force_input"))
        self._set_lock = self.create_client(SetLock, c.name("set_lock"))
        self.create_subscription(FleetEvent, c.name("events"), self._on_event,
                                 to_ros_qos(c.qos("events")))
        self.write("start", case=case, delay_s=delay_s)

    def write(self, what: str, **kw) -> None:
        row = {"wall": round(time.time(), 3), "what": what, **kw}
        with self._lock:
            self._log.write(json.dumps(row, ensure_ascii=False) + "\n")
            self._log.flush()
        self.get_logger().info(f"{what} {kw}")

    def _on_event(self, msg: FleetEvent) -> None:
        if msg.code in ("SWAP_RETRY", "SWAP_FAILED", "DOCKED", "ORDER_BOUND", "MANUAL_SHIP_DONE",
                        "ARM_ERROR", "ORDER_HELD", "ORDER_SHIPPED"):
            self.write("event", level=msg.level, source=msg.source, code=msg.code,
                       detail=msg.detail)
        if self.case in ("take_full", "put_empty"):
            if msg.code == "SWAP_FAILED" and not self.target:
                self.target = msg.source
                self._later(self._call_manual_ship)
            return
        # lock
        if msg.code == "ORDER_BOUND" and not self.unlock_called:
            self.unlock_called = True
            self.target = msg.source
            self._call_unlock()
            return
        if msg.source != self.target or self.shipped_called or not self.target:
            return
        if msg.code == "SWAP_RETRY":
            self._call_manual_ship()
        elif msg.code == "DOCKED" and msg.detail.startswith("at OUTBOUND"):
            self._later(self._call_manual_ship)

    def _later(self, fn) -> None:
        timer = threading.Timer(self.delay_s, fn)
        timer.daemon = True
        timer.start()

    def _call_manual_ship(self) -> None:
        with self._lock:
            if self.shipped_called:
                return
            self.shipped_called = True
        rid = str(uuid.uuid4())
        self.write("call_manual_ship", robot=self.target, request_id=rid)
        fut = self._ship.call_async(RobotCommand.Request(request_id=rid, robot_id=self.target))
        fut.add_done_callback(self._on_ship_answer)

    def _on_ship_answer(self, fut) -> None:
        r = fut.result()
        self.write("manual_ship_answer", accepted=r.accepted, reason=r.reason, detail=r.detail)
        if r.accepted and self.case in ("take_full", "put_empty"):
            rid = str(uuid.uuid4())
            self.write("call_force_clear", robot=SHIP_ARM, key="swap_fail", request_id=rid)
            f2 = self._force.call_async(ForceInput.Request(
                request_id=rid, robot_id=SHIP_ARM, kind=ForceInput.Request.KIND_CLEAR,
                key="swap_fail", value=""))
            f2.add_done_callback(lambda f: self.write(
                "force_clear_answer", accepted=f.result().accepted, reason=f.result().reason,
                detail=f.result().detail))

    def _call_unlock(self) -> None:
        rid = str(uuid.uuid4())
        self.write("call_set_lock", robot=SHIP_ARM, locked=False, request_id=rid)
        fut = self._set_lock.call_async(SetLock.Request(
            request_id=rid, robot_id=SHIP_ARM, locked=False, confirm_drop=False))
        fut.add_done_callback(lambda f: self.write(
            "set_lock_answer", accepted=f.result().accepted, reason=f.result().reason,
            detail=f.result().detail))


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--case", choices=("take_full", "put_empty", "lock"), required=True)
    p.add_argument("--delay", type=float, default=1.0, help="벽시계 초")
    p.add_argument("--log", required=True)
    a = p.parse_args()
    rclpy.init()
    node = Driver(a.case, a.delay, a.log)
    for client in (node._ship, node._force, node._set_lock):
        if not client.wait_for_service(timeout_sec=60.0):
            node.write("service_missing", name=client.srv_name)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:  # 끝낼 때 SIGTERM이 콜백 중에 떨어질 수 있다
        if rclpy.ok():
            raise
    node.write("stop")
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
