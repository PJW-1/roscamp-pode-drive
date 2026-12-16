# ---- 시험용 StandBox 액션 서버. 가짜 로봇에만 붙는다 ----
# 실제 서버는 Phony 노드에 있다(팔 제어권 · 모드 · 락 · 비상정지 · 상태 보고는 그쪽 몫).
# Phony 노드와 같이 켜지 않는다. 이름은 contract.yaml에서 읽는다(IR-01).
import threading
from collections import OrderedDict
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.action import StandBox
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from arm_stand_box import client
from arm_stand_box.settings import DEFAULT_CONFIG, load_config

ARM = "arm_ship"
REMEMBERED = 32                   # 같은 request_id에 돌려줄 최근 결과 수(IR-21)


def action_name():
    path = Path(get_package_share_directory("fleet_interfaces")) / "contract.yaml"
    contract = yaml.safe_load(path.read_text(encoding="utf-8"))
    entry = next(a for a in contract["actions"] if a["key"] == "stand_box")
    return entry["name"].format(arm=ARM)


class StandBoxDevNode(Node):
    def __init__(self):
        super().__init__("stand_box_dev")
        python = self.declare_parameter("worker_python", "~/venv/stand_box/bin/python").value
        config = self.declare_parameter("config_file", str(DEFAULT_CONFIG)).value
        self.timeout_s = float(self.declare_parameter("timeout_s", 120.0).value)
        if load_config(config).robot.allow_real:
            raise ValueError("stand_box_dev is for the fake robot only: set robot.allow_real=false")
        self.command = client.worker_command(python, config)
        self.lock = threading.Lock()
        self.busy = False
        self.closing = False
        self.done = OrderedDict()
        self.server = ActionServer(
            self, StandBox, action_name(), execute_callback=self.execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def execute(self, handle):
        request_id = handle.request.request_id
        with self.lock:
            known = self.done.get(request_id) if request_id else None
            busy, self.busy = self.busy, self.busy or known is None
        if known is not None:
            return self.finish(handle, *known)
        if busy:
            return self.finish(handle, False, "NOT_READY")
        try:
            result = client.run(self.command, lambda event: self.feedback(handle, event),
                                lambda: self.should_stop(handle), self.timeout_s,
                                on_log=self.get_logger().warning)
            self.get_logger().info(f"stand_box {request_id}: {result}")
            reason = "CANCELED" if result["stopped"] else result["reason"]
            answer = (bool(result["success"]), reason)
        except Exception as exc:
            self.get_logger().error(f"stand_box failed: {exc!r}")
            answer = (False, client.ARM_FAULT)
        with self.lock:
            self.busy = False
            if request_id:
                self.done[request_id] = answer
                while len(self.done) > REMEMBERED:
                    self.done.popitem(last=False)
        return self.finish(handle, *answer)

    def should_stop(self, handle):
        return handle.is_cancel_requested or self.closing

    @staticmethod
    def feedback(handle, event):
        if event["event"] == "phase":
            handle.publish_feedback(StandBox.Feedback(phase=event["phase"]))

    @staticmethod
    def finish(handle, success, reason):
        if success:
            handle.succeed()
        elif reason == "CANCELED" and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return StandBox.Result(success=success, reason=reason)


def main():
    rclpy.init()
    node = StandBoxDevNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.closing = True              # 도는 중인 회차가 있으면 로봇을 멈추고 끝낸다
        executor.shutdown(timeout_sec=client.STOP_GRACE_S + 2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
