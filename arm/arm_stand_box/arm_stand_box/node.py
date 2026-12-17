# ---- 상자 세우기 노드: fleet이 부르는 /arm_ship/stand_box 액션 서버 ----
#
# Phony(바구니 교환)와 따로 도는 노드다. 이름은 contract.yaml에서 읽는다(IR-01).
# 한 회차: 시작 검사 → Pi 중계 켜고 확인(relay.py) → 세우기 프로세스(worker.py) → 중계 끄고 팔이 섰는지 확인
#
# 같은 팔을 쓰는 Phony와 겹치지 않게 하는 것:
#   - 시작할 때 /arm_ship/state를 본다: IDLE이고, 모드가 있고, 락이 잠겨 있어야 한다. 도중에 락이 풀리면 멈춘다.
#   - Pi의 잠금 파일: 세우는 동안 교환이, 교환하는 동안 세우기가 시작되지 않는다.
#   - Pi의 <잠금 파일>.hold: 팔을 움직이면 생기고, 있으면 교환이 시작되지 않는다. return_home이면 상자가 선 뒤 HOME에
#     돌아와 확인했을 때 지운다. 아니면 사람이 팔을 홈으로 옮기고 푼다.
# 비상정지(/safety/estop)는 받지 않는다(2026-12-16 정함). 멈추려면 액션을 취소한다.
import threading
import time
from collections import OrderedDict
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.action import StandBox
from fleet_interfaces.msg import ArmState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from arm_stand_box import client
from arm_stand_box.relay import READY, STOPPED, Relay
from arm_stand_box.settings import DEFAULT_CONFIG, PACKAGE, load_config, load_profile

ARM = "arm_ship"
MODES = ("NORMAL", "TEST")
STATE_FRESH_S = 1.5               # 팔 상태가 이보다 오래됐으면 모르는 것으로 본다(약 5 Hz로 옴)
REMEMBERED = 32                   # 같은 request_id에 돌려줄 최근 결과 수(IR-21)

NOT_READY, CANCELED, ARM_FAULT = "NOT_READY", "CANCELED", "ARM_FAULT"
MODE_MISMATCH, LOCK_RELEASED = "MODE_MISMATCH", "LOCK_RELEASED"
REASONS = {"STAND_FAILED": "PICK_FAILED"}     # contract에 아직 없는 이름 → 있는 이름(개발 요청 R-2)


def contract_names() -> dict:
    """→ {"stand_box": 액션 이름, "arm_state": 토픽 이름}"""
    path = Path(get_package_share_directory("fleet_interfaces"), "contract.yaml")
    contract = yaml.safe_load(path.read_text(encoding="utf-8"))
    entries = {e["key"]: e["name"] for e in contract["actions"] + contract["topics"]}
    return {key: entries[key].format(arm=ARM) for key in ("stand_box", "arm_state")}


def relay_source() -> str:
    """Pi에 보낼 중계 코드. 설치본이면 share에서, 저장소에서 바로 돌리면 소스 폴더에서 읽는다."""
    path = PACKAGE.parent / "pi" / "jetcobot_relay.py"
    if not path.is_file():
        path = Path(get_package_share_directory("arm_stand_box"), "pi", "jetcobot_relay.py")
    return path.read_text(encoding="utf-8")


class StandBoxNode(Node):
    def __init__(self):
        super().__init__("stand_box")

        def parameter(name, default):
            return self.declare_parameter(name, default).value

        self.robot = {"host": parameter("robot_host", "jetcobot@192.168.0.80"),
                      "python": parameter("relay_python", "/home/jetcobot/venv/mycobot/bin/python"),
                      "serial": parameter("robot_port", "/dev/ttyUSB0"),
                      "baud": int(parameter("robot_baud", 1000000)),
                      "lock_file": parameter("arm_lock_file", "/tmp/jetcobot_serial.lock"),
                      "port": int(parameter("relay_port", 5099)),
                      "idle_exit_s": float(parameter("relay_idle_s", 30.0)),
                      "dry_run": bool(parameter("dry_run", False)),
                      "return_home": bool(parameter("return_home", False))}
        self.arm_state_required = bool(parameter("arm_state_required", True))
        self.worker_python = parameter("worker_python", "~/venv/stand_box/bin/python")
        self.config_file = parameter("config_file", "") or str(DEFAULT_CONFIG)
        self.timeout_s = float(parameter("timeout_s", 120.0))
        config = load_config(self.config_file)             # 설정이 틀렸으면 여기서 바로 멈춘다
        self.allow_real = config.robot.allow_real
        self.robot["max_step_deg"] = load_profile(config.profile).step["max_step_deg"]
        self.relay_source = relay_source()

        self.lock = threading.Lock()
        self.busy = False
        self.closing = False
        self.answers = OrderedDict()                       # request_id → (success, reason)
        self.arm, self.arm_seen = None, 0.0                # 마지막 ArmState와 받은 때
        names = contract_names()
        if self.arm_state_required:
            self.create_subscription(ArmState, names["arm_state"], self.on_arm_state,
                                     qos_profile_sensor_data,
                                     callback_group=MutuallyExclusiveCallbackGroup())
        else:
            self.get_logger().warning("arm_state_required=false: Phony의 락 · 모드를 보지 않습니다. 혼자 하는 시험에서만 쓰세요")
        # 목표는 늘 접수하고, 못 하는 이유는 결과(success=false, reason)로 알린다(교환과 같은 방식).
        self.server = ActionServer(
            self, StandBox, names["stand_box"], execute_callback=self.execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        robot = ("가짜 로봇" if self.robot["dry_run"] else
                 "실물" if self.allow_real else "실물 금지: 모두 NOT_READY")
        self.get_logger().info(f"상자 세우기를 받습니다 ({robot}, 설정 {self.config_file})")

    # ---------------------------------------------------------------- 시작 검사와 멈춤
    def on_arm_state(self, msg):
        self.arm, self.arm_seen = msg, time.monotonic()

    def refusal(self):
        """시작할 수 없는 이유 또는 None."""
        if self.busy:
            return NOT_READY
        if not self.arm_state_required:
            return None
        arm = self.arm
        if arm is None or time.monotonic() - self.arm_seen > STATE_FRESH_S:
            return NOT_READY
        if arm.mode not in MODES:
            return MODE_MISMATCH
        if not arm.lock:
            return LOCK_RELEASED
        return None if arm.state == ArmState.STATE_IDLE else NOT_READY

    def stop_reason(self, handle):
        """도중에 멈춰야 하는 이유 또는 None."""
        if self.arm is not None and not self.arm.lock:
            return LOCK_RELEASED                           # 사람이 팔에 손을 대려고 락을 풀었다
        return CANCELED if handle.is_cancel_requested or self.closing else None

    # ---------------------------------------------------------------- 한 회차
    def execute(self, handle):
        request_id = handle.request.request_id
        with self.lock:
            known = self.answers.get(request_id) if request_id else None
            problem = None if known else self.refusal()
            if known is None and problem is None:
                self.busy = True
        if known is not None:                              # 같은 번호는 다시 실행하지 않고 처음 답(IR-20)
            return self.finish(handle, *known)
        if problem is not None:                            # 시작하지 않은 번호는 적지 않는다: 다시 보내면 다시 판단한다
            self.get_logger().warning(f"세우기 시작 안 함: {problem}")
            return self.finish(handle, False, problem)
        reason = ARM_FAULT
        try:
            reason = self.stand(handle)
        except Exception as exc:
            self.get_logger().error(f"세우기 실행 중 예외: {exc!r}")
        with self.lock:
            self.busy = False
            if request_id:
                self.answers[request_id] = (not reason, reason)
                while len(self.answers) > REMEMBERED:
                    self.answers.popitem(last=False)
        return self.finish(handle, not reason, reason)

    def stand(self, handle) -> str:
        """→ 실패 사유. 빈 값이면 섰음."""
        log = self.get_logger()
        if not (self.robot["dry_run"] or self.allow_real):
            log.error("설정의 robot.allow_real이 false라 실물 중계를 켜지 않습니다")
            return NOT_READY
        relay = Relay(self.relay_source, log=log, **self.robot)
        confirmed = False
        try:
            started = relay.start(lambda: self.stop_reason(handle) is not None)
            if started == STOPPED:
                return self.stop_reason(handle) or CANCELED
            if started != READY:
                return NOT_READY
            result = client.run(
                client.worker_command(self.worker_python, self.config_file, relay=relay.address,
                                      return_home=self.robot["return_home"]),
                lambda event: self.feedback(handle, event),
                lambda: self.stop_reason(handle) is not None, self.timeout_s, on_log=log.warning)
            log.info(f"stand_box 결과: {result}")
            if result["moved"] and not result.get("home"):
                log.warning("팔이 HOME이 아닌 곳에 있습니다. 팔을 HOME으로 옮긴 뒤 ros2 run phony arm_home으로 확인하거나 "
                            f"Pi에서 {self.robot['lock_file']}.hold를 지우세요. 그때까지 교환이 시작되지 않습니다")
            if result["stopped"]:
                return self.stop_reason(handle) or CANCELED
            return REASONS.get(result["reason"], result["reason"])
        finally:
            # 어떻게 끝났든 중계가 "팔이 섰다"고 답하고 끝나야 안전한 끝이다.
            try:
                confirmed = relay.close()
            finally:
                if not confirmed:
                    log.error("팔이 멈췄다는 답을 받지 못했습니다. 멈춘 것을 눈으로 확인하기 전에는 팔에 다가가지 마세요")

    @staticmethod
    def feedback(handle, event):
        if event["event"] == "phase":
            handle.publish_feedback(StandBox.Feedback(phase=event["phase"]))

    @staticmethod
    def finish(handle, success, reason):
        if success:
            handle.succeed()
        elif reason == CANCELED and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return StandBox.Result(success=success, reason=reason)


def main():
    rclpy.init()
    node = StandBoxNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.closing = True              # 도는 중인 회차가 있으면 로봇을 멈추고 중계를 끈 뒤 끝난다
        executor.shutdown(timeout_sec=client.STOP_GRACE_S + 10)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
