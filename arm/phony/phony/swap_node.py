# ---- Phony(출고 팔, arm_ship) ROS 2 노드 ----
#
# 원본: 포니 담당 test_ros_pick_place.py (출고, 2026-12-04 우리 PC에서 .80으로 시험) + vision_exc.py (입고, 시험 중).
# 기준: 팀 dev 59e063b (contract 1.4, 통신 규칙 v1.11), 관제 개발 안내 2026-12-03 (SH-F · SH-S · SH-T 번호).
#
# 여는 인터페이스 (이름 · QoS는 contract.yaml에서 읽음, IR-01):
#   /arm_ship/swap_basket  SwapBasket 액션      take_full → put_empty 순서로 요청된 단계만 (SH-F4)
#   /arm_ship/state        ArmState 토픽 5 Hz   (SH-F3, IR-34)
#   /arm_ship/set_mode     SetMode 서비스       모드 받기 전 교환 거절 (IR-72, SH-F2)
#   /arm_ship/set_lock     SetLock 서비스       쥔 채 해제는 HOLDING_ITEM (SH-S4), 고장 복귀 (SH-F10)
#   /arm_ship/force        ForceInput 서비스    TEST 모드만 (IR-63, SH-F9)
#   /fleet/heartbeat       구독, 끊김 로그만    단절 시 동작은 SH-T4에서 정함
#   /safety/estop          구독                 비상정지 (contract 1.10, 7회차 RQ-S5, estop.py)
#   /arm_ship/stand_box    StandBox 액션        stand_box_enabled일 때만 (기본 꺼짐). 실행은 arm_stand_box 패키지
# 안 여는 것: fault_resolved (arm_ship에 없음 SH-F10).
#
# 교환과 세우기는 같은 팔을 쓴다. 시작 검사(_begin) · 끝 처리(_end) · 멈춤 판단(_stop_reason)을 함께 쓰고,
# 한 번에 하나만 돈다.
#
# 원본(test_ros_pick_place.py)에서 바꾼 동작 — 2026-12-05 검토에서 나온 문제:
#   1. put_empty 목표도 찬 바구니 동작을 하던 것 → put_empty는 vision_exc 동작(빈 바구니를 Pode에 놓기)으로.
#   2. put_empty를 안 했는데 success=true → 요청한 단계를 모두 끝냈을 때만 true.
#   3. 모드를 받기 전에도 움직임 → MODE_MISMATCH로 실패 결과.
#   4. 모든 실패를 ERROR로 → 재시도 가능한 실패는 IDLE + 실패 결과(PICK_FAILED · RECOGNITION_ERROR).
#      ERROR는 바구니를 쥔 채 멈춘 경우처럼 사람이 치워야 할 때만. ERROR 중 목표는 NOT_READY 실패.
#   5. 상태 값 TAKE_WAITING → IDLE (SH-S2), 사유 ARM_FAULT(관제 보류 사유) → PICK_FAILED (SH-S3).
#   6. set_lock · force 서비스와 heartbeat 구독 추가 (원본은 lock을 늘 true로 보고).
from __future__ import annotations

import threading
import time
import uuid
from collections import OrderedDict
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.action import StandBox, SwapBasket
from fleet_interfaces.msg import ArmState, EStop
from fleet_interfaces.srv import ForceInput, SetLock, SetMode
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Header

from phony import remote
from phony.admin import MODES, NOT_STOPPED, UNKNOWN_TARGET, AdminState, Reply
from phony.contract import load_contract, to_ros_qos
from phony.estop import RELEASED, STOPPED, EstopGate

# ---- 사유 코드 (contract reason_codes에 있는 이름만, IR-05) ----
REASON_CANCELED = SwapBasket.Result.REASON_CANCELED   # "CANCELED"
REASON_ESTOP = SwapBasket.Result.REASON_ESTOP         # "ESTOP" 비상정지 중이거나 값을 모름 (IR-72)
MODE_MISMATCH = "MODE_MISMATCH"        # 모드 받기 전 (IR-72). 결과로 보낼지 접수 거절할지는 TODO(SH-T3)
LOCK_RELEASED = "LOCK_RELEASED"        # 락이 풀린 동안 (관리자가 손으로 정리 중)
NOT_READY = "NOT_READY"                # 다른 교환 중이거나 ERROR 중 (SH-F6)
INVALID_REQUEST = "INVALID_REQUEST"    # take_full · put_empty 둘 다 false
PICK_FAILED = "PICK_FAILED"            # 집기 · 놓기 · 이동 실패 (SH-S3)
RECOGNITION_ERROR = "RECOGNITION_ERROR"  # 빈 바구니 인식 실패 (SH-S3)
HOLDING_ITEM = "HOLDING_ITEM"          # 쥔 채 락 해제 + confirm_drop=false (SH-S4)
ARM_FAULT = "ARM_FAULT"                # ERROR 상태의 detail (사람이 치워야 하는 고장)

# feedback phase (SH-S2, 가짜 Phony와 같은 값. contract에 상수는 없음)
PHASE_TAKE_FULL = "TAKE_FULL"
PHASE_PUT_EMPTY = "PUT_EMPTY"

# 세우기 프로세스의 사유 가운데 contract에 아직 없는 이름 → 있는 이름 (개발요청.md R-2에서 정하면 지운다)
STAND_REASONS = {"STAND_FAILED": PICK_FAILED}
REMEMBERED_GOALS = 32         # 같은 request_id에 돌려줄 세우기 결과 수 (IR-21)

STATE_PERIOD_S = 0.2          # 약 5 Hz (IR-34)
HEARTBEAT_GAP_S = 1.5         # 로그만 남기는 기준 (IR-10 표의 값). 끊겼을 때 동작은 TODO(SH-T4)

# ---- 빈 바구니 더미 관절각 (vision_exc.py 원본 실측 값, J1~J6 도) ----
# "임의 계산 금지: 실제 로봇에서 get_angles()로 읽은 값만 사용" (원본 주석)
STACK_POSES = {
    # (쪽, 단): (SAFE 이름, SAFE 관절각, PICK 이름, PICK 관절각)
    ("LEFT", 2): ("LEFT_SAFE", [-81.38, -54.14, 25.32, -40.34, -3.86, 12.91],
                  "LEFT_PICK", [-80.15, -48.16, -32.25, 2.46, 2.02, 5.0]),
    ("RIGHT", 2): ("RIGHT_SAFE", [-97.29, -67.32, 21.35, -21.79, -2.1, -8.43],
                   "RIGHT_PICK", [-95.27, -68.11, 15.02, -25.66, -2.02, -8.87]),
    # 1단 바구니는 원본에서 아직 측정 전(None). 측정하면 여기 넣고 pick_level:=1로 쓴다.
}
AMR_PLACE = [14.06, -38.67, -106.25, 53.87, 11.25, 105.99]   # Pode 위 빈 바구니 놓는 자리


class PhonyAdmin(AdminState):
    """팀 AdminState에 팔 전용 락 판단(쥔 채 해제 HOLDING_ITEM)과 비상정지 중 강제 입력 거절을 더한다."""

    def __init__(self, robot_id, boot_id, estop: EstopGate):
        super().__init__(robot_id, boot_id)
        self._estop = estop

    def force(self, request_id, robot_id, kind, key, value, now) -> Reply:
        if self._estop.engaged:        # CLEAR도 거절, 모드 검사보다 먼저 (IR-72)
            return self._once(request_id, now,
                              lambda: Reply(False, REASON_ESTOP, "emergency stop"))
        return super().force(request_id, robot_id, kind, key, value, now)

    def set_lock_arm(self, request_id, robot_id, locked, confirm_drop, holding, busy, now) -> Reply:
        def judge() -> Reply:
            if robot_id != self.robot_id:
                return Reply(False, UNKNOWN_TARGET, f"this is {self.robot_id}")
            if bool(locked) == self.lock:          # 목표 값이 이미 그 값 (IR-21)
                return Reply(True)
            if busy:                                # 교환 중에는 바꾸지 않음 (팀 AdminState와 같음)
                return Reply(False, NOT_STOPPED, "swap is running")
            if not locked and holding and not confirm_drop:
                return Reply(False, HOLDING_ITEM, "holding a basket; set confirm_drop to release")
            self.lock = bool(locked)
            return Reply(True)
        return self._once(request_id, now, judge)


class PhonyNode(Node):
    def __init__(self):
        super().__init__("phony_arm_ship")
        # ---- 파라미터 (config/phony.yaml) ----
        self.arm_id = self.declare_parameter("arm_id", "arm_ship").value
        self.robot_host = self.declare_parameter("robot_host", "jetcobot@192.168.0.80").value
        # 원본 두 코드가 Pi에서 다른 python을 썼다. 둘 다 pymycobot이 있으면 하나로 맞춰도 된다.
        self.take_full_python = self.declare_parameter("take_full_python", "/usr/bin/python3").value
        self.put_empty_python = self.declare_parameter(
            "put_empty_python", "/home/jetcobot/venv/mycobot/bin/python").value
        self.robot_port = self.declare_parameter("robot_port", "/dev/ttyUSB0").value
        self.robot_baud = int(self.declare_parameter("robot_baud", 1000000).value)
        self.camera_port = int(self.declare_parameter("camera_port", 5003).value)
        self.target_side = str(self.declare_parameter("target_side", "LEFT").value).upper()
        self.fallback_to_other_side = bool(self.declare_parameter("fallback_to_other_side", True).value)
        self.pick_level = int(self.declare_parameter("pick_level", 2).value)
        self.vision_timeout_s = float(self.declare_parameter("vision_timeout_s", 10.0).value)
        self.estop_required = bool(self.declare_parameter("estop_required", True).value)
        self.stand_box_enabled = bool(self.declare_parameter("stand_box_enabled", False).value)
        self.stand_box_python = self.declare_parameter(
            "stand_box_python", "~/venv/stand_box/bin/python").value
        self.stand_box_config = self.declare_parameter("stand_box_config", "").value
        self.stand_box_timeout_s = float(self.declare_parameter("stand_box_timeout_s", 120.0).value)
        if self.arm_id != "arm_ship":
            raise ValueError("SwapBasket is contracted only for arm_ship")
        if self.target_side not in ("LEFT", "RIGHT"):
            raise ValueError(f"target_side must be LEFT or RIGHT, got {self.target_side}")
        for side in ("LEFT", "RIGHT"):
            if (side, self.pick_level) not in STACK_POSES:
                raise ValueError(f"{side} {self.pick_level}단 관절각이 아직 없습니다 (swap_node.py STACK_POSES)")

        # ---- contract: fleet_interfaces 설치본의 contract.yaml (IR-01) ----
        contract_path = Path(get_package_share_directory("fleet_interfaces")) / "contract.yaml"
        contract = load_contract(contract_path)

        # ---- 상태 (IR-72: 켜질 때 mode=UNKNOWN, lock=true, forced=[], 새 boot_id) ----
        self._boot_id = str(uuid.uuid4())
        self._estop = EstopGate(self.estop_required)
        self._admin = PhonyAdmin(self.arm_id, self._boot_id, self._estop)
        self._lock = threading.RLock()
        self._alive = True
        self._busy = False
        self._goal_counts = {}         # 액션 목표 번호 → 받은 때의 비상정지 번호
        self._stand_done = OrderedDict()   # 세우기 request_id → (success, reason)
        # 비상정지 값을 받기 전에는 정지 중으로 보고한다 (ArmState.msg STATE_ESTOP)
        self._state = ArmState.STATE_ESTOP if self._estop.engaged else ArmState.STATE_IDLE
        self._detail = ""
        self._order_id = ""
        self._holding = False
        self._gripper = ArmState.GRIPPER_OPEN
        self._camera = None            # 첫 put_empty 때 연다 (카메라 없이도 take_full은 되게)
        self._last_heartbeat = None
        self._heartbeat_ok = False

        admin_group = MutuallyExclusiveCallbackGroup()   # 상태 발행 · 관리 서비스 (IR-30)
        action_group = ReentrantCallbackGroup()          # 교환 실행은 오래 걸려서 따로

        self._state_pub = self.create_publisher(
            ArmState, contract.name("arm_state", arm=self.arm_id),
            to_ros_qos(contract.qos("arm_state")))
        self.create_timer(STATE_PERIOD_S, self._publish_state, callback_group=admin_group)
        self.create_subscription(
            Header, contract.name("heartbeat"), self._on_heartbeat,
            to_ros_qos(contract.qos("heartbeat")), callback_group=admin_group)
        self.create_timer(0.5, self._check_heartbeat, callback_group=admin_group)
        if self.estop_required:
            # admin_group이라 교환 · 세우기가 도는 중에도 받는다.
            self.create_subscription(EStop, contract.name("estop"), self._on_estop,
                                     to_ros_qos(contract.qos("estop")), callback_group=admin_group)
            self.get_logger().info("estop_required=true: /safety/estop에서 해제 값을 받기 전에는 움직이지 않음")
        else:
            self.get_logger().warning("estop_required=false: 비상정지를 보지 않습니다. 혼자 하는 시험에서만 쓰세요")
        self.create_service(SetMode, contract.name("robot_set_mode", robot=self.arm_id),
                            self._on_set_mode, callback_group=admin_group)
        self.create_service(SetLock, contract.name("robot_set_lock", robot=self.arm_id),
                            self._on_set_lock, callback_group=admin_group)
        self.create_service(ForceInput, contract.name("robot_force", robot=self.arm_id),
                            self._on_force, callback_group=admin_group)
        # 목표는 늘 접수하고, 못 하는 이유는 결과(success=false, reason)로 알린다.
        # 팀 pode_fsm · Phody(fleet_link.py)와 같은 방식. 접수 거절이면 관제에는 사유 없이 REJECTED만 간다.
        self._action_server = ActionServer(
            self, SwapBasket, contract.name("swap_basket", arm=self.arm_id),
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            handle_accepted_callback=self._on_accepted,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=action_group)
        self._stand_server = None
        if self.stand_box_enabled:
            self._open_stand_box(contract, action_group)

    # ---------------------------------------------------------------- 상태 · heartbeat
    def _publish_state(self):
        with self._lock:
            msg = ArmState(
                arm_id=self.arm_id, boot_id=self._boot_id, state=self._state, detail=self._detail,
                lock=self._admin.lock, last_request_id=self._admin.last_request_id,
                gripper=self._gripper, holding=self._holding, order_id=self._order_id,
                placed_total=0,                     # Phony는 늘 0 (교환 횟수를 넣지 않음)
                mode=self._admin.mode, forced=self._admin.forced,
                stamp=self.get_clock().now().to_msg())
        self._state_pub.publish(msg)

    def _set_state(self, state, detail=""):
        with self._lock:
            if self._estop.engaged:          # 비상정지 중에는 ESTOP을 덮어쓰지 않는다
                return
            self._state = state
            self._detail = detail

    # ---------------------------------------------------------------- 비상정지
    def _on_estop(self, msg):
        with self._lock:
            unfinished = self._busy or self._holding or self._state == ArmState.STATE_ERROR
            changed = self._estop.receive(msg.active, unfinished)
            if changed == STOPPED:
                cleared = self._admin.forced
                self._admin.forced_values.clear()
                self._state, self._detail = ArmState.STATE_ESTOP, ""
                busy = self._busy
            elif changed == RELEASED:
                # 하던 일을 잇지 않고 움직이지도 않는다. 정리할 것이 있으면 ERROR로 두고 사람을 기다린다.
                if self._estop.needs_cleanup:
                    self._state, self._detail = ArmState.STATE_ERROR, ARM_FAULT
                else:
                    self._state, self._detail = ArmState.STATE_IDLE, ""
                state = self._state
        # 멈추는 일은 작업 스레드가 한다(_stop_reason을 0.1 s마다 봄).
        if changed == STOPPED:
            self.get_logger().error(
                f"비상정지 ({msg.source}): " + ("하던 작업을 멈춥니다" if busy else "하던 작업 없음"))
            if cleared:
                self.get_logger().warning(f"비상정지로 강제 값을 지웠습니다: {cleared}")
        elif changed == RELEASED:
            self.get_logger().info(f"비상정지 해제: 상태 {state}, 멈춘 작업은 이어서 하지 않습니다")

    def _on_accepted(self, handle):
        """받은 때의 비상정지 번호를 적어 둔다. 시작 전에 비상정지가 지나갔으면 그 목표는 버린다."""
        with self._lock:
            self._goal_counts[bytes(handle.goal_id.uuid)] = self._estop.count
        handle.execute()

    def _accepted_count(self, handle):
        with self._lock:
            return self._goal_counts.pop(bytes(handle.goal_id.uuid))

    def _stop_reason(self, handle, count):
        """지금 멈춰야 하는 이유(REASON_ESTOP · REASON_CANCELED) 또는 None. 비상정지가 먼저다."""
        with self._lock:
            if self._estop.blocks(count):
                return REASON_ESTOP
        if not self._alive or handle.is_cancel_requested:
            return REASON_CANCELED
        return None

    def _on_heartbeat(self, _msg):
        self._last_heartbeat = time.monotonic()

    def _check_heartbeat(self):
        # TODO(SH-T4): 끊겼을 때 Phony가 멈출지 · 계속할지 · detail에 무엇을 넣을지 정해지면 여기서 한다.
        # 지금은 끊김 · 다시 연결을 로그로만 남긴다.
        ok = self._last_heartbeat is not None and time.monotonic() - self._last_heartbeat <= HEARTBEAT_GAP_S
        if ok != self._heartbeat_ok:
            self._heartbeat_ok = ok
            if ok:
                self.get_logger().info("fleet heartbeat 받음")
            else:
                self.get_logger().warning(f"fleet heartbeat {HEARTBEAT_GAP_S:.1f} s 넘게 끊김 (동작은 그대로)")

    # ---------------------------------------------------------------- 관리 서비스
    @staticmethod
    def _fill(response, request_id, reply):
        response.accepted = reply.accepted
        response.reason = reply.reason
        response.detail = reply.detail
        response.request_id = request_id
        return response

    def _on_set_mode(self, request, response):
        with self._lock:
            reply = self._admin.set_mode(request.request_id, request.mode, time.monotonic())
        self.get_logger().info(f"set_mode {request.mode}: accepted={reply.accepted} {reply.reason}")
        return self._fill(response, request.request_id, reply)

    def _on_set_lock(self, request, response):
        with self._lock:
            was_locked = self._admin.lock
            reply = self._admin.set_lock_arm(
                request.request_id, request.robot_id, request.locked, request.confirm_drop,
                self._holding, self._busy, time.monotonic())
            # SH-F10: 관리자 락 해제 → 손으로 바구니 정리 → 락 잠금 = 고장에서 복귀.
            if reply.accepted and not was_locked and self._admin.lock and self._state == ArmState.STATE_ERROR:
                self._state = ArmState.STATE_IDLE
                self._detail = ""
                self._holding = False
                self._estop.cleaned()
                self.get_logger().info("락 잠금: ERROR에서 IDLE로 복귀 (바구니는 관리자가 정리했다고 봄)")
        self.get_logger().info(
            f"set_lock locked={request.locked} confirm_drop={request.confirm_drop}: "
            f"accepted={reply.accepted} {reply.reason}")
        return self._fill(response, request.request_id, reply)

    def _on_force(self, request, response):
        # Phony에는 아직 강제 값으로 바꾸는 판단이 없다. forced 목록에 보이기만 한다.
        with self._lock:
            reply = self._admin.force(request.request_id, request.robot_id, request.kind,
                                      request.key, request.value, time.monotonic())
        return self._fill(response, request.request_id, reply)

    # ---------------------------------------------------------------- 교환 · 세우기 공통
    def _begin(self, order_id, count, valid=True):
        """작업을 시작할 수 없는 이유 또는 None. 통과하면 busy로 만든다."""
        with self._lock:
            if self._estop.blocks(count):       # 모드 검사보다 먼저 (IR-72)
                return REASON_ESTOP
            if not valid:
                return INVALID_REQUEST
            if self._admin.mode not in MODES:
                # IR-72: 모드를 받기 전 업무 목표는 MODE_MISMATCH.
                # TODO(SH-T3): 관제가 이 사유를 결과로 읽을지, 접수 거절(REJECTED)로 할지 확정되면 맞춘다.
                return MODE_MISMATCH
            if not self._admin.lock:
                return LOCK_RELEASED
            if self._busy or self._state == ArmState.STATE_ERROR:
                return NOT_READY
            self._busy = True
            self._order_id = order_id
        return None

    def _end(self, count, fault):
        """작업을 끝낸다. fault: 사람이 정리해야 하는 상태로 끝났는가."""
        with self._lock:
            if self._estop.engaged:
                pass                            # ESTOP 유지. 정리 필요 여부는 정지를 받을 때 적었다
            elif fault or self._estop.blocks(count):
                # 멈추는 사이에 해제가 먼저 온 경우도 여기다: 도중에 멈췄으므로 사람이 정리한다.
                self._state, self._detail = ArmState.STATE_ERROR, ARM_FAULT
            else:
                self._state, self._detail = ArmState.STATE_IDLE, ""
            self._order_id = ""
            self._busy = False

    @staticmethod
    def _finish(handle, success, reason):
        if success:
            handle.succeed()
        elif reason == REASON_CANCELED and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()

    # ---------------------------------------------------------------- 교환 액션
    def _execute(self, handle):
        request = handle.request
        count = self._accepted_count(handle)
        self.get_logger().info(
            f"swap_basket order={request.order_id} pode={request.robot_id} station={request.station_id} "
            f"take_full={request.take_full} put_empty={request.put_empty}")
        problem = self._begin(request.order_id, count, request.take_full or request.put_empty)
        if problem is not None:
            self.get_logger().warning(f"교환 시작 안 함: {problem}")
            handle.abort()
            return SwapBasket.Result(success=False, took_full=False, put_empty_done=False, reason=problem)

        took_full = False
        put_empty_done = False
        reason = ""
        crashed = False
        try:
            if request.take_full:
                took_full, reason = self._take_full(handle, count)
            if not reason and request.put_empty:
                put_empty_done, reason = self._put_empty(handle, count)
            if self._stop_reason(handle, count) == REASON_ESTOP:   # 마지막 단계를 끝낸 순간에 온 비상정지
                reason = REASON_ESTOP
        except Exception as exc:   # 노드 코드 오류 · ssh 실행 실패 등
            self.get_logger().error(f"교환 실행 중 예외: {exc!r}")
            reason = reason or PICK_FAILED
            crashed = True
        finally:
            # 실패했는데 바구니를 쥐고 있거나 예외면 사람이 봐야 함 → ERROR (SH-F6). 아니면 다시 IDLE.
            self._end(count, bool(reason) and (self._holding or crashed))

        # success는 요청한 단계를 모두 끝냈을 때만 (SH-F4). 실패 · 취소에도 끝낸 단계 플래그는 그대로 보냄.
        success = not reason
        result = SwapBasket.Result(success=success, took_full=took_full,
                                   put_empty_done=put_empty_done, reason=reason)
        self.get_logger().info(f"swap_basket 결과: success={success} took_full={took_full} "
                               f"put_empty_done={put_empty_done} reason={reason!r}")
        self._finish(handle, success, reason)
        return result

    def _run_pi(self, handle, count, script, python, params, stage_handlers):
        """Pi 스크립트 실행. 돌려주는 값: (종료 코드, 멈춘 이유 또는 None, 본 단계 표시들)."""
        seen = set()
        reason = self._stop_reason(handle, count)      # 팔을 움직이기 직전에 한 번 더
        if reason:
            return None, reason, seen
        confirmed = False

        def on_line(line):
            nonlocal confirmed
            self.get_logger().info(line)
            if "[PHONY_STOPPED]" in line:      # 터미널이 되비춘 ^C가 앞에 붙는다
                confirmed = True
            if line.startswith("[PHONY_STAGE] "):
                stage = line.split(" ", 1)[1].strip()
                seen.add(stage)
                if stage in stage_handlers:
                    with self._lock:
                        self._holding, self._gripper = stage_handlers[stage]

        params = dict(params, port=self.robot_port, baud=self.robot_baud)
        code, canceled = remote.run(self.robot_host, python, script, params, on_line,
                                    lambda: self._stop_reason(handle, count) is not None)
        if not canceled:
            return code, None, seen
        if not confirmed:
            self.get_logger().warning("Pi에서 팔이 멈췄다는 답을 받지 못했습니다. 멈춘 것을 눈으로 확인하기 전에는 "
                                      "팔에 다가가지 마세요")
        return code, self._stop_reason(handle, count) or REASON_CANCELED, seen

    def _take_full(self, handle, count):
        """찬 바구니: Pode → 출고대. 돌려주는 값: (took_full, 실패 사유 또는 "")."""
        stopped = self._stop_reason(handle, count)
        if stopped:
            return False, stopped
        self._set_state(ArmState.STATE_TAKING_FULL)
        handle.publish_feedback(SwapBasket.Feedback(phase=PHASE_TAKE_FULL))
        code, stopped, seen = self._run_pi(handle, count, "take_full.py", self.take_full_python, {}, {
            "FULL_PICKED": (True, ArmState.GRIPPER_CLOSED),
            "FULL_PLACED": (False, ArmState.GRIPPER_OPEN),
        })
        placed = "FULL_PLACED" in seen
        if stopped:
            return placed, stopped
        if code != 0 or not placed:
            self.get_logger().error(f"take_full 실패: 종료 코드 {code}, 단계 {sorted(seen)}")
            return placed, PICK_FAILED
        return True, ""

    def _put_empty(self, handle, count):
        """빈 바구니: 더미 맨 위 → Pode. 돌려주는 값: (put_empty_done, 실패 사유 또는 "")."""
        stopped = self._stop_reason(handle, count)
        if stopped:
            return False, stopped
        self._set_state(ArmState.STATE_PUTTING_EMPTY)
        handle.publish_feedback(SwapBasket.Feedback(phase=PHASE_PUT_EMPTY))

        # 1) 카메라로 집을 더미 고르기 (vision_exc.py 인식, 시험 중)
        try:
            if self._camera is None:
                from phony.basket_vision import BasketCamera   # gi · cv2가 없어도 노드는 뜨게
                self._camera = BasketCamera(self.camera_port)
            detection = self._camera.detect(
                self.target_side, self.fallback_to_other_side, self.vision_timeout_s,
                should_stop=lambda: self._stop_reason(handle, count) is not None,
                log=self.get_logger().warning)
        except Exception as exc:
            self.get_logger().error(f"카메라 열기 · 인식 실패: {exc!r}")
            detection = None
        stopped = self._stop_reason(handle, count)
        if stopped:
            return False, stopped
        if detection is None:
            return False, RECOGNITION_ERROR
        x, y, w, h = detection.box
        self.get_logger().info(
            f"[VISION] {detection.side} 맨 위 바구니 (LEFT={detection.left_count} RIGHT={detection.right_count}, "
            f"중심 픽셀 {x + w // 2},{y + h // 2}{', 반대쪽 자동 선택' if detection.fallback_used else ''})")

        # 2) Pi에서 집어 놓기
        safe_name, safe_angles, pick_name, pick_angles = STACK_POSES[(detection.side, self.pick_level)]
        params = {"side": detection.side, "safe_name": safe_name, "safe_angles": safe_angles,
                  "pick_name": pick_name, "pick_angles": pick_angles, "amr_place_angles": AMR_PLACE}
        code, stopped, seen = self._run_pi(handle, count, "put_empty.py", self.put_empty_python, params, {
            "EMPTY_PICKED": (True, ArmState.GRIPPER_CLOSED),
            "EMPTY_PLACED": (False, ArmState.GRIPPER_OPEN),
        })
        # TODO(SH-T7): 지금은 Pode 위에서 그리퍼를 연 순간을 완료로 본다(원본 동작). 팔이 Pode 경로를
        # 비운 뒤에 put_empty_done을 보내야 하는지 정해지면 put_empty.py에 빠지는 동작을 더한다.
        placed = "EMPTY_PLACED" in seen
        if stopped:
            return placed, stopped
        if code != 0 or not placed:
            self.get_logger().error(f"put_empty 실패: 종료 코드 {code}, 단계 {sorted(seen)}")
            return placed, PICK_FAILED
        return True, ""

    # ---------------------------------------------------------------- 상자 세우기 액션 (arm_stand_box 패키지)
    def _open_stand_box(self, contract, action_group):
        # 켰을 때만 그 패키지가 필요하다. 설정이 틀렸으면 여기서 바로 멈춘다.
        from arm_stand_box import client
        from arm_stand_box.settings import DEFAULT_CONFIG, load_config, load_profile
        config = self.stand_box_config or str(DEFAULT_CONFIG)
        load_profile(load_config(config).profile)
        self._stand_client = client
        self._stand_command = client.worker_command(self.stand_box_python, config)
        self._stand_server = ActionServer(
            self, StandBox, contract.name("stand_box", arm=self.arm_id),
            execute_callback=self._execute_stand,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            handle_accepted_callback=self._on_accepted,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=action_group)
        self.get_logger().info(f"stand_box_enabled=true: 상자 세우기를 받습니다 (설정 {config})")

    def _execute_stand(self, handle):
        request = handle.request
        count = self._accepted_count(handle)
        with self._lock:
            known = self._stand_done.get(request.request_id) if request.request_id else None
        if known is not None:                     # 같은 번호는 다시 실행하지 않고 처음 답 (IR-20 · IR-21)
            self._finish(handle, *known)
            return StandBox.Result(success=known[0], reason=known[1])
        problem = self._begin(request.order_id, count)
        if problem is not None:
            self.get_logger().warning(f"세우기 시작 안 함: {problem}")
            answer = (False, problem)
            # 도는 중인 목표와 번호가 같을 수 있으므로 NOT_READY는 적지 않는다.
            if problem != NOT_READY:
                self._remember_stand(request.request_id, answer)
            self._finish(handle, *answer)
            return StandBox.Result(success=False, reason=problem)

        fault = True
        answer = (False, ARM_FAULT)
        try:
            self._set_state(ArmState.STATE_PICKING)   # 세우기 전용 상태는 contract에 아직 없음 (R-2)
            result = self._stand_client.run(
                self._stand_command, lambda event: self._stand_feedback(handle, event),
                lambda: self._stop_reason(handle, count), self.stand_box_timeout_s,
                on_log=self.get_logger().warning)
            self.get_logger().info(f"stand_box 결과: {result}")
            reason = STAND_REASONS.get(result["reason"], result["reason"])
            if self._stop_reason(handle, count) == REASON_ESTOP:
                reason = REASON_ESTOP
            answer = (not reason, reason)
            # 세우기는 끝난 뒤 팔을 상자 옆에 그대로 둔다. 사람이 치우기 전에 교환이 시작되면 상자를 치므로 ERROR로 둔다.
            fault = bool(result.get("moved", True))
            if fault:
                self.get_logger().warning("팔이 상자 옆에 있습니다. 팔을 홈으로 옮긴 뒤 락 해제 → 잠금으로 푸세요")
            if result.get("stop_sent") and not result.get("stop_confirmed"):
                self.get_logger().warning("팔이 멈췄다는 답을 받지 못했습니다. 다가가지 마세요")
        except Exception as exc:
            self.get_logger().error(f"세우기 실행 중 예외: {exc!r}")
        finally:
            self._remember_stand(request.request_id, answer)
            self._end(count, fault)
        self._finish(handle, *answer)
        return StandBox.Result(success=answer[0], reason=answer[1])

    def _remember_stand(self, request_id, answer):
        if not request_id:
            return
        with self._lock:
            self._stand_done[request_id] = answer
            while len(self._stand_done) > REMEMBERED_GOALS:
                self._stand_done.popitem(last=False)

    @staticmethod
    def _stand_feedback(handle, event):
        if event["event"] == "phase":
            handle.publish_feedback(StandBox.Feedback(phase=event["phase"]))

    def destroy_node(self):
        self._alive = False
        if self._camera is not None:
            self._camera.close()
        self._action_server.destroy()
        if self._stand_server is not None:
            self._stand_server.destroy()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PhonyNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    node.get_logger().info(
        f"Phony 시작: {node.arm_id}, Pi {node.robot_host}, 카메라 UDP {node.camera_port}, "
        f"빈 바구니 {node.target_side} {node.pick_level}단 우선. set_mode를 받기 전 교환은 MODE_MISMATCH")
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._alive = False
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
