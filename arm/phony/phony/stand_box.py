# ---- /arm_ship/stand_box 액션: 강화학습 상자 세우기를 Phony 노드의 작업 하나로 붙인다 ----
#
# 팔 제어권 · 모드 · 락 · 비상정지 · 상태는 노드(swap_node.py)가 맡는다. 여기서는 노드의 _begin · _should_stop · _end를
# 교환과 똑같이 쓰고, 실행은 arm_stand_box 패키지의 별도 프로세스에 맡긴다.
# 순서: 시작 검사(_begin) → Pi 중계 켜고 확인(relay.py) → 세우기 프로세스 → 중계 끄고 팔이 섰는지 확인 → 끝 처리(_end)
from __future__ import annotations

from collections import OrderedDict
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fleet_interfaces.action import StandBox
from fleet_interfaces.msg import ArmState
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from phony.relay import READY, STOPPED, Relay
from phony.swap_node import ARM_FAULT, NOT_READY, PICK_FAILED, REASON_CANCELED

# 세우기 프로세스의 사유 가운데 contract에 아직 없는 이름 → 있는 이름 (개발요청.md R-2에서 정하면 지운다)
REASONS = {"STAND_FAILED": PICK_FAILED}
REMEMBERED_GOALS = 32         # 같은 request_id에 돌려줄 결과 수 (IR-21)


def relay_source() -> str:
    """Pi에 보낼 중계 코드. 설치본이면 share에서, 저장소에서 바로 돌리면 소스 폴더에서 읽는다."""
    import arm_stand_box
    path = Path(arm_stand_box.__file__).resolve().parents[1] / "pi" / "jetcobot_relay.py"
    if not path.is_file():
        path = Path(get_package_share_directory("arm_stand_box")) / "pi" / "jetcobot_relay.py"
    return path.read_text(encoding="utf-8")


class StandBoxAction:
    def __init__(self, node, contract, callback_group):
        # 켰을 때만 arm_stand_box가 필요하다. 설정이 틀렸으면 여기서 바로 멈춘다.
        from arm_stand_box import client
        from arm_stand_box.settings import DEFAULT_CONFIG, load_config, load_profile

        def parameter(name, default):
            return node.declare_parameter(f"stand_box_{name}", default).value

        self._node, self._log, self._client = node, node.get_logger(), client
        self._python = parameter("python", "~/venv/stand_box/bin/python")
        self._config = config = parameter("config", "") or str(DEFAULT_CONFIG)
        self._timeout_s = float(parameter("timeout_s", 120.0))
        self._relay_python = parameter("relay_python", "/home/jetcobot/venv/mycobot/bin/python")
        self._relay_port = int(parameter("relay_port", 5099))
        self._relay_idle_s = float(parameter("relay_idle_s", 30.0))
        self._dry_run = bool(parameter("dry_run", False))
        loaded = load_config(config)
        self._allow_real = loaded.robot.allow_real
        self._max_step_deg = load_profile(loaded.profile).step["max_step_deg"]
        self._relay_source = relay_source()
        self._answers = OrderedDict()         # request_id → (success, reason)
        self._server = ActionServer(
            node, StandBox, contract.name("stand_box", arm=node.arm_id),
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            handle_accepted_callback=node._on_accepted,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=callback_group)
        robot = "가짜 로봇" if self._dry_run else "실물" if self._allow_real else "실물 금지: 모두 NOT_READY"
        self._log.info(f"stand_box_enabled=true: 상자 세우기를 받습니다 ({robot}, 설정 {config})")

    def destroy(self):
        self._server.destroy()

    def _execute(self, handle):
        node, request = self._node, handle.request
        job = node._job(handle)
        with node._lock:
            known = self._answers.get(request.request_id) if request.request_id else None
        if known is not None:                     # 같은 번호는 다시 실행하지 않고 처음 답 (IR-20 · IR-21)
            return self._finish(handle, *known)
        problem = node._begin(job, request.order_id)
        if problem is not None:
            self._log.warning(f"세우기 시작 안 함: {problem}")
            # 도는 중인 목표와 번호가 같을 수 있으므로 NOT_READY는 적지 않는다.
            if problem != NOT_READY:
                self._remember(request.request_id, (False, problem))
            return self._finish(handle, False, problem)

        reason, moved, relay = ARM_FAULT, False, None
        try:
            node._set_state(ArmState.STATE_PICKING)   # 세우기 전용 상태는 contract에 아직 없음 (R-2)
            if self._dry_run or self._allow_real:
                relay = self._new_relay()
                started = relay.start(lambda: node._should_stop(job))
            else:
                self._log.error("설정의 robot.allow_real이 false라 실물 중계를 켜지 않습니다")
                started = None
            if started == READY:
                moved = True                     # 결과를 받기 전에 예외가 나면 움직였다고 본다
                result = self._client.run(
                    self._client.worker_command(self._python, self._config, relay=relay.address),
                    lambda event: self._feedback(handle, event),
                    lambda: node._should_stop(job), self._timeout_s, on_log=self._log.warning)
                self._log.info(f"stand_box 결과: {result}")
                moved = result["moved"]
                if result["stopped"]:
                    reason = node._stop_reason(job) or REASON_CANCELED
                else:
                    reason = REASONS.get(result["reason"], result["reason"])
            elif started == STOPPED:
                reason = node._stop_reason(job) or REASON_CANCELED
            else:
                reason = NOT_READY
            if moved:
                # 세우기는 끝난 뒤 팔을 상자 옆에 그대로 둔다. 사람이 치우기 전에 교환이 시작되면 상자를 치므로 ERROR로 둔다.
                self._log.warning("팔이 상자 옆에 있습니다. 팔을 홈으로 옮긴 뒤 락 해제 → 잠금으로 푸세요")
        except Exception as exc:
            self._log.error(f"세우기 실행 중 예외: {exc!r}")
        finally:
            # 세우기가 어떻게 끝났든 중계가 "팔이 섰다"고 답하고 끝나야 안전한 끝이다. 아니면 사람이 볼 때까지 ERROR.
            job.maybe_moving = not self._close(relay)
            with node._lock:                      # 답을 적기 전에 같은 번호가 다시 시작되지 않게 함께 한다
                reason = node._end(job, reason, fault=moved)
                self._remember(request.request_id, (not reason, reason))
        return self._finish(handle, not reason, reason)

    def _new_relay(self):
        node = self._node
        params = {"port": node.robot_port, "baud": node.robot_baud, "lock_file": node.arm_lock_file}
        return Relay(self._relay_source, node.robot_host, self._relay_python, params,
                     self._relay_port, self._max_step_deg, self._dry_run, self._relay_idle_s, self._log)

    def _close(self, relay) -> bool:
        try:
            return relay is None or relay.close()
        except Exception as exc:
            self._log.error(f"중계를 끄는 중 예외: {exc!r}")
            return False

    def _remember(self, request_id, answer):
        if not request_id:
            return
        with self._node._lock:
            self._answers[request_id] = answer
            while len(self._answers) > REMEMBERED_GOALS:
                self._answers.popitem(last=False)

    def _finish(self, handle, success, reason):
        self._node._finish(handle, success, reason)
        return StandBox.Result(success=success, reason=reason)

    @staticmethod
    def _feedback(handle, event):
        if event["event"] == "phase":
            handle.publish_feedback(StandBox.Feedback(phase=event["phase"]))
