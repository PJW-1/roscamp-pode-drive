"""가짜 로봇 쪽 관리 명령 서버: set_lock · force · charge_end · fault_resolved · set_pause (IR-21 · IR-61).

pode_fsm.admin.AdminState(강제 입력 포함)에 팔 락과 장애 처리 완료를 더한다.
최근 32건의 request_id를 60초 기억하고 같은 답을 준다. mount()로 Pode든 팔이든 어느 노드에나 붙인다.
keys를 주면 강제 입력은 그 표의 키 · 값만 받는다(요청서 2-1 · 2-2, RQ-F4).
"""
from __future__ import annotations

import time
from collections.abc import Callable

from fleet_interfaces.msg import ArmState
from fleet_interfaces.srv import ForceInput, RobotCommand, SetLock, SetPause
from pode_fsm.admin import (
    FORCE_CLEAR,
    FORCE_CONDITION,
    FORCE_STATE,
    MODE_MISMATCH,
    MODES,
    NOT_FOUND,
    NOT_TEST_MODE,
    TEST_MODE,
    UNKNOWN_TARGET,
    AdminState,
    Reply,
)

HOLDING_ITEM = "HOLDING_ITEM"
# 계약 request_rejected 코드: 고장 중인 팔 · 락이 풀린 팔
NOT_READY = "NOT_READY"
LOCK_RELEASED = "LOCK_RELEASED"
# 관제가 멈춘 팔로 보는 상태(fleet_manager ARM_STOPPED와 같다)
ARM_STOPPED = (ArmState.STATE_IDLE, ArmState.STATE_PAUSED, ArmState.STATE_ERROR)
NAV_FAIL = "nav_fail"
ERROR = "ERROR"
SWAP_FAIL = "swap_fail"
SWAP_STEPS = ("TAKE_FULL", "PUT_EMPTY")


def _count(value: str) -> bool:
    return value.isascii() and value.isdigit() and int(value) >= 1


def any_value(_value: str) -> bool:
    return True


# ---- 강제 입력 키 표: key -> (kind, 값 검사) ----
PODE_KEYS = {NAV_FAIL: (FORCE_CONDITION, _count), ERROR: (FORCE_STATE, any_value)}
PAIR_ARM_KEYS = {ERROR: (FORCE_STATE, any_value)}
SHIP_ARM_KEYS = {SWAP_FAIL: (FORCE_CONDITION, lambda v: v in SWAP_STEPS)}


class FakeAdmin(AdminState):
    def __init__(self, robot_id: str, boot_id: str, keys: dict | None = None,
                 testing: Callable[[], bool] | None = None,
                 on_force: Callable[[str, str, str], None] | None = None):
        super().__init__(robot_id, boot_id)
        self.keys = keys  # None이면 kind만 본다(옛 동작)
        self._testing = testing  # 시험 모드 판단을 바꾼다(양팔: 두 팔 모두 TEST)
        self._on_force = on_force  # 받은 강제 값 반영: (kind, key, value)

    def reboot(self, boot_id: str) -> None:
        """프로세스 재시작: 락 · 모드 · 강제 값 · 요청 기억이 켜질 때 값으로 돌아간다.

        강제 값 사전은 비우기만 한다. 두 admin이 한 사전을 나눠 쓰면
        재시작 뒤에도 나눠 쓴다.
        """
        shared = self.forced_values
        AdminState.__init__(self, self.robot_id, boot_id)
        shared.clear()
        self.forced_values = shared

    def set_mode(self, request_id: str, mode: str, now: float) -> Reply:
        """NORMAL로 바뀌면 강제 값을 모두 지운다(C-1). 같은 번호면 다시 지우지 않는다.

        지운 것은 반영 콜백에도 CLEAR(빈 key)로 알린다. 양팔은 다른 팔에 건 양팔 키도 지운다.
        """
        def judge() -> Reply:
            if mode not in MODES:
                return Reply(False, MODE_MISMATCH, f"unknown mode {mode!r}")
            self.mode = mode
            if mode != TEST_MODE:
                self.forced_values.clear()
                if self._on_force is not None:
                    self._on_force(FORCE_CLEAR, "", "")
            return Reply(True)
        return self._once(request_id, now, judge)

    def _judge_keyed(self, robot_id: str, kind: str, key: str, value: str) -> Reply:
        """키 표가 있을 때의 판단 순서: 대상 → 시험 모드 → 키 · 값(요청서 2-1)."""
        if robot_id != self.robot_id:
            return Reply(False, UNKNOWN_TARGET, f"this is {self.robot_id}")
        testing = self._testing() if self._testing else self.mode == TEST_MODE
        if not testing:
            return Reply(False, NOT_TEST_MODE, f"mode is {self.mode}")
        if kind == FORCE_CLEAR:
            if key:
                self.forced_values.pop(key, None)
            else:
                self.forced_values.clear()
        else:
            entry = self.keys.get(key)
            if entry is None or entry[0] != kind or not entry[1](value):
                return Reply(False, NOT_FOUND, f"unknown {kind} {key}={value!r}")
            self.forced_values[key] = value
        if self._on_force is not None:
            self._on_force(kind, key, value)
        return Reply(True)

    def force(self, request_id: str, robot_id: str, kind: str, key: str, value: str,
              now: float) -> Reply:
        if self.keys is None:
            return super().force(request_id, robot_id, kind, key, value, now)
        return self._once(request_id, now,
                          lambda: self._judge_keyed(robot_id, kind, key, value))

    def force_hooked(self, request_id, robot_id, kind, key, value, now,
                     hook: Callable | None = None) -> Reply:
        """강제 입력을 받은 뒤 hook(kind, key, value)이 거절 사유 문자열을 주면 앞 값으로 되돌리고 NOT_FOUND."""
        def judge() -> Reply:
            before = self.forced_values.get(key)
            if self.keys is None:
                reply = AdminState.force(self, "", robot_id, kind, key, value, now)
            else:
                reply = self._judge_keyed(robot_id, kind, key, value)
            if reply.accepted and hook is not None and kind != FORCE_CLEAR:
                err = hook(kind, key, value)
                if err:
                    if before is None:
                        self.forced_values.pop(key, None)
                    else:
                        self.forced_values[key] = before
                    return Reply(False, NOT_FOUND, err)
            return reply
        return self._once(request_id, now, judge)

    def take_nav_fail(self) -> bool:
        """nav_fail이 남았으면 하나 쓰고 True. 0이 되면 키를 지운다."""
        left = int(self.forced_values.get(NAV_FAIL, "0"))
        if left <= 0:
            return False
        if left == 1:
            self.forced_values.pop(NAV_FAIL)
        else:
            self.forced_values[NAV_FAIL] = str(left - 1)
        return True

    def set_pause(self, request_id, paused, now, apply: Callable[[bool], Reply]) -> Reply:
        """팔 멈춤 · 이어 하기. 판단은 노드의 apply가 한다."""
        return self._once(request_id, now, lambda: apply(bool(paused)))

    def set_lock_held(self, request_id, robot_id, locked, confirm_drop, stopped, holding,
                      now) -> Reply:
        """팔: 쥔 상품이 있으면 confirm_drop 없이는 풀지 않는다."""
        if not locked and holding and not confirm_drop and self.lock:
            return self._once(request_id, now, lambda: Reply(
                False, HOLDING_ITEM, "holding an item, confirm_drop first"))
        return self.set_lock(request_id, robot_id, locked, stopped, now)

    def fault_resolved(self, request_id, robot_id, now, clear: Callable | None = None) -> Reply:
        def judge() -> Reply:
            if robot_id != self.robot_id:
                return Reply(False, UNKNOWN_TARGET, f"this is {self.robot_id}")
            if self.keys is not None and ERROR in self.keys and ERROR in self.forced_values:
                # 실물 Phody처럼 강제 ERROR 키가 남아 있으면 풀지 않고 팔 상태도 그대로 둔다(F-25)
                return Reply(False, NOT_READY, "forced ERROR; clear first")
            if clear is not None:
                clear()
            return Reply(True)
        return self._once(request_id, now, judge)


def _answer(response, request_id, reply: Reply):
    response.accepted, response.reason = reply.accepted, reply.reason
    response.request_id, response.detail = request_id, reply.detail
    return response


def mount(node, contract, admin: FakeAdmin, lock, group, stopped: Callable[[], bool],
          battery: Callable[[], float] | None = None, holding: Callable[[], bool] | None = None,
          on_fault_resolved: Callable[[], None] | None = None,
          on_force: Callable[[str, str, str], str] | None = None,
          on_unlock: Callable[[], None] | None = None,
          set_pause: Callable[[bool], Reply] | None = None) -> list:
    """admin.robot_id 이름으로 계약의 로봇 쪽 관리 서버를 연다. 만든 서비스를 돌려준다.

    콜백은 모두 lock 안에서 불린다. on_force는 시험 훅으로 거절 사유를 준다(빈 값이면 받음),
    on_unlock은 set_lock으로 락이 실제로 풀렸을 때 불린다.
    """
    rid = admin.robot_id

    def instances(key, field):
        entry = contract.entries[key]
        return entry.instances.get(field, contract.placeholders.get(field, []))

    def on_set_lock(request, response):
        with lock:
            was = admin.lock
            reply = admin.set_lock_held(request.request_id, request.robot_id, request.locked,
                                        request.confirm_drop, stopped(),
                                        bool(holding and holding()), time.monotonic())
            if on_unlock is not None and was and not admin.lock:
                on_unlock()
        return _answer(response, request.request_id, reply)

    def on_set_pause(request, response):
        with lock:
            reply = admin.set_pause(request.request_id, request.paused, time.monotonic(),
                                    set_pause)
        return _answer(response, request.request_id, reply)

    def on_charge_end(request, response):
        with lock:
            reply = admin.charge_end(request.request_id, request.robot_id, float(battery()),
                                     time.monotonic())
        return _answer(response, request.request_id, reply)

    def on_fault(request, response):
        with lock:
            reply = admin.fault_resolved(request.request_id, request.robot_id, time.monotonic(),
                                         on_fault_resolved)
        return _answer(response, request.request_id, reply)

    services = []
    if rid in instances("robot_set_lock", "robot"):
        services.append(node.create_service(
            SetLock, contract.name("robot_set_lock", robot=rid), on_set_lock,
            callback_group=group))
    if rid in instances("robot_force", "robot"):
        services.append(mount_force(node, contract, admin, lock, group, on_force))
    if battery is not None and rid in instances("pode_charge_end", "pode"):
        services.append(node.create_service(
            RobotCommand, contract.name("pode_charge_end", pode=rid), on_charge_end,
            callback_group=group))
    if rid in instances("arm_fault_resolved", "arm"):
        services.append(node.create_service(
            RobotCommand, contract.name("arm_fault_resolved", arm=rid), on_fault,
            callback_group=group))
    if set_pause is not None and rid in instances("arm_set_pause", "arm"):
        services.append(node.create_service(
            SetPause, contract.name("arm_set_pause", arm=rid), on_set_pause,
            callback_group=group))
    return services


def mount_force(node, contract, admin: FakeAdmin, lock, group=None,
                hook: Callable[[str, str, str], str] | None = None):
    """/{robot}/force 서버 하나를 연다. hook은 받은 뒤 거절 사유를 주는 시험 훅이다."""
    def on_force(request, response):
        with lock:
            reply = admin.force_hooked(request.request_id, request.robot_id, request.kind,
                                       request.key, request.value, time.monotonic(), hook)
        return _answer(response, request.request_id, reply)

    return node.create_service(ForceInput, contract.name("robot_force", robot=admin.robot_id),
                               on_force, callback_group=group)
