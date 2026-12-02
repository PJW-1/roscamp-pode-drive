# ---- 관리 명령 접수 · 읽기 (설계 4.1 · 4.2 ①, ROS 의존 없음) ----
import uuid
from dataclasses import dataclass

import psycopg
from psycopg.errors import UniqueViolation
from psycopg.types.json import Jsonb

from service_bridge.core.types import PlaceError


@dataclass(frozen=True)
class CommandSpec:
    srv: str            # "TripCommand" · "RobotCommand" (fleet_interfaces/srv 이름)
    target_field: str   # "trip_id" · "robot_id"
    action: str         # admin_action.action


# 이번에 여는 명령 (설계 4.1 명령 표). contract 키와 같은 이름
COMMANDS: dict[str, CommandSpec] = {
    "force_partial": CommandSpec("TripCommand", "trip_id", "FORCE_PARTIAL"),
    "fault_resolved": CommandSpec("RobotCommand", "robot_id", "FAULT_RESOLVED"),
}
# contract placeholders.arm. core는 contract를 읽지 않으므로 시험이 같음을 지킨다.
# fleet의 fault_resolved 대상은 arm_left · arm_right뿐이고 arm_ship은 fleet이 거절한다(판단은 fleet 몫, IR-60)
ARMS = frozenset({"arm_left", "arm_right", "arm_ship"})
ADMIN_ROLES = frozenset({"ADMIN", "DEV"})

_COMMAND_OF_ACTION = {spec.action: name for name, spec in COMMANDS.items()}
_COLUMNS = ("request_id, action, account_id, trip_id, robot_id, result, result_detail, "
            "final_result")


@dataclass(frozen=True)
class AdminCommandIn:
    command: str
    request_id: str          # = Idempotency-Key
    account_id: int
    target: str              # trip_id 또는 robot_id
    via: str = "button"      # button · script
    confirm: dict | None = None


@dataclass(frozen=True)
class AdminCommandView:
    request_id: str
    command: str
    target: str
    result: str              # SENT · ACCEPTED · REJECTED
    reason: str              # result_detail, 없으면 ""
    final_result: str | None
    trip_status: str | None = None
    replayed: bool = False   # 같은 키로 다시 온 요청(아무것도 쓰지 않음)

    def body(self) -> dict:
        return {"request_id": self.request_id, "command": self.command, "target": self.target,
                "result": self.result, "reason": self.reason, "final_result": self.final_result}

    def get_body(self) -> dict:
        return {**self.body(), "trip_status": self.trip_status}


class _KeyRace(Exception):
    """다른 접수가 같은 키를 먼저 커밋했다 (admin_action_request_id_key 충돌)."""


def check_key(key: str | None) -> PlaceError | None:
    try:
        uuid.UUID(key or "")
    except ValueError:
        return PlaceError(400, "BAD_REQUEST", "Idempotency-Key가 없거나 UUID가 아님")
    return None


def _view_of(row: tuple, trip_status: str | None, replayed: bool) -> tuple[AdminCommandView, str]:
    request_id, action, _account, trip_id, robot_id, result, detail, final = row
    command = _COMMAND_OF_ACTION[action]
    target = trip_id if COMMANDS[command].target_field == "trip_id" else robot_id
    return AdminCommandView(request_id, command, target, result, detail or "", final,
                            trip_status, replayed), action


def place_command(conn: psycopg.Connection, req: AdminCommandIn) -> AdminCommandView | PlaceError:
    """관리 명령 하나를 접수한다(admin_action 행 SENT). 트랜잭션은 여기서 연다.

    잠금 대기 초과 예외는 그대로 올린다(웹이 503 BUSY로 바꿈). 역할은 보지 않는다(웹 몫).
    """
    try:
        with conn.transaction():
            return _place(conn, req)
    except _KeyRace:
        # 같은 키가 동시에 들어옴: 먼저 커밋된 쪽을 새 트랜잭션에서 읽어 답한다
        with conn.transaction():
            return _replay_or_conflict(conn, req)


def _place(conn: psycopg.Connection, req: AdminCommandIn) -> AdminCommandView | PlaceError:
    found = _replay_or_conflict(conn, req)
    if found is not None:
        return found
    spec = COMMANDS[req.command]
    order_id = trip_id = robot_id = None
    if spec.target_field == "trip_id":
        row = conn.execute("SELECT order_id, robot_id FROM trip WHERE trip_id = %s",
                           (req.target,)).fetchone()
        if row is None:
            return PlaceError(404, "UNKNOWN_TRIP", "모르는 운반 건")
        order_id, robot_id = row
        trip_id = req.target
    else:
        if req.target not in ARMS:
            return PlaceError(404, "UNKNOWN_ROBOT", "팔 이름이 아님")
        robot_id = req.target
    try:
        with conn.transaction():  # SAVEPOINT: 충돌해도 바깥 트랜잭션은 산다
            conn.execute(
                "INSERT INTO admin_action (account_id, action, order_id, trip_id, robot_id, "
                "request_id, result, payload) VALUES (%s, %s, %s, %s, %s, %s, 'SENT', %s)",
                (req.account_id, spec.action, order_id, trip_id, robot_id, req.request_id,
                 Jsonb({"via": req.via, "confirm": req.confirm})))
    except UniqueViolation as e:
        if e.diag.constraint_name == "admin_action_request_id_key":
            raise _KeyRace() from e
        raise
    return AdminCommandView(req.request_id, req.command, req.target, "SENT", "", None)


def _replay_or_conflict(conn: psycopg.Connection,
                        req: AdminCommandIn) -> AdminCommandView | PlaceError | None:
    row = conn.execute(f"SELECT {_COLUMNS} FROM admin_action WHERE request_id = %s",
                       (req.request_id,)).fetchone()
    if row is None:
        return None
    view, action = _view_of(row, None, True)
    # via · confirm은 비교하지 않는다
    if (action != COMMANDS[req.command].action or row[2] != req.account_id
            or view.target != req.target):
        return PlaceError(409, "IDEMPOTENCY_CONFLICT", "같은 키로 다른 본문이 왔음")
    return view


def read_command(conn: psycopg.Connection, request_id: str) -> AdminCommandView | None:
    row = conn.execute(f"SELECT {_COLUMNS} FROM admin_action WHERE request_id = %s",
                       (request_id,)).fetchone()
    if row is None:
        return None
    status = None
    if row[3] is not None:
        r = conn.execute("SELECT status FROM trip WHERE trip_id = %s", (row[3],)).fetchone()
        status = r[0] if r else None
    return _view_of(row, status, False)[0]
