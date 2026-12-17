# ---- 비상정지 상태 · 기록 (7회차 ES-04, 설계 4-1) ----
# ROS 의존 없음. EStopState는 마지막으로 받은 정지 값(어느 스레드에서나), record_estop은 정지를
# 받았을 때 작업 모드 PAUSE와 admin_action ESTOP 줄을 쓴다.
import threading
from dataclasses import dataclass

import psycopg
from psycopg.types.json import Jsonb

from service_bridge.core.run_mode import write_run_mode


@dataclass(frozen=True)
class EStopView:
    active: bool | None            # None = 모름(아직 못 받았거나 끊김)
    source: str = ""
    stamp: tuple[int, int] | None = None   # (sec, nanosec)

    def stamp_json(self) -> dict | None:
        return None if self.stamp is None else {"sec": self.stamp[0], "nanosec": self.stamp[1]}

    def body(self) -> dict:
        """work_state.estop 모양."""
        return {"active": self.active, "source": self.source, "stamp": self.stamp_json()}


UNKNOWN = EStopView(None)


class EStopState:
    """마지막 정지 값. 잠금 하나로 지키고, 값이 바뀔 때만 version을 올린다."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._view = UNKNOWN
        self.version = 0

    def put(self, view: EStopView) -> bool:
        with self._lock:
            if view == self._view:
                return False
            self._view = view
            self.version += 1
            return True

    def get(self) -> EStopView:
        with self._lock:
            return self._view

    def active(self) -> bool | None:
        return self.get().active


def record_estop_locked(conn: psycopg.Connection, view: EStopView) -> bool:
    """정지를 기록한다: 작업 모드 PAUSE(바뀔 때만 SERVICE_PAUSE 줄)와, 같은 stamp의 ESTOP 줄이
    없을 때만 ESTOP 줄. 줄을 하나라도 썼으면 True.

    부르는 쪽 트랜잭션이 이미 `run_state FOR UPDATE`를 쥔다(여기서 트랜잭션을 열지 않음).
    정지가 아니거나 모르면 아무것도 쓰지 않는다.
    """
    if view.active is not True:
        return False
    wrote = write_run_mode(conn, "PAUSE", None, "estop") != "PAUSE"
    stamp = Jsonb(view.stamp_json())
    found = conn.execute("SELECT 1 FROM admin_action WHERE action = 'ESTOP' "
                         "AND payload->'stamp' = %s::jsonb", (stamp,)).fetchone()
    if found is None:
        conn.execute(
            "INSERT INTO admin_action (account_id, action, request_id, result, payload) "
            "VALUES (NULL, 'ESTOP', NULL, 'LOCAL', %s)",
            (Jsonb({"source": view.source, "stamp": view.stamp_json()}),))
        wrote = True
    return wrote


def record_estop(conn: psycopg.Connection, view: EStopView) -> bool:
    """record_estop_locked를 자기 트랜잭션에서 부른다.

    열린 트랜잭션이 없는 연결(풀에서 막 빌린 것 · autocommit)에서 부른다. 그래야 conn.transaction()이
    savepoint가 아니라 바로 커밋되어, 같은 연결의 다음 일(마감 ACK의 stock_close 갱신)과 잠금이
    이어지지 않는다(마감의 stock_close → run_state와 역순이 생기지 않음).
    """
    if view.active is not True:
        return False
    with conn.transaction():
        conn.execute("SELECT 1 FROM run_state WHERE id = 1 FOR UPDATE")
        return record_estop_locked(conn, view)
