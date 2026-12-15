# ---- 재고 마감: 시작 · 취소와 작업 모드 복원 (7회차 C-13 C-1a · C-1c, ROS 의존 없음) ----
# 잠금 순서: pg_advisory_xact_lock(7001)(트랜잭션 첫 문장) → stock_close → run_state FOR UPDATE.
# 트리거는 7001 보유만 확인한다(C-4 ②). 마감 상태 검사는 잠금을 얻은 뒤 별도 SELECT로 읽는다(read committed).
# 요청 키는 전이마다 admin_action의 CLOSE_* 한 줄(마지막에 씀)에만 싣는다. 취소 · 확정은 _finish를 함께 쓴다.
from dataclasses import dataclass

import psycopg
from psycopg.errors import UniqueViolation
from psycopg.types.json import Jsonb

from service_bridge.core.run_mode import write_run_mode
from service_bridge.core.types import PlaceError

CLOSE_SETTLE_SEC = 10.0   # 실사 열기는 hold_acked_at + 10초 뒤부터 (fleet report_retry_max_s 10.0, F-49)
_LOCK_KEY = 7001


@dataclass(frozen=True)
class CloseOk:
    close_id: int
    status: str            # IN_PROGRESS · CONFIRMED · CANCELLED
    run_mode: str          # 이 전이 뒤 run_state 값
    replayed: bool = False
    adjusted: tuple[dict, ...] = ()       # 확정만: [{product_id, change_qty}]
    recheck_short: tuple[str, ...] = ()   # 확정만: fn_recheck_rejects() 주문 번호


class _KeyRace(Exception):
    """다른 접수가 같은 키를 먼저 커밋했다 (admin_action_request_id_key 충돌)."""


def start_close(conn: psycopg.Connection, account_id: int, key: str, *,
                switching: bool) -> CloseOk | PlaceError:
    """마감을 시작한다: 작업 모드를 PAUSE로 걸고 시작 전 값을 CLOSE_START payload에 남긴다.

    트랜잭션은 여기서 연다. 잠금 대기 초과 예외는 그대로 올린다(웹이 503 BUSY로 바꿈).
    switching은 모드 전환이 진행 중인가(웹이 current_switch() is not None을 넘김).
    """
    return _transition(conn, lambda: _start(conn, account_id, key, switching), "CLOSE_START",
                       account_id, key, None)


def cancel_close(conn: psycopg.Connection, close_id: int, account_id: int, key: str,
                 note: str | None) -> CloseOk | PlaceError:
    """진행 중인 마감을 취소하고 작업 모드를 시작 전 값으로 되돌린다. 실사 · 재고는 건드리지 않는다."""
    return _transition(conn, lambda: _cancel(conn, close_id, account_id, key, note),
                       "CLOSE_CANCEL", account_id, key, close_id)


def _transition(conn: psycopg.Connection, run, action: str, account_id: int, key: str,
                close_id: int | None) -> CloseOk | PlaceError:
    try:
        with conn.transaction():
            return run()
    except _KeyRace:
        # 같은 키가 동시에 들어옴: 먼저 커밋된 쪽을 새 트랜잭션에서 읽어 처음 답을 낸다
        with conn.transaction():
            found = replay_or_conflict(conn, action, account_id, key, close_id)
        return found if found is not None else PlaceError(
            409, "IDEMPOTENCY_CONFLICT", "같은 키로 다른 본문이 왔음")


def _lock_7001(conn: psycopg.Connection) -> None:
    conn.execute("SELECT pg_advisory_xact_lock(%s)", (_LOCK_KEY,))   # 트랜잭션 첫 문장


def _start(conn: psycopg.Connection, account_id: int, key: str,
           switching: bool) -> CloseOk | PlaceError:
    _lock_7001(conn)
    found = replay_or_conflict(conn, "CLOSE_START", account_id, key, None)
    if found is not None:
        return found     # 같은 키 다시 보냄은 다른 검사보다 먼저: 처음 답을 그대로 낸다
    if switching:
        return PlaceError(409, "CLOSE_BLOCKED", "모드 전환 중에는 마감을 시작할 수 없음",
                          {"reasons": [{"code": "MODE_SWITCHING"}]})
    if conn.execute("SELECT 1 FROM stock_close WHERE status = 'IN_PROGRESS'").fetchone():
        return PlaceError(409, "CLOSING", "이미 진행 중인 마감이 있음")
    # run_state 잠금은 stock_close 검사 뒤: 작업 모드 API(run_state → stock_close 검사)와 어긋나도
    # 먼저 커밋된 값을 읽고(read committed FOR UPDATE), 그 API는 마감을 보고 409 CLOSING이 된다
    before = conn.execute("SELECT run_mode FROM run_state WHERE id = 1 FOR UPDATE").fetchone()[0]
    close_id = conn.execute(
        "INSERT INTO stock_close (started_by) VALUES (%s) RETURNING close_id",
        (account_id,)).fetchone()[0]
    write_run_mode(conn, "PAUSE", account_id, "close", close_id)
    _write_action(conn, "CLOSE_START", account_id, key, close_id, {"run_mode_before": before})
    return CloseOk(close_id, "IN_PROGRESS", "PAUSE")


def _cancel(conn: psycopg.Connection, close_id: int, account_id: int, key: str,
            note: str | None) -> CloseOk | PlaceError:
    _lock_7001(conn)
    found = replay_or_conflict(conn, "CLOSE_CANCEL", account_id, key, close_id)
    if found is not None:
        return found
    row = conn.execute("SELECT status, close_kind, hold_acked_at, counting_started_at "
                       "FROM stock_close WHERE close_id = %s FOR UPDATE", (close_id,)).fetchone()
    if row is None:
        return PlaceError(404, "UNKNOWN_CLOSE", "없는 마감 번호")
    status, kind, hold_acked_at, counting_started_at = row
    if status != "IN_PROGRESS":
        return PlaceError(409, "CLOSE_STATE", "이미 끝난 마감", {"phase": status, "close_kind": kind})
    if kind != "MANUAL":   # 마감 API는 MANUAL만 다룬다(TEST_ENTRY · OPS_RESUME은 C-13b)
        return PlaceError(409, "CLOSE_STATE", "이 마감은 여기서 취소할 수 없음",
                          {"phase": close_phase(status, hold_acked_at, counting_started_at),
                           "close_kind": kind})
    return _finish(conn, close_id, account_id, key, "CANCELLED", note)


def close_phase(status: str, hold_acked_at, counting_started_at) -> str:
    """마감 단계 다섯 값: WAIT_HOLD · WAITING · COUNTING(진행 중), CONFIRMED · CANCELLED(끝남)."""
    if status != "IN_PROGRESS":
        return status
    if hold_acked_at is None:
        return "WAIT_HOLD"
    return "COUNTING" if counting_started_at is not None else "WAITING"


def _finish(conn: psycopg.Connection, close_id: int, account_id: int, key: str, status: str,
            note: str | None, extra_payload: dict | None = None) -> CloseOk | PlaceError:
    """취소 · 확정의 공통 꼬리.

    전제: 7001 배타를 쥐고, stock_close 행을 FOR UPDATE로 먼저 잡은 트랜잭션 안(잠금 순서 7001 → stock_close → run_state).

    작업 모드를 시작 전 값으로 되돌리고(SERVICE_RESUME 줄이 먼저 생김) stock_close를 한 번에 갱신한 뒤
    admin_action CLOSE_CONFIRM | CLOSE_CANCEL을 마지막에 쓴다(Task 7의 줄 번호 비교가 이 순서에 기댄다).
    payload run_mode_before = CLOSE_START의 run_mode_before(마감 시작 전 모드), run_mode_after = 끝낸 뒤 run_state 값.
    """
    conn.execute("SELECT 1 FROM run_state WHERE id = 1 FOR UPDATE")
    start = conn.execute(
        "SELECT payload->>'run_mode_before' FROM admin_action "
        "WHERE close_id = %s AND action = 'CLOSE_START'", (close_id,)).fetchone()
    if start is None or not start[0]:   # MANUAL 마감은 늘 시작 줄이 있다(API로는 닿지 않음)
        raise RuntimeError(f"CLOSE_START 줄이 없는 마감: {close_id}")
    restore = start[0]
    write_run_mode(conn, restore, account_id, "close", close_id)
    conn.execute(
        "UPDATE stock_close SET status = %s, finished_at = now(), finished_by = %s, note = %s, "
        "release_acked_at = CASE WHEN %s = 'PAUSE' THEN now() ELSE release_acked_at END "
        "WHERE close_id = %s", (status, account_id, note, restore, close_id))
    action = "CLOSE_CONFIRM" if status == "CONFIRMED" else "CLOSE_CANCEL"
    payload = {"run_mode_before": restore, "run_mode_after": restore, **(extra_payload or {})}
    _write_action(conn, action, account_id, key, close_id, payload)
    return CloseOk(close_id, status, restore,
                   adjusted=tuple((extra_payload or {}).get("adjusted", ())),
                   recheck_short=tuple((extra_payload or {}).get("recheck_short", ())))


def _write_action(conn: psycopg.Connection, action: str, account_id: int, key: str,
                  close_id: int, payload: dict) -> None:
    try:
        with conn.transaction():  # SAVEPOINT: 충돌해도 바깥 트랜잭션은 산다
            conn.execute(
                "INSERT INTO admin_action (account_id, action, close_id, request_id, result, payload) "
                "VALUES (%s, %s, %s, %s, 'LOCAL', %s)",
                (account_id, action, close_id, key, Jsonb(payload)))
    except UniqueViolation as e:
        if e.diag.constraint_name == "admin_action_request_id_key":
            raise _KeyRace() from e
        raise


def replay_or_conflict(conn: psycopg.Connection, action: str, account_id: int, key: str,
                       close_id: int | None) -> CloseOk | PlaceError | None:
    """같은 키가 이미 있으면 처음 답(replayed=True) 또는 409 IDEMPOTENCY_CONFLICT. 없으면 None."""
    row = conn.execute("SELECT action, account_id, close_id, payload FROM admin_action "
                       "WHERE request_id = %s", (key,)).fetchone()
    if row is None:
        return None
    found_action, found_account, found_close, payload = row
    if (found_action != action or found_account != account_id
            or (close_id is not None and found_close != close_id)):
        return PlaceError(409, "IDEMPOTENCY_CONFLICT", "같은 키로 다른 본문이 왔음")
    if action == "CLOSE_START":
        return CloseOk(found_close, "IN_PROGRESS", "PAUSE", replayed=True)
    status = "CONFIRMED" if action == "CLOSE_CONFIRM" else "CANCELLED"
    return CloseOk(found_close, status, payload["run_mode_after"], replayed=True,
                   adjusted=tuple(payload.get("adjusted", ())),
                   recheck_short=tuple(payload.get("recheck_short", ())))
