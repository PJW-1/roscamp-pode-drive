"""마감 시작 · 취소와 작업 모드 복원 (7회차 C-13 C-1a · C-1c)."""
import threading
import time
import uuid

import pytest
from service_bridge.core.close import CloseOk, cancel_close, start_close
from service_bridge.core.run_mode import read_run_mode, set_run_mode
from service_bridge.core.types import PlaceError


@pytest.fixture
def admin(seeded):
    return seeded["accounts"]["admin"]


def _key() -> str:
    return str(uuid.uuid4())


def _actions(conn):
    return conn.execute("SELECT action_id, action, request_id, payload FROM admin_action "
                        "ORDER BY action_id").fetchall()


def _set_mode(conn, mode):
    conn.execute("UPDATE run_state SET run_mode = %s", (mode,))


def test_start_pauses_and_records(conn, admin):
    key = _key()
    out = start_close(conn, admin, key, switching=False)
    assert isinstance(out, CloseOk) and (out.status, out.run_mode, out.replayed) == (
        "IN_PROGRESS", "PAUSE", False)
    assert read_run_mode(conn) == "PAUSE"
    assert conn.execute("SELECT status, started_by, close_kind FROM stock_close").fetchall() == [
        ("IN_PROGRESS", admin, "MANUAL")]
    rows = _actions(conn)
    assert [r[1] for r in rows] == ["SERVICE_PAUSE", "CLOSE_START"]
    assert rows[0][2] is None and rows[0][3] == {"from": "RUN", "to": "PAUSE", "via": "close"}
    assert rows[1][2] == key and rows[1][3] == {"run_mode_before": "RUN"}
    assert conn.execute("SELECT close_id, result FROM admin_action ORDER BY action_id").fetchall() == [
        (out.close_id, "LOCAL"), (out.close_id, "LOCAL")]


def test_start_from_paused_writes_one_row(conn, admin):
    _set_mode(conn, "PAUSE")
    out = start_close(conn, admin, _key(), switching=False)
    assert isinstance(out, CloseOk)
    rows = _actions(conn)
    assert [r[1] for r in rows] == ["CLOSE_START"]
    assert rows[0][3] == {"run_mode_before": "PAUSE"}


def test_start_while_open_is_409_closing(conn, admin):
    assert isinstance(start_close(conn, admin, _key(), switching=False), CloseOk)
    n = len(_actions(conn))
    out = start_close(conn, admin, _key(), switching=False)
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "CLOSING")
    assert len(_actions(conn)) == n
    assert conn.execute("SELECT count(*) FROM stock_close").fetchone()[0] == 1


def test_start_while_switching_is_close_blocked(conn, admin):
    out = start_close(conn, admin, _key(), switching=True)
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "CLOSE_BLOCKED")
    assert out.detail["reasons"] == [{"code": "MODE_SWITCHING"}]
    assert _actions(conn) == []
    assert read_run_mode(conn) == "RUN"
    assert conn.execute("SELECT count(*) FROM stock_close").fetchone()[0] == 0


def test_start_replay_same_key(conn, admin):
    key = _key()
    first = start_close(conn, admin, key, switching=False)
    n = len(_actions(conn))
    again = start_close(conn, admin, key, switching=False)
    assert again == CloseOk(first.close_id, "IN_PROGRESS", "PAUSE", replayed=True)
    assert len(_actions(conn)) == n
    # 다른 행동의 키로 시작하면 충돌
    cancel_key = _key()
    assert isinstance(cancel_close(conn, first.close_id, admin, cancel_key, None), CloseOk)
    clash = start_close(conn, admin, cancel_key, switching=False)
    assert isinstance(clash, PlaceError) and clash.code == "IDEMPOTENCY_CONFLICT"


def test_cancel_restores_run(conn, admin):
    started = start_close(conn, admin, _key(), switching=False)
    key = _key()
    out = cancel_close(conn, started.close_id, admin, key, "그만")
    assert out == CloseOk(started.close_id, "CANCELLED", "RUN")
    assert read_run_mode(conn) == "RUN"
    rows = _actions(conn)
    assert [r[1] for r in rows] == ["SERVICE_PAUSE", "CLOSE_START", "SERVICE_RESUME", "CLOSE_CANCEL"]
    assert rows[2][0] < rows[3][0]
    assert rows[3][2] == key
    assert rows[3][3] == {"run_mode_before": "RUN", "run_mode_after": "RUN"}
    assert conn.execute("SELECT status, finished_by, finished_at IS NOT NULL, release_acked_at, note "
                        "FROM stock_close").fetchone() == ("CANCELLED", admin, True, None, "그만")
    # 같은 키 다시: 처음 답
    again = cancel_close(conn, started.close_id, admin, key, "그만")
    assert again == CloseOk(started.close_id, "CANCELLED", "RUN", replayed=True)
    assert len(_actions(conn)) == 4


def test_cancel_keeps_counts_and_stock(conn, admin, seeded):
    started = start_close(conn, admin, _key(), switching=False)
    pid = next(iter(seeded["products"].values()))
    with conn.transaction():
        conn.execute("SELECT pg_advisory_xact_lock(7001)")
        conn.execute("UPDATE stock_close SET hold_acked_at = now() - interval '1 minute', "
                     "counting_started_at = now() WHERE close_id = %s", (started.close_id,))
        conn.execute("INSERT INTO stock_count (close_id, product_id, counted_qty, reason, account_id, "
                     "updated_at) VALUES (%s, %s, 3, 'COUNT_DIFF', %s, now())",
                     (started.close_id, pid, admin))
    snap = (conn.execute("SELECT product_id, counted_qty, book_qty, reason FROM stock_count").fetchall(),
            conn.execute("SELECT count(*) FROM stock_count_history").fetchone()[0],
            conn.execute("SELECT product_id, stock_qty FROM product ORDER BY 1").fetchall())
    assert snap[0]
    out = cancel_close(conn, started.close_id, admin, _key(), None)
    assert isinstance(out, CloseOk)
    assert (conn.execute("SELECT product_id, counted_qty, book_qty, reason FROM stock_count").fetchall(),
            conn.execute("SELECT count(*) FROM stock_count_history").fetchone()[0],
            conn.execute("SELECT product_id, stock_qty FROM product ORDER BY 1").fetchall()) == snap
    assert conn.execute("SELECT count(*) FROM stock_ledger WHERE entry_type = 'CLOSE_ADJUST'"
                        ).fetchone()[0] == 0


def test_cancel_from_paused_acks_release_now(conn, admin):
    _set_mode(conn, "PAUSE")
    started = start_close(conn, admin, _key(), switching=False)
    out = cancel_close(conn, started.close_id, admin, _key(), None)
    assert out == CloseOk(started.close_id, "CANCELLED", "PAUSE")
    assert read_run_mode(conn) == "PAUSE"
    assert conn.execute("SELECT release_acked_at IS NOT NULL FROM stock_close").fetchone()[0]
    rows = _actions(conn)
    assert [r[1] for r in rows] == ["CLOSE_START", "CLOSE_CANCEL"]
    assert rows[1][3] == {"run_mode_before": "PAUSE", "run_mode_after": "PAUSE"}


def test_cancel_unknown_and_finished_and_ops_resume(conn, admin):
    out = cancel_close(conn, 999, admin, _key(), None)
    assert isinstance(out, PlaceError) and (out.status, out.code) == (404, "UNKNOWN_CLOSE")
    started = start_close(conn, admin, _key(), switching=False)
    assert isinstance(cancel_close(conn, started.close_id, admin, _key(), None), CloseOk)
    n = len(_actions(conn))
    out = cancel_close(conn, started.close_id, admin, _key(), None)
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "CLOSE_STATE")
    assert out.detail == {"phase": "CANCELLED", "close_kind": "MANUAL"}
    assert len(_actions(conn)) == n


@pytest.mark.parametrize("acked,counting,phase", [
    (False, False, "WAIT_HOLD"), (True, False, "WAITING"), (True, True, "COUNTING")])
def test_cancel_non_manual_is_close_state(conn, admin, acked, counting, phase):
    with conn.transaction():
        conn.execute("SELECT pg_advisory_xact_lock(7001)")
        ops = conn.execute("INSERT INTO stock_close (close_kind, started_by) VALUES ('OPS_RESUME', NULL) "
                           "RETURNING close_id").fetchone()[0]
        if acked:
            conn.execute("UPDATE stock_close SET hold_acked_at = now() WHERE close_id = %s", (ops,))
        if counting:
            conn.execute("UPDATE stock_close SET counting_started_at = now() WHERE close_id = %s", (ops,))
    out = cancel_close(conn, ops, admin, _key(), None)
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "CLOSE_STATE")
    assert out.detail == {"phase": phase, "close_kind": "OPS_RESUME"}
    assert _actions(conn) == []
    assert conn.execute("SELECT status FROM stock_close").fetchone()[0] == "IN_PROGRESS"
    assert read_run_mode(conn) == "RUN"


def _wait_lock_waiters(conn, n, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        got = conn.execute("SELECT count(*) FROM pg_stat_activity WHERE datname = current_database() "
                           "AND wait_event_type = 'Lock'").fetchone()[0]
        if got >= n:
            return
        time.sleep(0.02)
    raise AssertionError("잠금 대기가 생기지 않음")


def _run(fn, out):
    def go():
        try:
            out.append(fn())
        except Exception as e:  # noqa: BLE001  스레드 예외는 본 스레드에서 확인
            out.append(e)
    t = threading.Thread(target=go)
    t.start()
    return t


def test_run_mode_api_vs_start_race(conn, conn_factory, admin):
    # 순서 1: API가 run_state 잠금을 쥔 채 PAUSE로 바꾸고 커밋 → 시작은 그 값을 before로 읽는다
    holder, starter = conn_factory(), conn_factory()
    out: list = []
    with holder.transaction():
        holder.execute("SELECT run_mode FROM run_state WHERE id = 1 FOR UPDATE")
        t = _run(lambda: start_close(starter, admin, _key(), switching=False), out)
        _wait_lock_waiters(conn, 1)
        holder.execute("UPDATE run_state SET run_mode = 'PAUSE'")
    t.join(10)
    assert not t.is_alive() and isinstance(out[0], CloseOk)
    rows = _actions(conn)
    assert [r[1] for r in rows] == ["CLOSE_START"] and rows[0][3] == {"run_mode_before": "PAUSE"}
    assert isinstance(cancel_close(conn, out[0].close_id, admin, _key(), None), CloseOk)

    # 순서 2: 마감 시작이 먼저 run_state 잠금을 기다리고, API는 그 뒤에 줄 선다 → API가 409 CLOSING
    out2: list = []
    out3: list = []
    with holder.transaction():
        holder.execute("SELECT run_mode FROM run_state WHERE id = 1 FOR UPDATE")
        t1 = _run(lambda: start_close(starter, admin, _key(), switching=False), out2)
        _wait_lock_waiters(conn, 1)
        api = conn_factory()
        t2 = _run(lambda: set_run_mode(api, "RUN", admin, _key()), out3)
        _wait_lock_waiters(conn, 2)
    t1.join(10)
    t2.join(10)
    assert not t1.is_alive() and not t2.is_alive()
    assert isinstance(out2[0], CloseOk) and out2[0].run_mode == "PAUSE"
    assert isinstance(out3[0], PlaceError) and (out3[0].status, out3[0].code) == (409, "CLOSING")
    assert read_run_mode(conn) == "PAUSE"
