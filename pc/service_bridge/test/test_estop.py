"""비상정지 상태 · 기록 core/estop.py (7회차 ES-04 4-1). ROS 없음."""
import uuid

import psycopg
import pytest
import service_bridge.core.run_mode as run_mode_mod
from conftest import admin_action_count as _rows
from service_bridge.core.estop import UNKNOWN, EStopState, EStopView, record_estop
from service_bridge.core.run_mode import read_run_mode

A = EStopView(True, "ADMIN", (100, 1))
B = EStopView(True, "TABLET", (200, 2))


def test_first_stop_writes_pause_and_one_estop_row(pool, conn, seeded):
    with pool.connection() as c:
        assert record_estop(c, A) is True
    assert read_run_mode(conn) == "PAUSE"
    assert (_rows(conn, "SERVICE_PAUSE", "estop"), _rows(conn, "ESTOP")) == (1, 1)
    row = conn.execute("select account_id, request_id, result, payload from admin_action "
                       "where action='ESTOP'").fetchone()
    assert row == (None, None, "LOCAL", {"source": "ADMIN", "stamp": {"sec": 100, "nanosec": 1}})


def test_estop_audit_row_per_transition(pool, conn, seeded):
    admin = seeded["accounts"]["admin"]
    for _ in range(3):                      # 같은 stamp 매초 · 재시작 뒤 다시 받음
        with pool.connection() as c:
            record_estop(c, A)
    assert _rows(conn, "ESTOP") == 1
    with pool.connection() as c:            # 해제 뒤 RUN, 새 정지
        run_mode_mod.set_run_mode(c, "RUN", admin, str(uuid.uuid4()), estop=lambda: False)
    with pool.connection() as c:
        record_estop(c, B)
    assert _rows(conn, "ESTOP") == 2 and _rows(conn, "SERVICE_PAUSE", "estop") == 2


def test_already_paused_writes_no_service_pause(pool, conn, seeded):
    conn.execute("update run_state set run_mode = 'PAUSE'")
    with pool.connection() as c:
        record_estop(c, A)
    assert (_rows(conn, "SERVICE_PAUSE", "estop"), _rows(conn, "ESTOP")) == (0, 1)


@pytest.mark.parametrize("view", [UNKNOWN, EStopView(False, "ADMIN", (5, 0))])
def test_unknown_writes_nothing(pool, conn, seeded, view):
    with pool.connection() as c:
        assert record_estop(c, view) is False
    assert read_run_mode(conn) == "RUN" and _rows(conn, "ESTOP") == 0


def test_record_estop_commits_before_returning(pool, conn, seeded):
    with pool.connection() as c:
        record_estop(c, A)
        assert c.info.transaction_status == psycopg.pq.TransactionStatus.IDLE   # 열린 트랜잭션 없음
        assert _rows(conn, "ESTOP") == 1                                       # 다른 연결에서 이미 보임


def test_state_put_counts_changes_only():
    st = EStopState()
    assert st.get() == UNKNOWN and st.version == 0
    assert st.put(A) is True and st.put(A) is False and st.version == 1
    assert st.active() is True and st.get().body() == {
        "active": True, "source": "ADMIN", "stamp": {"sec": 100, "nanosec": 1}}
    assert UNKNOWN.body() == {"active": None, "source": "", "stamp": None}
