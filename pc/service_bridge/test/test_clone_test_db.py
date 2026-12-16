"""시험 DB 복제 · 정리 도구 시험 (7회차 C-15 TM-07, 설계 3-5).

시험 틀의 t_ DB만 쓴다. 운영 DB(ifp_test) · 시험 모드 DB(ifp_mode_test) 이름은 쓰지 않는다.
"""
import shutil

import psycopg
import pytest
from conftest import _dsn
from service_bridge.core.intake import place_order
from service_bridge.core.types import OrderLine, OrderRequest
from service_bridge.tools import clone_test_db
from service_bridge.tools.clone_test_db import (
    cleanup,
    dump_restore,
    pg_exec_from_env,
    refuse_open_close,
    refuse_same_db,
)
from service_bridge.tools.seed import seed

ENDED = ("SHIPPED", "PARTIAL", "CANCELLED")


def _order(conn, seeded, key, kind="mentos", qty=1):
    req = OrderRequest(seeded["account_id"], (OrderLine(seeded["products"][kind], qty),))
    return place_order(conn, req, key)


def _start_close(conn, admin) -> None:
    """IN_PROGRESS 마감 한 줄. 트리거가 7001 배타 보유를 요구하므로 같은 트랜잭션에서 잠근다."""
    with conn.transaction():
        conn.execute("SELECT pg_advisory_xact_lock(7001)")
        conn.execute("INSERT INTO stock_close (started_by, close_kind) VALUES (%s, 'MANUAL')",
                     (admin,))


# ---- 대상 확인 ----
def test_refuse_same_db(test_db, monkeypatch):
    dsn = _dsn(test_db)
    with psycopg.connect(dsn, autocommit=True) as c:
        seed(c)
    with pytest.raises(SystemExit, match="같은 DB"):
        refuse_same_db(dsn, dsn)
    # main도 지우기 전에 멈춘다(덤프 명령이 불리면 false라 실패 코드가 됨)
    monkeypatch.setenv("IPONIC_DB_DSN", dsn)
    monkeypatch.setenv("IPONIC_DB_DSN_TEST", dsn)
    monkeypatch.setenv("IPONIC_PG_EXEC", "false")
    with pytest.raises(SystemExit, match="같은 DB"):
        clone_test_db.main([])
    with psycopg.connect(dsn, autocommit=True) as c:
        assert c.execute("SELECT count(*) FROM account").fetchone()[0] == 3


def test_refuse_same_db_allows_other_and_missing_target(test_db, test_db2):
    refuse_same_db(_dsn(test_db), _dsn(test_db2))
    # 처음 복제할 때는 대상 DB가 아직 없다
    refuse_same_db(_dsn(test_db), _dsn(f"{test_db}_none"))


def test_refuse_open_close(test_db, test_db2):
    with psycopg.connect(_dsn(test_db), autocommit=True) as c:
        _start_close(c, seed(c)["accounts"]["admin"])
    with pytest.raises(SystemExit, match="마감"):
        refuse_open_close(_dsn(test_db))
    refuse_open_close(_dsn(test_db2))   # 진행 중 마감이 없으면 지나감


# ---- 정리 ----
def test_cleanup_result(conn, seeded):
    trips = {}
    for status in ("RECEIVED", "ASSIGNED", "HELD", "TRANSPORTING", "CANCELLED"):
        res = _order(conn, seeded, f"key-{status}")
        trips[status] = res.trip_ids[0]
        if status != "RECEIVED":
            conn.execute("UPDATE trip SET status = %s, robot_id = 'pode1' WHERE trip_id = %s",
                         (status, res.trip_ids[0]))
            conn.execute("UPDATE orders SET status = %s WHERE order_id = %s",
                         (status, res.order_id))
    conn.execute("DELETE FROM trip_dispatch WHERE trip_id = %s", (trips["CANCELLED"],))
    conn.execute("INSERT INTO alert (level, code, source, message) "
                 "VALUES ('WARN', 'LATE_REPORT', 'service_bridge', '늦은 보고')")
    assert conn.execute("SELECT run_mode FROM run_state").fetchone()[0] == "RUN"
    stock = conn.execute("SELECT product_id, stock_qty FROM product ORDER BY 1").fetchall()

    out = cleanup(conn)

    assert out == {"trips": 4, "orders": 4, "dispatch": 4, "alerts": 1}
    assert conn.execute("SELECT count(*) FROM trip WHERE status <> ALL(%s)",
                        (list(ENDED),)).fetchone()[0] == 0
    assert conn.execute("SELECT count(*) FROM orders WHERE status <> 'CANCELLED'").fetchone()[0] == 0
    assert conn.execute("SELECT count(*) FROM trip_dispatch").fetchone()[0] == 0
    assert conn.execute("SELECT count(*) FROM alert WHERE status = 'OPEN'").fetchone()[0] == 0
    assert conn.execute("SELECT count(*) FROM alert WHERE resolved_at IS NULL").fetchone()[0] == 0
    assert conn.execute("SELECT run_mode FROM run_state").fetchone()[0] == "PAUSE"
    assert conn.execute("SELECT payload->>'via' FROM admin_action "
                        "WHERE action = 'SERVICE_PAUSE'").fetchone()[0] == "clone_test_db"
    assert conn.execute("SELECT product_id, stock_qty FROM product ORDER BY 1").fetchall() == stock
    hist = conn.execute(
        "SELECT trip_id, from_status, reason, actor FROM status_history "
        "WHERE to_status = 'CANCELLED' AND trip_id IS NOT NULL ORDER BY trip_id").fetchall()
    assert sorted(hist) == sorted(
        (trips[s], s, "OPERATOR_ABORT", "SYSTEM")
        for s in ("RECEIVED", "ASSIGNED", "HELD", "TRANSPORTING"))
    # 이미 끝난 건은 건드리지 않는다
    assert all(row[0] != trips["CANCELLED"] for row in hist)


def test_cleanup_twice_changes_nothing(conn, seeded):
    _order(conn, seeded, "key-1")
    cleanup(conn)
    assert cleanup(conn) == {"trips": 0, "orders": 0, "dispatch": 0, "alerts": 0}


# ---- 덤프 · 복원 (컨테이너 안 pg_dump · pg_restore) ----
@pytest.mark.skipif(shutil.which("docker") is None, reason="docker 없음")
def test_dump_restore_copies_accounts_and_stock(test_db, test_db2):
    src, dst = _dsn(test_db), _dsn(test_db2)
    with psycopg.connect(src, autocommit=True) as c:
        seeded = seed(c)
        c.execute("INSERT INTO account (login_id, password_hash, role, name) "
                  "VALUES ('dev1', 'x', 'DEV', '개발')")
        _order(c, seeded, "key-1", qty=2)
        want_accounts = c.execute("SELECT account_id, login_id, role FROM account ORDER BY 1").fetchall()
        want_stock = c.execute("SELECT product_id, stock_qty FROM product ORDER BY 1").fetchall()
    dump_restore(src, dst, pg_exec_from_env())
    with psycopg.connect(dst, autocommit=True) as c:
        assert c.execute("SELECT account_id, login_id, role FROM account ORDER BY 1").fetchall() == want_accounts
        assert c.execute("SELECT product_id, stock_qty FROM product ORDER BY 1").fetchall() == want_stock
        assert c.execute("SELECT count(*) FROM trip").fetchone()[0] == 1
    # 원본은 그대로
    with psycopg.connect(src, autocommit=True) as c:
        assert c.execute("SELECT count(*) FROM account").fetchone()[0] == len(want_accounts)


# ---- 시험 주문 준비 ----
def test_prepare_test_orders_t_prefix_and_pause(test_db, monkeypatch, capsys):
    from service_bridge.tools import prepare_test_orders
    dsn = _dsn(test_db)
    with psycopg.connect(dsn, autocommit=True) as c:
        seeded = seed(c)
        today = c.execute("SELECT to_char(current_date, 'YYYYMMDD')").fetchone()[0]
    monkeypatch.delenv("IPONIC_DB_DSN", raising=False)
    monkeypatch.setenv("IPONIC_DB_DSN_TEST", dsn)
    pid = seeded["products"]["mentos"]
    assert prepare_test_orders.main(
        ["--account", str(seeded["account_id"]), "--items", f"{pid}:1", "--count", "2"]) == 0
    out = capsys.readouterr().out
    assert f"T-{today}-0001-1" in out and f"T-{today}-0002-1" in out
    with psycopg.connect(dsn, autocommit=True) as c:
        assert c.execute("SELECT run_mode FROM run_state").fetchone()[0] == "PAUSE"
        assert c.execute("SELECT count(*) FROM orders WHERE order_id LIKE 'T-%'").fetchone()[0] == 2


def test_dump_restore_failure_exits(test_db, test_db2):
    # 덤프 · 복원 명령이 실패하면 0이 아닌 종료(SystemExit). 대상은 빈 DB로 남는다
    with pytest.raises(SystemExit, match="pg_dump 실패"):
        dump_restore(_dsn(test_db), _dsn(test_db2), ["false"])
