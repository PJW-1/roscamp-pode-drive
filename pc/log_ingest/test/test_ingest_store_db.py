import threading
import time
from datetime import datetime, timezone

import psycopg
import pytest
from psycopg.conninfo import make_conninfo

from log_ingest.lines import FIELDS
from log_ingest.store import InsertResult, Store, StoreUnavailable


def as_role(dsn, role):
    return make_conninfo(dsn, options=f"-c role={role}")


def mkrow(seq, node="n1", **chg):
    row = {"v": 1, "ts": datetime(2026, 12, 10, 3, 0, 0, tzinfo=timezone.utc), "seq": seq,
           "host": "h", "node": node, "boot_id": "b1", "up_s": 1.5, "system_mode": "TEST",
           "kind": "srv", "side": "client", "name": "x", "target": "", "ref": None,
           "attempt": 1, "phase": "answer", "result": "OK", "reason": "", "ms": 1.0,
           "limit_ms": 3000}
    row.update(chg)
    assert tuple(row) == FIELDS
    return row


def count(dsn):
    with psycopg.connect(dsn) as c:
        return c.execute("SELECT count(*) FROM comm_log").fetchone()[0]


@pytest.fixture
def store(log_db_v2):
    s = Store(as_role(log_db_v2, "comm_ingest"))
    yield s
    s.close()


def test_insert_and_duplicate(store):
    rows = [mkrow(i) for i in (1, 2, 3)]
    r = store.insert(rows, "control")
    assert isinstance(r, InsertResult)
    assert (r.inserted, r.duplicate, r.rejected) == ([0, 1, 2], [], [])
    r = store.insert(rows, "control")
    assert (r.inserted, r.duplicate, r.rejected) == ([], [0, 1, 2], [])


def test_sender_and_loaded_at(log_db_v2, store):
    store.insert([mkrow(1)], "control")
    with psycopg.connect(log_db_v2) as c:
        sender, loaded = c.execute("SELECT sender, loaded_at FROM comm_log").fetchone()
    assert sender == "control" and loaded is not None


def test_value_error_only_that_row(log_db_v2, store):
    r = store.insert([mkrow(1), mkrow(2, ms=-1.0), mkrow(3)], "control")
    assert r.inserted == [0, 2] and r.duplicate == []
    assert r.rejected == [(1, "db:23514")]
    assert count(log_db_v2) == 2


def test_permission_error_is_unavailable(log_db_v2):
    s = Store(as_role(log_db_v2, "log_reader"))
    try:
        with pytest.raises(StoreUnavailable):
            s.insert([mkrow(1), mkrow(2)], "control")
    finally:
        s.close()
    assert count(log_db_v2) == 0


def test_overlapping_requests(log_db_v2, store):
    bad = Store(as_role(log_db_v2, "log_reader"))
    errs = []

    def good_run(node):
        errs.append(store.insert([mkrow(i, node=node) for i in range(1, 101)], "control"))

    def bad_run():
        try:
            bad.insert([mkrow(i, node="bad") for i in range(1, 101)], "control")
        except StoreUnavailable:
            errs.append("unavailable")

    ts = [threading.Thread(target=good_run, args=("a",)), threading.Thread(target=bad_run)]
    for t in ts:
        t.start()
    for t in ts:
        t.join(30)
    assert count(log_db_v2) == 100
    ts = [threading.Thread(target=good_run, args=(n,)) for n in ("c", "d")]
    for t in ts:
        t.start()
    for t in ts:
        t.join(30)
    bad.close()
    assert count(log_db_v2) == 300
    assert "unavailable" in errs


def test_commit_then_resend(log_db_v2, store):
    rows = [mkrow(i) for i in range(1, 6)]
    store.insert(rows, "control")
    r = store.insert(rows, "control")
    assert r.duplicate == [0, 1, 2, 3, 4] and r.inserted == []
    assert count(log_db_v2) == 5


def test_unreachable():
    t0 = time.monotonic()
    s = Store("host=127.0.0.1 port=1 connect_timeout=1")
    try:
        assert s.ping() is False
        with pytest.raises(StoreUnavailable):
            s.insert([mkrow(1)], "control")
    finally:
        s.close()
    assert time.monotonic() - t0 < 10


def test_ping_ok(store):
    assert store.ping() is True


def test_pool_replaces_stale_connection(log_db_v2):
    """풀에 연결 검사가 있어, 서버가 끊은 연결은 다음 요청 전에 새 연결로 바뀐다."""
    s = Store(as_role(log_db_v2, "comm_ingest"))
    try:
        assert s._pool._check is not None
        assert s.insert([mkrow(1)], "control").inserted == [0]
        with psycopg.connect(log_db_v2, autocommit=True) as admin:   # 풀 연결을 서버에서 끊음
            admin.execute("SELECT pg_terminate_backend(pid) FROM pg_stat_activity "
                          "WHERE usename = 'comm_ingest' AND pid <> pg_backend_pid()")
        time.sleep(0.3)
        assert s.insert([mkrow(2)], "control").inserted == [0]
    finally:
        s.close()
