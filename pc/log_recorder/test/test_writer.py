"""쓰기 스레드의 DB 없는 시험: DSN 검사 · 끊김 판단."""
import uuid

import psycopg
import psycopg.errors as E
import pytest

from log_recorder.buffer import RowBuffer
from log_recorder.writer import LogWriter


class FakeConn:
    closed = False
    broken = False


def mk_writer():
    w = LogWriter("dbname=x", RowBuffer(), uuid.uuid4(), config_summary={})
    w._conn = FakeConn()
    return w


def test_malformed_dsn_raises_before_start():
    with pytest.raises(psycopg.ProgrammingError):
        LogWriter("this is = not = a dsn", RowBuffer(), uuid.uuid4(), config_summary={})


@pytest.mark.parametrize("err", [
    psycopg.OperationalError("no sqlstate"),
    psycopg.InterfaceError("the connection is closed"),
    E.AdminShutdown(),
    E.ConnectionFailure(),
])
def test_connection_errors_are_lost(err):
    assert mk_writer()._is_lost(err)


@pytest.mark.parametrize("err", [
    E.QueryCanceled(),
    E.ProgramLimitExceeded(),
    E.InvalidTextRepresentation(),
    TypeError("not serializable"),
])
def test_value_errors_are_not_lost(err):
    assert not mk_writer()._is_lost(err)


def test_broken_conn_is_lost():
    w = mk_writer()
    w._conn.broken = True
    assert w._is_lost(E.QueryCanceled())


def test_query_canceled_is_transient():
    assert LogWriter._is_transient(E.QueryCanceled())
    assert not LogWriter._is_transient(E.ProgramLimitExceeded())
    assert not LogWriter._is_transient(TypeError("x"))
