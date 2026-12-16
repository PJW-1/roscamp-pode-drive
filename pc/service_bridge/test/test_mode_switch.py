"""운영 모드 전환 ① · ② · 취소 (7회차 C-15 TM-03, 설계 2장 · 3-3 (가) · (나) · (마) · (바)).

두 시험 DB(test_db = 정상, test_db2 = 시험)를 쓴다. ④ 바꾸기(_do_switch)는 Task 6 몫이라 가짜로 바꿔 끼운다.
"""
import contextlib
import threading
import uuid
from dataclasses import replace

import psycopg
import pytest
from conftest import _dsn
from service_bridge.core import mode_switch as ms
from service_bridge.core.close import CloseOk, start_close
from service_bridge.core.db import DbHolder
from service_bridge.core.mode_switch import (
    CONFIRMING,
    SWITCHING,
    WAITING,
    ModeSwitcher,
    SwitchPorts,
    SwitchReply,
)
from service_bridge.core.reports import apply_report
from service_bridge.core.run_mode import read_run_mode
from service_bridge.core.types import PlaceError
from service_bridge.tools.seed import seed
from test_close import _run, _wait_lock_waiters
from test_reports import D, E, rep_for, trip_of

UNREACHABLE = "postgresql://postgres:x@127.0.0.1:1/none"
LOGGER = "service_bridge.core.mode_switch"


@pytest.fixture(autouse=True)
def _unregister():
    """ModeSwitcher는 만들 때 current_switch()에 걸린다(Ruling F1). 다른 시험에 남지 않게 시험마다 푼다."""
    yield
    ms._registered = None


def _key() -> str:
    return str(uuid.uuid4())


class Ports:
    """가짜 SwitchPorts: 부른 횟수를 세고 정지 반영 값을 바꿔 줄 수 있다."""

    def __init__(self, applied: bool = True):
        self.applied = applied
        self.calls: dict[str, int] = {}
        self.on_applied = None   # 정지 반영을 읽을 때 한 번 부를 함수(경합 시험)

    def _count(self, name):
        self.calls[name] = self.calls.get(name, 0) + 1

    def ports(self) -> SwitchPorts:
        def pause_applied():
            self._count("pause_applied")
            if self.on_applied is not None:
                fn, self.on_applied = self.on_applied, None
                fn()
            return self.applied
        return SwitchPorts(
            pause_applied=pause_applied,
            wake_run_mode=lambda: self._count("wake_run_mode"),
            stop_listener=lambda: self._count("stop_listener"),
            start_listener=lambda mode: self._count("start_listener"),
            reset_screens=lambda: self._count("reset_screens"),
            publish_mode=lambda: self._count("publish_mode"),
            arm_central=lambda t: self._count("arm_central"),
            central_resynced=lambda: False,
        )


class Two:
    """두 DB와 쥐개 · 전환기. start는 출발 모드."""

    def __init__(self, start, pool, pool2, conn, conn2, test_db, test_db2, seeded, seeded2,
                 applied=True, dsns=None):
        self.dsns = dsns if dsns is not None else {"NORMAL": _dsn(test_db), "TEST": _dsn(test_db2)}
        self.start = start
        self.other = "TEST" if start == "NORMAL" else "NORMAL"
        mine = pool if start == "NORMAL" else pool2
        self.holder = DbHolder.fixed(mine, mine, _dsn(test_db if start == "NORMAL" else test_db2),
                                     mode=start, dsns=self.dsns)
        self.conn = conn if start == "NORMAL" else conn2          # 출발 DB
        self.far = conn2 if start == "NORMAL" else conn           # 도착 DB
        self.admin = (seeded if start == "NORMAL" else seeded2)["accounts"]["admin"]
        self.fake = Ports(applied)
        self.sw = ModeSwitcher(self.holder, self.fake.ports())
        self.switched = 0

        def do_switch():
            self.switched += 1
        self.sw._do_switch = do_switch

    def begin(self, key=None, to=None, account=None, conn=None):
        return self.sw.begin(conn or self.conn, self.start, to or self.other,
                             account or self.admin, key or _key())


@pytest.fixture
def seeded2(conn2):
    return seed(conn2)


@pytest.fixture
def two(pool, pool2, conn, conn2, test_db, test_db2, seeded, seeded2):
    def make(start="NORMAL", **kw):
        return Two(start, pool, pool2, conn, conn2, test_db, test_db2, seeded, seeded2, **kw)
    return make


def _actions(conn):
    return conn.execute("SELECT action, result, request_id, account_id, payload FROM admin_action "
                        "ORDER BY action_id").fetchall()


# ==== ① 시작 ====

def test_begin_pauses_from_db_and_waits(two):
    t = two()
    key = _key()
    assert ms.current_switch() is None
    out = t.begin(key)
    assert isinstance(out, SwitchReply)
    assert (out.system_mode, out.changed, out.replayed) == ("NORMAL", True, False)
    assert out.switching == {"phase": "WAITING", "from": "NORMAL", "to": "TEST", "blocking": [],
                             "paused_applied": False, "cancellable": True, "missing": []}
    assert out.body() == {"system_mode": "NORMAL", "switching": out.switching, "changed": True}
    # 출발 DB만 정지, SERVICE_PAUSE 한 줄(요청 키, via mode_switch, switch {from, to})
    assert read_run_mode(t.conn) == "PAUSE"
    assert _actions(t.conn) == [("SERVICE_PAUSE", "LOCAL", key, t.admin,
                                 {"from": "RUN", "to": "PAUSE", "via": "mode_switch",
                                  "switch": {"from": "NORMAL", "to": "TEST"}})]
    assert read_run_mode(t.far) == "RUN" and _actions(t.far) == []
    st = t.sw.current()
    assert (st.phase, st.from_mode, st.to_mode, st.run_mode_before, st.account_id, st.request_id) == (
        WAITING, "NORMAL", "TEST", "RUN", t.admin, key)
    assert st.epoch_floor is None and st.confirm_started_at is None
    assert t.sw.is_switching() and t.sw.view() == out.switching
    assert t.fake.calls.get("wake_run_mode") == 1
    assert t.sw.version > 0
    assert ms.current_switch() is st        # Ruling F1: 웹의 옛 사용처가 그대로 읽음
    assert (t.holder.current().gen, t.holder.current().mode) == (1, "NORMAL")


def test_begin_from_paused_writes_nothing_but_waits(two):
    t = two()
    t.conn.execute("UPDATE run_state SET run_mode = 'PAUSE'")
    out = t.begin()
    assert isinstance(out, SwitchReply) and out.changed
    assert _actions(t.conn) == []            # 값이 바뀔 때만 씀(설계 3-3 (바), 6장 12)
    assert t.sw.current().run_mode_before == "PAUSE"


def test_begin_same_mode_is_unchanged(two):
    t = two()
    out = t.begin(to="NORMAL")
    assert out == SwitchReply("NORMAL", None, changed=False)
    assert out.body() == {"system_mode": "NORMAL", "switching": None, "changed": False}
    assert _actions(t.conn) == [] and read_run_mode(t.conn) == "RUN"
    assert t.sw.current() is None and t.fake.calls == {}


def test_same_mode_answers_before_no_test_db(two, test_db):
    # 같은 모드(P3)는 다른 거절보다 먼저(Ruling F11): 시험 DSN 없이 TEST로 켠 브리지도 TEST 요청은 바뀐 것 없음
    t = two("NORMAL", dsns={"NORMAL": _dsn(test_db)})
    t.holder = DbHolder.fixed(t.holder.current().bundle.bridge_pool, t.holder.current().bundle.web_pool,
                              _dsn(test_db), mode="TEST", dsns={"NORMAL": _dsn(test_db)})
    sw = ModeSwitcher(t.holder, SwitchPorts())
    assert sw.begin(t.conn, "TEST", "TEST", t.admin, _key()) == SwitchReply("TEST", None)


def test_begin_replay_and_conflicts(two):
    t = two()
    key = _key()
    first = t.begin(key)
    n = len(_actions(t.conn))
    again = t.begin(key)
    assert isinstance(again, SwitchReply) and again.replayed and again.changed
    assert again.switching == first.switching and again.body() == first.body()
    other = t.begin(_key())
    assert isinstance(other, PlaceError) and (other.status, other.code) == (409, "MODE_SWITCHING")
    back = t.begin(_key(), to="NORMAL")      # 반대 방향(같은 모드)도 전환 중이면 409가 먼저
    assert isinstance(back, PlaceError) and back.code == "MODE_SWITCHING"
    clash = t.begin(key, to="NORMAL")
    assert isinstance(clash, PlaceError) and (clash.status, clash.code) == (409, "IDEMPOTENCY_CONFLICT")
    clash2 = t.begin(key, account=t.admin + 1000)
    assert isinstance(clash2, PlaceError) and clash2.code == "IDEMPOTENCY_CONFLICT"
    assert len(_actions(t.conn)) == n and t.fake.calls.get("wake_run_mode") == 1
    assert t.sw.current().request_id == key


def test_begin_without_test_db_409(two, test_db):
    t = two(dsns={"NORMAL": _dsn(test_db)})
    out = t.begin()
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "SWITCH_UNAVAILABLE")
    assert out.detail == {"reason": "NO_TEST_DB"}
    assert t.sw.current() is None and _actions(t.conn) == [] and read_run_mode(t.conn) == "RUN"


@pytest.mark.parametrize("which,reason", [("unreachable", "TEST_DB_UNREACHABLE"), ("same", "SAME_DB")])
def test_begin_unreachable_or_same_db_409(two, test_db, which, reason):
    test_dsn = UNREACHABLE if which == "unreachable" else _dsn(test_db)
    t = two(dsns={"NORMAL": _dsn(test_db), "TEST": test_dsn})
    out = t.begin()
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "SWITCH_UNAVAILABLE")
    assert out.detail == {"reason": reason}
    assert t.sw.current() is None and _actions(t.conn) == [] and read_run_mode(t.conn) == "RUN"


def test_begin_while_closing_409(two):
    t = two()
    started = start_close(t.conn, t.admin, _key(), switching=False)
    assert isinstance(started, CloseOk)
    n = len(_actions(t.conn))
    out = t.begin()
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "CLOSING")
    assert t.sw.current() is None and len(_actions(t.conn)) == n
    assert t.fake.calls.get("wake_run_mode") is None


class _FailCommit:
    """커밋 직전에 예외를 내는 연결(트랜잭션 끝에서 롤백 · 예외)."""

    def __init__(self, conn, sw):
        self._c, self._sw = conn, sw
        self.seen = "unset"

    def __getattr__(self, name):
        return getattr(self._c, name)

    @contextlib.contextmanager
    def transaction(self):
        with self._c.transaction():
            yield
            self.seen = self._sw.current()
            raise psycopg.OperationalError("커밋 실패 흉내")


def test_begin_commit_failure_reverts_state(two):
    t = two()
    bad = _FailCommit(t.conn, t.sw)
    with pytest.raises(psycopg.OperationalError):
        t.begin(conn=bad)
    assert bad.seen is not None and bad.seen.phase == "PAUSING"   # 커밋 직전에는 세워져 있었음
    assert t.sw.current() is None and ms.current_switch() is None
    assert read_run_mode(t.conn) == "RUN" and _actions(t.conn) == []
    assert t.fake.calls.get("wake_run_mode") is None
    # 되돌린 뒤 다시 시작할 수 있음
    assert isinstance(t.begin(), SwitchReply) and t.sw.current().phase == WAITING


class _PauseAfterLock:
    """7001 잠금을 쥔 직전 문장 뒤에서 멈추는 연결(잠금을 쥔 채 기다리기)."""

    def __init__(self, conn):
        self._c = conn
        self.held, self.go = threading.Event(), threading.Event()

    def __getattr__(self, name):
        return getattr(self._c, name)

    def execute(self, sql, *a, **kw):
        cur = self._c.execute(sql, *a, **kw)
        if "pg_advisory_xact_lock" in sql:
            self.held.set()
            assert self.go.wait(10)
        return cur


def test_close_and_switch_never_both_start(two, conn_factory):
    t = two()
    # 순서 1: 전환이 7001을 쥔 채 멈춤 → 마감 시작은 잠금을 기다림 → 전환 커밋 뒤 잠금 안에서 읽어 409 CLOSE_BLOCKED
    paused = _PauseAfterLock(conn_factory())
    out_sw: list = []
    out_close: list = []
    ts = _run(lambda: t.begin(conn=paused), out_sw)
    assert paused.held.wait(10)
    tc = _run(lambda: start_close(conn_factory(), t.admin, _key(), switching=t.sw.is_switching),
              out_close)
    _wait_lock_waiters(t.conn, 1)
    paused.go.set()
    ts.join(10)
    tc.join(10)
    assert not ts.is_alive() and not tc.is_alive()
    assert isinstance(out_sw[0], SwitchReply) and out_sw[0].changed
    assert isinstance(out_close[0], PlaceError) and (out_close[0].status, out_close[0].code) == (
        409, "CLOSE_BLOCKED")
    assert out_close[0].detail["reasons"] == [{"code": "MODE_SWITCHING"}]
    assert t.conn.execute("SELECT count(*) FROM stock_close").fetchone()[0] == 0
    assert isinstance(t.sw.cancel(t.admin, _key()), SwitchReply)

    # 순서 2: 마감이 7001을 쥔 채 멈춤 → 전환은 잠금을 기다림 → 마감 커밋 뒤 409 CLOSING
    held, go = threading.Event(), threading.Event()

    def switching():
        held.set()
        assert go.wait(10)
        return t.sw.is_switching()
    out_close2: list = []
    out_sw2: list = []
    tc2 = _run(lambda: start_close(conn_factory(), t.admin, _key(), switching=switching), out_close2)
    assert held.wait(10)
    ts2 = _run(lambda: t.begin(conn=conn_factory()), out_sw2)
    _wait_lock_waiters(t.conn, 1)
    go.set()
    tc2.join(10)
    ts2.join(10)
    assert not tc2.is_alive() and not ts2.is_alive()
    assert isinstance(out_close2[0], CloseOk)
    assert isinstance(out_sw2[0], PlaceError) and (out_sw2[0].status, out_sw2[0].code) == (409, "CLOSING")
    assert t.sw.current() is None


# ==== ② 기다림 ====

def _to(pool, trip, *steps):
    rep = rep_for(trip)
    for n, (status, kw) in enumerate(steps, 1):
        apply_report(pool, rep(n, status, **kw), D())


def test_waiting_shows_blocking_and_needs_pause_applied(two, pool, seeded):
    t = two()
    t.conn.execute("INSERT INTO bridge_session (node, epoch, boot_id) VALUES ('fleet', %s, 'b-test')", (E,))
    trip = trip_of(seeded, t.conn, {"mentos": 1})
    _to(pool, trip, ("ASSIGNED", {}))
    t.begin()
    v0 = t.sw.version
    t.sw.step()
    st = t.sw.current()
    assert st.phase == WAITING and [b.trip_id for b in st.blocking] == [trip]
    assert t.sw.view()["blocking"] == [{"trip_id": trip, "status": "ASSIGNED", "reason": None}]
    assert st.paused_applied and t.sw.version == v0 + 1 and t.switched == 0
    t.sw.step()
    assert t.sw.version == v0 + 1           # 바뀐 것이 없으면 version 그대로

    # 재배정 대기(로봇 없음 · 담은 수 0)는 막지 않는다. 그래도 정지 반영 전이면 머문다
    rep = rep_for(trip)
    for n, (status, kw) in enumerate((("FILLING", {}), ("HELD", {"reason": "ARM_FAULT"}),
                                      ("FILLING_PAUSE", {"reason": "ARM_FAULT", "robot_id": ""})), 2):
        apply_report(pool, rep(n, status, **kw), D())
    t.fake.applied = False
    t.sw.step()
    st = t.sw.current()
    assert (st.phase, st.blocking, st.paused_applied) == (WAITING, (), False)
    assert t.sw.view()["cancellable"] and t.switched == 0

    t.fake.applied = True
    t.sw.step()
    st = t.sw.current()
    assert st.phase == SWITCHING and t.switched == 1
    assert t.sw.view()["cancellable"] is False
    t.sw.step()                              # ② 밖에서는 이 Task의 step이 아무것도 하지 않음
    assert t.switched == 1


# ==== 취소 ====

@pytest.mark.parametrize("start", ["NORMAL", "TEST"])
def test_cancel_in_waiting_both_directions(two, start, log_of):
    t = two(start, applied=False)   # 정지 반영 전이라 ②에 머묾
    t.begin()
    t.sw.step()
    gen_mode = (t.holder.current().gen, t.holder.current().mode)
    v = t.sw.version
    key = _key()
    with log_of(LOGGER, 20) as cap:
        out = t.sw.cancel(t.admin, key)
    assert out == SwitchReply(start, None, canceled=True)
    assert out.body() == {"system_mode": start, "switching": None, "canceled": True}
    assert t.sw.current() is None and not t.sw.is_switching() and t.sw.view() is None
    assert t.sw.version == v + 1
    assert read_run_mode(t.conn) == "PAUSE"                  # 출발 DB 정지 그대로(되돌리지 않음)
    assert read_run_mode(t.far) == "RUN" and _actions(t.far) == []
    assert len(_actions(t.conn)) == 1                         # 취소는 DB에 쓰지 않음
    assert (t.holder.current().gen, t.holder.current().mode) == gen_mode == (1, start)
    assert t.fake.calls.get("publish_mode") is None and t.switched == 0
    assert any(f"전환 취소 {start}→{t.other} account={t.admin}" in r.getMessage() for r in cap.records)
    # 같은 키는 처음 답, 다른 계정이 같은 키면 충돌, 새 키는 전환 없음
    assert t.sw.cancel(t.admin, key) == replace(out, replayed=True)
    clash = t.sw.cancel(t.admin + 1000, key)
    assert isinstance(clash, PlaceError) and clash.code == "IDEMPOTENCY_CONFLICT"
    none = t.sw.cancel(t.admin, _key())
    assert isinstance(none, PlaceError) and (none.status, none.code) == (409, "NOT_SWITCHING")
    # 취소 뒤 다시 시작할 수 있음
    assert isinstance(t.begin(), SwitchReply) and t.sw.current().phase == WAITING


def test_cancel_outside_waiting(two):
    t = two()
    none = t.sw.cancel(t.admin, _key())
    assert isinstance(none, PlaceError) and (none.status, none.code) == (409, "NOT_SWITCHING")
    key = _key()
    t.begin(key)
    clash = t.sw.cancel(t.admin, key)                      # 전환 요청의 키로 취소하면 다른 본문
    assert isinstance(clash, PlaceError) and clash.code == "IDEMPOTENCY_CONFLICT"
    t.sw.step()
    assert t.sw.current().phase == SWITCHING
    out = t.sw.cancel(t.admin, _key())
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "NOT_CANCELLABLE")
    t.sw._state = replace(t.sw._state, phase=CONFIRMING)
    out = t.sw.cancel(t.admin, _key())
    assert isinstance(out, PlaceError) and (out.status, out.code) == (409, "NOT_CANCELLABLE")
    assert t.sw.current().phase == CONFIRMING


def test_cancel_race_with_last_check(two):
    # 훅 안(마지막 검사 뒤, 전환 잠금 안)에서 다른 스레드가 취소 → 넘어가기가 이기고 취소는 409
    t = two()
    t.begin()
    out: list = []
    threads: list = []

    def hook():
        threads.append(_run(lambda: t.sw.cancel(t.admin, _key()), out))
        threads[0].join(0.2)                 # 취소는 전환 잠금에서 기다린다
        assert threads[0].is_alive()
    t.sw.last_check_hook = hook
    t.sw.step()
    threads[0].join(10)
    assert isinstance(out[0], PlaceError) and (out[0].status, out[0].code) == (409, "NOT_CANCELLABLE")
    assert t.switched == 1 and t.sw.current().phase == SWITCHING


def test_cancel_before_last_check_wins(two):
    # 첫 읽기(잠금 밖) 동안 취소가 먼저 잡음 → 타이머는 상태가 없어진 것을 보고 멈춤
    t = two()
    t.begin()
    out: list = []
    hooked: list = []
    t.fake.on_applied = lambda: out.append(t.sw.cancel(t.admin, _key()))
    t.sw.last_check_hook = lambda: hooked.append(1)
    t.sw.step()
    assert isinstance(out[0], SwitchReply) and out[0].canceled
    assert t.switched == 0 and hooked == [] and t.sw.current() is None


def test_ports_default_to_nothing():
    p = SwitchPorts()
    assert p.pause_applied() is False and p.central_resynced() is False
    for fn, args in ((p.wake_run_mode, ()), (p.stop_listener, ()), (p.start_listener, ("TEST",)),
                     (p.reset_screens, ()), (p.publish_mode, ()), (p.arm_central, (1.0,))):
        assert fn(*args) is None
