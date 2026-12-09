"""출고 재고 빼기 ship_stock (로드맵 #6, 설계 6.1 ~ 6.3) 시험: 실제 PostgreSQL 시험 DB."""
import logging
import threading
import time

import psycopg
from service_bridge.core import stock as stock_mod
from service_bridge.core.reports import apply_report
from service_bridge.core.types import ReportOut
from test_reports import D, count, rep_for, trip_of

APPLIED = ReportOut(True, "APPLIED")


# ---- 시험 틀 ----
def ship(pool, trip, status, placed, missing=None):
    """ASSIGNED → FILLING → TRANSPORTING → status 보고 넷. 마지막 보고의 응답을 돌려준다."""
    rep = rep_for(trip)
    for n, st in enumerate(("ASSIGNED", "FILLING", "TRANSPORTING"), 1):
        assert apply_report(pool, rep(n, st, placed=placed if st == "TRANSPORTING" else {}),
                            D()) == APPLIED
    return apply_report(pool, rep(4, status, placed=placed, missing=missing or {}), D())


def lower_stock(conn, pid, to):
    """원장 반출(OTHER)로 재고를 to까지 낮춘다 (seeded 재고 20)."""
    conn.execute(
        "insert into stock_ledger (product_id, entry_type, change_qty, reason, note) "
        "values (%s, 'OUTBOUND', %s, 'OTHER', '시험')", (pid, to - 20))


def stock(conn, pid) -> int:
    return conn.execute("select stock_qty from product where product_id = %s", (pid,)).fetchone()[0]


def ship_rows(conn, trip):
    """(product_id, change_qty, qty_after, note), product_id 순서."""
    return conn.execute(
        "select product_id, change_qty, qty_after, note from stock_ledger "
        "where entry_type = 'SHIP' and trip_id = %s order by product_id", (trip,)).fetchall()


def trip_status(conn, trip) -> str:
    return conn.execute("select status from trip where trip_id = %s", (trip,)).fetchone()[0]


def patch_insert(monkeypatch, plan):
    """ship_stock의 원장 넣기를 가로챈다. plan은 {몇 번째 부름: 동작}, 부른 change_qty 목록을 돌려준다.

    "short": 다른 출고가 재고를 먼저 가져간 것처럼 진짜 ck_product_stock_qty 위반을 낸다.
    "zero": 0개를 넣어 재고 부족이 아닌 진짜 위반(ck_stock_ledger_change_qty)을 낸다.
    시간 맞추기 없이 부족 경로의 갈래를 고른다.
    """
    real = stock_mod._insert_ship
    calls = []

    def fake(conn, trip_id, product_id, change_qty, note=None):
        calls.append(change_qty)
        how = plan.get(len(calls))
        qty = {"short": -10**6, "zero": 0}.get(how, change_qty)
        real(conn, trip_id, product_id, qty, note)

    monkeypatch.setattr(stock_mod, "_insert_ship", fake)
    return calls


def alerts(conn, code):
    return conn.execute(
        "select event_id, level, source, order_id, trip_id, product_id, detail from alert "
        "where code = %s order by alert_id", (code,)).fetchall()


# ---- 출고 · 일부 출고 ----
def test_shipped_writes_one_ship_row_per_placed_product(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 2, "mygummy": 1})
    assert ship(pool, t, "SHIPPED", {"mentos": 2, "mygummy": 1}) == APPLIED
    assert ship_rows(conn, t) == sorted([(p["mentos"], -2, 18, None), (p["mygummy"], -1, 19, None)])
    assert (stock(conn, p["mentos"]), stock(conn, p["mygummy"])) == (18, 19)


def test_partial_deducts_only_what_was_placed(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 2})
    assert ship(pool, t, "PARTIAL", {"mentos": 1}, {"mentos": 1}) == APPLIED
    assert ship_rows(conn, t) == [(p["mentos"], -1, 19, None)]
    assert stock(conn, p["mentos"]) == 19


def test_product_with_zero_placed_gets_no_row(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 1, "mygummy": 1})
    assert ship(pool, t, "PARTIAL", {"mentos": 1}, {"mygummy": 1}) == APPLIED
    assert ship_rows(conn, t) == [(p["mentos"], -1, 19, None)]
    assert stock(conn, p["mygummy"]) == 20


def test_cancelled_and_held_write_no_ship_rows(pool, conn, seeded):
    p = seeded["products"]
    t1 = trip_of(seeded, conn, {"mentos": 1})
    rep = rep_for(t1)
    assert apply_report(pool, rep(1, "FILLING"), D()) == APPLIED
    assert apply_report(pool, rep(2, "CANCELLED", reason="OPERATOR_ABORT"), D()) == APPLIED
    t2 = trip_of(seeded, conn, {"mentos": 1})
    rep = rep_for(t2)
    assert apply_report(pool, rep(1, "FILLING", placed={"mentos": 1}), D()) == APPLIED
    assert apply_report(pool, rep(2, "HELD", placed={"mentos": 1}), D()) == APPLIED
    assert count(conn, "stock_ledger where entry_type = 'SHIP'") == 0
    assert stock(conn, p["mentos"]) == 20


def test_resent_final_report_does_not_ship_twice(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 2})
    assert ship(pool, t, "SHIPPED", {"mentos": 2}) == APPLIED
    rep = rep_for(t)
    assert apply_report(pool, rep(4, "SHIPPED", placed={"mentos": 2}), D()) == \
        ReportOut(True, "DUPLICATE")
    assert apply_report(pool, rep(5, "SHIPPED", placed={"mentos": 2}), D()) == APPLIED
    assert ship_rows(conn, t) == [(p["mentos"], -2, 18, None)]
    assert stock(conn, p["mentos"]) == 18


# ---- 재고가 모자랄 때 (E10, 0까지만 빼기) ----
def test_short_stock_ships_down_to_zero_and_alerts(pool, conn, seeded):
    p = seeded["products"]
    lower_stock(conn, p["mentos"], 1)
    t = trip_of(seeded, conn, {"mentos": 2, "mygummy": 1})
    order_id = conn.execute("select order_id from trip where trip_id = %s", (t,)).fetchone()[0]
    assert ship(pool, t, "SHIPPED", {"mentos": 2, "mygummy": 1}) == APPLIED
    assert trip_status(conn, t) == "SHIPPED"
    assert ship_rows(conn, t) == sorted([(p["mentos"], -1, 0, "모자람 1"),
                                         (p["mygummy"], -1, 19, None)])
    assert stock(conn, p["mentos"]) == 0
    rows = alerts(conn, "NEGATIVE_STOCK")
    assert len(rows) == 1
    event_id, level, source, oid, tid, pid, detail = rows[0]
    assert (event_id, level, source, oid, tid, pid) == \
        (f"NEG:{t}:{p['mentos']}", "ERROR", "order_service", order_id, t, p["mentos"])
    assert detail == {"placed": 2, "deducted": 1, "short": 1, "stock_before": 1,
                      "status": "SHIPPED", "epoch": 7, "n": 4}


def test_ship_with_zero_stock_writes_no_row_but_alerts(pool, conn, seeded):
    p = seeded["products"]
    lower_stock(conn, p["mentos"], 0)
    t = trip_of(seeded, conn, {"mentos": 1})
    assert ship(pool, t, "SHIPPED", {"mentos": 1}) == APPLIED
    assert trip_status(conn, t) == "SHIPPED"
    assert ship_rows(conn, t) == []
    rows = alerts(conn, "NEGATIVE_STOCK")
    assert len(rows) == 1
    assert rows[0][6] == {"placed": 1, "deducted": 0, "short": 1, "stock_before": 0,
                          "status": "SHIPPED", "epoch": 7, "n": 4}


def test_negative_stock_alert_once_on_resend(pool, conn, seeded):
    p = seeded["products"]
    lower_stock(conn, p["mentos"], 1)
    t = trip_of(seeded, conn, {"mentos": 2})
    assert ship(pool, t, "SHIPPED", {"mentos": 2}) == APPLIED
    rep = rep_for(t)
    assert apply_report(pool, rep(5, "SHIPPED", placed={"mentos": 2}), D()) == APPLIED
    assert len(alerts(conn, "NEGATIVE_STOCK")) == 1
    assert ship_rows(conn, t) == [(p["mentos"], -1, 0, "모자람 1")]


def test_existing_ship_row_is_skipped(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 2, "mygummy": 1})
    conn.execute("insert into stock_ledger (product_id, entry_type, change_qty, trip_id) "
                 "values (%s, 'SHIP', -2, %s)", (p["mentos"], t))
    assert ship(pool, t, "SHIPPED", {"mentos": 2, "mygummy": 1}) == APPLIED
    assert trip_status(conn, t) == "SHIPPED"
    assert ship_rows(conn, t) == sorted([(p["mentos"], -2, 18, None),
                                         (p["mygummy"], -1, 19, None)])
    assert stock(conn, p["mentos"]) == 18


# ---- 그 밖의 무결성 오류 · 잠금 ----
def test_other_integrity_error_alerts_and_keeps_the_status(pool, conn, seeded, caplog, log_of):
    # 트리거 정책의 RAISE ... USING ERRCODE='check_violation'(제약 이름 없음)을 흉내 낸다.
    # 이름이 'tg_aa'라 원장 트리거(tg_stock_ledger_apply)보다 먼저 돈다
    p = seeded["products"]
    conn.execute(
        "create function fn_test_block_ship() returns trigger language plpgsql as $$ begin "
        f"if new.entry_type = 'SHIP' and new.product_id = {p['mentos']} then "
        "raise exception '시험 정책' using errcode = 'check_violation'; end if; "
        "return new; end $$")
    conn.execute("create trigger tg_aa_test_block before insert on stock_ledger "
                  "for each row execute function fn_test_block_ship()")
    t = trip_of(seeded, conn, {"mentos": 2, "mygummy": 1})
    with log_of("service_bridge.core.stock", logging.ERROR):
        assert ship(pool, t, "SHIPPED", {"mentos": 2, "mygummy": 1}) == APPLIED
    errs = [r.getMessage() for r in caplog.records
            if r.name == "service_bridge.core.stock" and r.levelno == logging.ERROR]
    assert len(errs) == 1
    assert errs[0].startswith(
        f"출고 재고 빼기 실패: {t} 상품 {p['mentos']} 담은 수 2, 23514 (None): 시험 정책")
    assert trip_status(conn, t) == "SHIPPED"
    assert ship_rows(conn, t) == [(p["mygummy"], -1, 19, None)]
    assert stock(conn, p["mentos"]) == 20
    rows = alerts(conn, "STOCK_SHIP_FAILED")
    assert len(rows) == 1
    event_id, level, _, _, tid, pid, detail = rows[0]
    assert (event_id, level, tid, pid) == (f"SHIPFAIL:{t}:{p['mentos']}", "ERROR", t, p["mentos"])
    assert detail == {"placed": 2, "sqlstate": "23514", "constraint": None,
                      "status": "SHIPPED", "epoch": 7, "n": 4}
    assert alerts(conn, "NEGATIVE_STOCK") == []


def test_locked_product_row_gives_db_error_then_applies(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 1})
    rep = rep_for(t)
    for n, st in enumerate(("ASSIGNED", "FILLING", "TRANSPORTING"), 1):
        assert apply_report(pool, rep(n, st, placed={"mentos": 1}), D()) == APPLIED
    with psycopg.connect(pool.conninfo) as holder:  # autocommit 아님: 트랜잭션 안에서 잡음
        holder.execute("select 1 from product where product_id = %s for update", (p["mentos"],))
        start = time.monotonic()
        assert apply_report(pool, rep(4, "SHIPPED", placed={"mentos": 1}), D()) == \
            ReportOut(False, reason="DB_ERROR")
        elapsed = time.monotonic() - start
        assert 0.9 <= elapsed < 2.5  # lock_timeout 0.5초 두 번: 한 번 다시 시도했음
        holder.rollback()
    assert trip_status(conn, t) == "TRANSPORTING"
    assert apply_report(pool, rep(4, "SHIPPED", placed={"mentos": 1}), D()) == APPLIED
    assert ship_rows(conn, t) == [(p["mentos"], -1, 19, None)]


def test_two_trips_ship_the_last_unit_at_once(pool, conn, seeded):
    p = seeded["products"]
    lower_stock(conn, p["mentos"], 1)
    trips = [trip_of(seeded, conn, {"mentos": 1}) for _ in range(2)]
    for t in trips:
        rep = rep_for(t)
        for n, st in enumerate(("ASSIGNED", "FILLING", "TRANSPORTING"), 1):
            assert apply_report(pool, rep(n, st, placed={"mentos": 1}), D()) == APPLIED
    barrier = threading.Barrier(2, timeout=5)
    results = {}

    def go(t):
        barrier.wait()
        results[t] = apply_report(pool, rep_for(t)(4, "SHIPPED", placed={"mentos": 1}), D())

    threads = [threading.Thread(target=go, args=(t,)) for t in trips]
    for th in threads:
        th.start()
    for th in threads:
        th.join(timeout=10)
    assert results == {t: APPLIED for t in trips}
    assert [trip_status(conn, t) for t in trips] == ["SHIPPED", "SHIPPED"]
    assert count(conn, "stock_ledger where entry_type = 'SHIP'") == 1
    assert conn.execute("select change_qty, qty_after from stock_ledger "
                        "where entry_type = 'SHIP'").fetchone() == (-1, 0)
    assert stock(conn, p["mentos"]) == 0
    rows = alerts(conn, "NEGATIVE_STOCK")
    assert len(rows) == 1
    assert rows[0][6]["deducted"] == 0 and rows[0][6]["short"] == 1


# ---- 부족 경로의 갈래 (원장 넣기를 가로채 시간 맞추기 없이) ----
def test_second_short_violation_gives_db_error_and_keeps_nothing(pool, conn, seeded, monkeypatch):
    # 다시 읽고 넣을 때마다 다른 출고가 먼저 가져감 → 일시적 충돌로 보고 DB_ERROR, 다 되돌림
    p = seeded["products"]
    lower_stock(conn, p["mentos"], 1)
    t = trip_of(seeded, conn, {"mentos": 2})
    calls = patch_insert(monkeypatch, {2: "short", 3: "short"})
    assert ship(pool, t, "SHIPPED", {"mentos": 2}) == ReportOut(False, reason="DB_ERROR")
    assert calls == [-2, -1, -1]
    assert trip_status(conn, t) == "TRANSPORTING"
    assert ship_rows(conn, t) == []
    assert stock(conn, p["mentos"]) == 1
    assert count(conn, "alert") == 0


def test_reread_without_shortage_deducts_exactly_placed(pool, conn, seeded, monkeypatch):
    # 첫 넣기는 모자랐지만 다시 읽으니 재고가 충분(그사이 입고) → 담은 수만, note · 알림 없음
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 2})
    calls = patch_insert(monkeypatch, {1: "short"})
    assert ship(pool, t, "SHIPPED", {"mentos": 2}) == APPLIED
    assert calls == [-2, -2]
    assert ship_rows(conn, t) == [(p["mentos"], -2, 18, None)]
    assert stock(conn, p["mentos"]) == 18
    assert count(conn, "alert") == 0


def test_other_integrity_error_on_the_retry_alerts_and_keeps_the_status(pool, conn, seeded,
                                                                         monkeypatch):
    # 부족으로 다시 넣다가 재고 부족이 아닌 무결성 오류 → STOCK_SHIP_FAILED, 다음 상품 · 상태는 저장
    p = seeded["products"]
    lower_stock(conn, p["mentos"], 1)
    t = trip_of(seeded, conn, {"mentos": 2, "mygummy": 1})
    calls = patch_insert(monkeypatch, {2: "zero"})
    assert ship(pool, t, "SHIPPED", {"mentos": 2, "mygummy": 1}) == APPLIED
    assert calls == [-2, -1, -1]
    assert trip_status(conn, t) == "SHIPPED"
    assert ship_rows(conn, t) == [(p["mygummy"], -1, 19, None)]
    assert stock(conn, p["mentos"]) == 1
    rows = alerts(conn, "STOCK_SHIP_FAILED")
    assert len(rows) == 1
    assert rows[0][6] == {"placed": 2, "sqlstate": "23514",
                          "constraint": "ck_stock_ledger_change_qty",
                          "status": "SHIPPED", "epoch": 7, "n": 4}
    assert alerts(conn, "NEGATIVE_STOCK") == []


def test_ship_is_allowed_during_a_close(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 2})
    conn.execute("insert into stock_close (started_by, close_kind) values (%s, 'MANUAL')",
                 (seeded["account_id"],))
    assert ship(pool, t, "SHIPPED", {"mentos": 2}) == APPLIED
    assert ship_rows(conn, t) == [(p["mentos"], -2, 18, None)]
    assert stock(conn, p["mentos"]) == 18


# ---- 가용 재고 available (C-03 설계 4-3, R2) ----
def set_trip(conn, trip, status, missing=None):
    """시험 틀: 운반 건 상태와 상품별 qty_missing을 DB에 바로 쓴다(전이 규칙을 거치지 않음)."""
    conn.execute("update trip set status = %s where trip_id = %s", (status, trip))
    for pid, q in (missing or {}).items():
        conn.execute("update trip_item set qty_missing = %s where trip_id = %s and product_id = %s",
                     (q, trip, pid))


def test_available_subtracts_unfinished_trips(conn, seeded):
    # 재고 10, 끝나지 않은 운반 건 8개(재배정 대기 4 중 못 담음 2, 보류 4) → 잡힌 6, 가용 4
    p = seeded["products"]
    lower_stock(conn, p["mentos"], 10)
    paused = trip_of(seeded, conn, {"mentos": 4})
    set_trip(conn, paused, "FILLING_PAUSE", {p["mentos"]: 2})
    set_trip(conn, trip_of(seeded, conn, {"mentos": 4}), "HELD")
    # 끝난 건(출고 · 일부 출고 · 취소)은 세지 않는다
    set_trip(conn, trip_of(seeded, conn, {"mentos": 3}), "CANCELLED")
    set_trip(conn, trip_of(seeded, conn, {"mentos": 2}), "SHIPPED")
    set_trip(conn, trip_of(seeded, conn, {"mentos": 1}), "PARTIAL")
    assert stock_mod.available(conn, [p["mentos"]]) == {p["mentos"]: 4}
    # 상품을 고르지 않으면 모든 상품. 운반 건이 없는 상품은 재고 그대로
    every = stock_mod.available(conn)
    assert set(every) == set(p.values())
    assert every[p["mentos"]] == 4 and every[p["mygummy"]] == 20


def test_available_counts_each_unfinished_status(conn, seeded):
    p = seeded["products"]
    for status in ("RECEIVED", "ASSIGNED", "FILLING", "FILLING_PAUSE", "TRANSPORTING", "HELD"):
        set_trip(conn, trip_of(seeded, conn, {"mygummy": 1}), status)
    assert stock_mod.available(conn, [p["mygummy"]]) == {p["mygummy"]: 14}


def test_lock_products_takes_per_product_advisory_locks(conn, seeded, test_db):
    # 상품마다 (7003, product_id) 트랜잭션 advisory 잠금: 쥔 동안 다른 연결은 같은 상품을 못 잡고,
    # 다른 상품 · 한 키 7003은 잡는다. 트랜잭션이 끝나면 풀린다 (2026-12-09 사용자 결정)
    from conftest import _dsn
    p = seeded["products"]
    other = psycopg.connect(_dsn(test_db), autocommit=True)

    def try_lock(*key):
        return other.execute(
            f"SELECT pg_try_advisory_xact_lock({', '.join(['%s'] * len(key))})", key).fetchone()[0]
    try:
        with conn.transaction():
            # 순서 · 겹침이 섞여 들어와도 된다
            stock_mod.lock_products(conn, [p["mygummy"], p["mentos"], p["mygummy"]])
            held = conn.execute(
                "SELECT classid, objid, objsubid FROM pg_locks WHERE locktype = 'advisory' "
                "AND pid = pg_backend_pid() ORDER BY objid").fetchall()
            assert held == sorted([(7003, p["mentos"], 2), (7003, p["mygummy"], 2)],
                                  key=lambda r: r[1])
            assert try_lock(7003, p["mentos"]) is False
            assert try_lock(7003, p["mygummy"]) is False
            assert try_lock(7003, p["choco_bar"]) is True
            assert try_lock(7003) is True  # 한 키 공간(7001 · 7002와 같은 곳)과 겹치지 않음
        assert try_lock(7003, p["mentos"]) is True
    finally:
        other.close()
