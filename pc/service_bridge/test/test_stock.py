"""출고 재고 빼기 ship_stock (로드맵 #6, 설계 6.1 ~ 6.3) 시험: 실제 PostgreSQL 시험 DB."""
import threading
import time

import psycopg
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
def test_other_integrity_error_alerts_and_keeps_the_status(pool, conn, seeded):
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
    assert ship(pool, t, "SHIPPED", {"mentos": 2, "mygummy": 1}) == APPLIED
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
    barrier = threading.Barrier(2)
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


def test_ship_is_allowed_during_a_close(pool, conn, seeded):
    p = seeded["products"]
    t = trip_of(seeded, conn, {"mentos": 2})
    conn.execute("insert into stock_close (started_by, close_kind) values (%s, 'MANUAL')",
                 (seeded["account_id"],))
    assert ship(pool, t, "SHIPPED", {"mentos": 2}) == APPLIED
    assert ship_rows(conn, t) == [(p["mentos"], -2, 18, None)]
    assert stock(conn, p["mentos"]) == 18
