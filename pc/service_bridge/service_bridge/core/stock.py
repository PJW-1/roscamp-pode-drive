# ---- 출고 · 일부 출고 때 재고 빼기 (로드맵 #6, OMS-06 · E9 · E10, ROS 의존 없음) ----
import logging

import psycopg
from psycopg import errors
from psycopg.types.json import Jsonb

log = logging.getLogger(__name__)

# 재고 부족으로 보는 제약: 트리거의 product UPDATE(ck_product_stock_qty)와 예비로 원장 qty_after.
# 트리거 정책의 RAISE ... USING ERRCODE='check_violation'은 제약 이름이 없어 여기 들지 않는다
_SHORT_CONSTRAINTS = ("ck_product_stock_qty", "ck_stock_ledger_qty_after")
# 모자랄 때 지금 재고를 다시 읽고 넣어 보는 횟수. 그사이 다른 출고가 재고를 또 줄이면 다시 함
_SHORT_TRIES = 2


# ---- 입구 ----
def ship_stock(conn: psycopg.Connection, trip_id: str, order_id: str, *,
               status: str, epoch: int, n: int) -> None:
    """운반 건의 담은 수만큼 원장 SHIP 줄을 넣어 재고를 뺀다(설계 6.2). 부르는 쪽의 트랜잭션 안.

    `apply_report`가 상태가 SHIPPED · PARTIAL로 바뀐 때만 부른다. 상품마다 SAVEPOINT 하나,
    `product_id` 순서(교착 방지). 이미 SHIP 줄이 있는 상품은 건너뛴다(같은 끝 보고가 다시 와도 한 번만).
    재고가 모자라면 0까지만 빼고 NEGATIVE_STOCK, 그 밖의 무결성 오류는 STOCK_SHIP_FAILED 알림을 열고
    다음 상품으로 간다. 어느 쪽이든 출고 상태는 저장된다.
    잠금 대기 · 교착 · 연결 오류 같은 일시적 오류만 밖으로 올린다(→ run_tx_guarded).
    """
    stamp = {"status": status, "epoch": epoch, "n": n}
    rows = conn.execute(
        "SELECT product_id, qty_placed FROM trip_item "
        "WHERE trip_id = %s AND qty_placed > 0 ORDER BY product_id", (trip_id,)).fetchall()
    for product_id, placed in rows:
        # 원장에는 ON CONFLICT를 쓰지 않는다: BEFORE 트리거가 충돌 판정보다 먼저 재고를 바꾼다
        if conn.execute(
                "SELECT EXISTS (SELECT 1 FROM stock_ledger "
                "WHERE entry_type = 'SHIP' AND trip_id = %s AND product_id = %s)",
                (trip_id, product_id)).fetchone()[0]:
            continue
        # SAVEPOINT 블록 바깥에서 잡아야 그 SAVEPOINT만 되돌아가고 바깥 트랜잭션이 산다
        try:
            with conn.transaction():
                _insert_ship(conn, trip_id, product_id, -placed)
        except errors.IntegrityError as e:
            if _is_short(e):
                _ship_short(conn, trip_id, order_id, product_id, placed, stamp)
            else:
                # 그 밖의 23xxx(UniqueViolation · 이름 없는 23514 포함): 늘 같은 결과라 다시 해도 소용없음
                _ship_failed(conn, trip_id, order_id, product_id, placed, e, stamp)


def _is_short(e: psycopg.Error) -> bool:
    """재고 부족 위반인지. 트리거 정책의 RAISE(제약 이름 없음)는 아니다."""
    return (isinstance(e, errors.CheckViolation)
            and e.diag.constraint_name in _SHORT_CONSTRAINTS)


# ---- 원장 SHIP 줄 ----
def _insert_ship(conn: psycopg.Connection, trip_id: str, product_id: int, change_qty: int,
                 note: str | None = None) -> None:
    conn.execute(
        "INSERT INTO stock_ledger (product_id, entry_type, change_qty, trip_id, note) "
        "VALUES (%s, 'SHIP', %s, %s, %s)", (product_id, change_qty, trip_id, note))


# ---- 재고 부족: 0까지만 빼기 (E10 (b)) ----
def _ship_short(conn: psycopg.Connection, trip_id: str, order_id: str, product_id: int,
                placed: int, stamp: dict) -> None:
    """지금 재고 s만큼만 빼고(s = 0이면 줄 없음) NEGATIVE_STOCK 알림을 연다.

    FOR UPDATE로 상품 행을 잠그지 않는다(G2 뒤 브리지 계정에는 그 권한이 없음). 그래서 읽은 뒤
    다른 출고가 재고를 또 줄일 수 있어 한 번 더 읽고 넣는다. 그래도 모자라면 일시적 충돌로 보고 올린다
    (→ DB_ERROR, fleet이 같은 번호로 다시 보내면 처음부터 다시 함).
    다시 넣을 때 재고 부족이 아닌 무결성 오류가 나면 STOCK_SHIP_FAILED로 돌리고 이 상품은 그만한다.
    """
    for attempt in range(1, _SHORT_TRIES + 1):
        s = conn.execute(
            "SELECT stock_qty FROM product WHERE product_id = %s", (product_id,)).fetchone()[0]
        # 그사이 입고로 재고가 늘었을 수도 있어 담은 수를 넘겨 빼지 않는다
        deducted = min(placed, s)
        short = placed - deducted
        if deducted == 0:
            break  # change_qty <> 0이라 줄을 넣지 않는다
        try:
            with conn.transaction():
                _insert_ship(conn, trip_id, product_id, -deducted,
                             note=f"모자람 {short}" if short else None)
            break
        except errors.IntegrityError as e:
            if not _is_short(e):
                _ship_failed(conn, trip_id, order_id, product_id, placed, e, stamp)
                return
            if attempt == _SHORT_TRIES:
                log.warning("출고 재고 차감 재시도 한도 초과(재고 경합): %s 상품 %s", trip_id, product_id)
                raise
    if short == 0:
        return  # 다시 읽어 보니 모자라지 않았음
    log.warning("출고 재고 부족: %s 상품 %s 담은 수 %s, 재고 %s만 뺌 (모자람 %s)",
                trip_id, product_id, placed, deducted, short)
    _alert(conn, "NEGATIVE_STOCK", f"NEG:{trip_id}:{product_id}", order_id, trip_id, product_id,
           f"출고 재고 부족: {trip_id} 상품 {product_id} 모자람 {short}",
           {"placed": placed, "deducted": deducted, "short": short, "stock_before": s, **stamp})


# ---- 그 밖의 무결성 오류 ----
def _ship_failed(conn: psycopg.Connection, trip_id: str, order_id: str, product_id: int,
                 placed: int, e: psycopg.Error, stamp: dict) -> None:
    """빼지 못한 상품을 STOCK_SHIP_FAILED로 알린다. 버그일 수 있어 ERROR 로그도 남긴다."""
    log.error("출고 재고 빼기 실패: %s 상품 %s 담은 수 %s, %s (%s): %s",
              trip_id, product_id, placed, e.sqlstate, e.diag.constraint_name, e)
    _alert(conn, "STOCK_SHIP_FAILED", f"SHIPFAIL:{trip_id}:{product_id}", order_id, trip_id,
           product_id, f"출고 재고 빼기 실패: {trip_id} 상품 {product_id} ({e.sqlstate})",
           {"placed": placed, "sqlstate": e.sqlstate, "constraint": e.diag.constraint_name,
            **stamp})


# ---- 관리자 알림 ----
def _alert(conn: psycopg.Connection, code: str, event_id: str, order_id: str, trip_id: str,
           product_id: int, message: str, detail: dict) -> None:
    """ERROR 알림 하나. 같은 event_id는 한 번만(알림 표는 BEFORE 트리거가 없어 ON CONFLICT를 써도 됨).

    알림 실패가 출고를 되돌리지 않게 SAVEPOINT 안에서 넣고 무결성 · 값 오류는 로그만 남긴다.
    일시적 오류는 올린다.
    """
    try:
        with conn.transaction():
            conn.execute(
                "INSERT INTO alert (level, code, event_id, source, order_id, trip_id, product_id, "
                "message, detail) VALUES ('ERROR', %s, %s, 'order_service', %s, %s, %s, %s, %s) "
                "ON CONFLICT (event_id) DO NOTHING",
                (code, event_id, order_id, trip_id, product_id, message, Jsonb(detail)))
    except (errors.IntegrityError, psycopg.DataError) as e:
        log.error("알림 %s %s를 넣지 못함: %s", code, event_id, e)
