# ---- 주문과 다시 투입 입력 검사 ----
from __future__ import annotations

from fleet_core.common.validate import robot_problem, shown

REINSTATE_BASKETS = ("EMPTY", "NONE")


def _name(value) -> bool:
    return isinstance(value, str) and value != ""


# ---- 주문 목록 검사 ----
def orders_problem(orders) -> str:
    if not isinstance(orders, (list, tuple)):
        return f"orders is a {type(orders).__name__}, not a list"
    seen = set()
    for order in orders:
        order_id = getattr(order, "order_id", None)
        items = getattr(order, "items", None)
        if not _name(order_id):
            return f"an order has the id {shown(order_id)}"
        if order_id in seen:
            return f"order {order_id} is listed twice"
        seen.add(order_id)
        if not isinstance(items, dict) or not items:
            return f"order {order_id} has no items"
        for kind, count in items.items():
            if not _name(kind):
                return f"order {order_id} has an item named {shown(kind)}"
            if not isinstance(count, int) or isinstance(count, bool) or count <= 0:
                return f"order {order_id} wants {shown(count)} of {kind}"
    return ""


# ---- 재시작 목록 검사 (RQ-F1, adapters.open_trips_answer가 만드는 dict) ----
def _counts_problem(trip_id, name, counts, least) -> str:
    if not isinstance(counts, dict):
        return f"trip {trip_id} {name} is not a mapping"
    for kind, count in counts.items():
        if not _name(kind) or not isinstance(count, int) or isinstance(count, bool) or count < least:
            return f"trip {trip_id} {name} has {shown(kind)}={shown(count)}"
    return ""


def open_trips_problem(trips) -> str:
    if not isinstance(trips, (list, tuple)):
        return f"trips is a {type(trips).__name__}, not a list"
    seen = set()
    for t in trips:
        trip_id = t.get("trip_id") if isinstance(t, dict) else None
        if not _name(trip_id):
            return f"a trip has the id {shown(trip_id)}"
        if trip_id in seen:
            return f"trip {trip_id} is listed twice"
        seen.add(trip_id)
        for key in ("status", "reason", "robot_id"):
            if not isinstance(t.get(key), str):
                return f"trip {trip_id} {key} is {shown(t.get(key))}"
        if not t["status"]:
            return f"trip {trip_id} has no status"
        problem = (_counts_problem(trip_id, "items", t.get("items"), 1)
                   or _counts_problem(trip_id, "placed", t.get("placed"), 0)
                   or _counts_problem(trip_id, "missing", t.get("missing"), 0))
        if problem:
            return problem
    return ""


# ---- 강제 출고 입력 검사 ----
def force_ship_problem(order_id) -> str:
    if not _name(order_id):
        return f"order id {shown(order_id)} is not a name"
    return ""


# ---- 다시 투입 입력 검사 ----
def reinstate_problem(robot, basket, robots) -> str:
    problem = robot_problem(robot, robots)
    if problem:
        return problem
    if not isinstance(basket, str) or basket not in REINSTATE_BASKETS:
        return f"basket {shown(basket)} is not one of {list(REINSTATE_BASKETS)}"
    return ""
