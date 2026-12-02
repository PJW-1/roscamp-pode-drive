"""관리 명령 접수 · 읽기 core (설계 4.1 · 4.2 ①)."""
import threading
import uuid

import pytest
import yaml

from service_bridge.core import intake
from service_bridge.core.admin_commands import (
    ADMIN_ROLES, ARMS, COMMANDS, AdminCommandIn, AdminCommandView, check_key,
    place_command, read_command)
from service_bridge.core.types import OrderLine, OrderRequest, PlaceError
from conftest import REPO

K1 = str(uuid.uuid4())

ROW = ("account_id, action, trip_id, order_id, robot_id, result, final_result, payload")


def make_trip(conn, seeded, robot="pode2"):
    ok = intake.place_order(
        conn, OrderRequest(seeded["account_id"], (OrderLine(seeded["products"]["mentos"], 1),)),
        str(uuid.uuid4()))
    trip_id = ok.trip_ids[0]
    conn.execute("UPDATE trip SET status='HELD', robot_id=%s WHERE trip_id=%s", (robot, trip_id))
    return ok.order_id, trip_id


@pytest.fixture
def admin(seeded):
    return seeded["accounts"]["admin"]


@pytest.fixture
def held(conn, seeded):
    order_id, trip_id = make_trip(conn, seeded)

    class H:
        pass
    h = H()
    h.order_id, h.trip_id = order_id, trip_id
    return h


def rows(conn, key=None):
    sql = f"SELECT {ROW} FROM admin_action"
    if key:
        return conn.execute(sql + " WHERE request_id = %s", (key,)).fetchall()
    return conn.execute(sql).fetchall()


def n_events(conn):
    return conn.execute("SELECT count(*) FROM ws_event WHERE type = 'command_result'").fetchone()[0]


def test_check_key():
    assert check_key(None).status == 400 and check_key("").code == "BAD_REQUEST"
    assert check_key("abc").code == "BAD_REQUEST"
    assert check_key(str(uuid.uuid4())) is None


def test_place_writes_one_sent_row(conn, seeded, admin, held):
    v = place_command(conn, AdminCommandIn("force_partial", K1, admin, held.trip_id))
    assert v.body() == {"request_id": K1, "command": "force_partial", "target": held.trip_id,
                        "result": "SENT", "reason": "", "final_result": None}
    assert v.replayed is False
    assert rows(conn) == [(admin, "FORCE_PARTIAL", held.trip_id, held.order_id, "pode2",
                           "SENT", None, {"via": "button", "confirm": None})]
    assert n_events(conn) == 0


def test_script_via_and_confirm_are_kept(conn, seeded, admin, held):
    place_command(conn, AdminCommandIn("force_partial", K1, admin, held.trip_id,
                                       via="script", confirm={"checked": True}))
    assert rows(conn, K1)[0][7] == {"via": "script", "confirm": {"checked": True}}


def test_same_key_same_body_replays_without_writing(conn, seeded, admin, held):
    first = place_command(conn, AdminCommandIn("force_partial", K1, admin, held.trip_id))
    second = place_command(conn, AdminCommandIn("force_partial", K1, admin, held.trip_id,
                                                via="script"))
    assert second.body() == first.body() and second.replayed is True
    assert len(rows(conn)) == 1


@pytest.mark.parametrize("change", ["target", "account", "command"])
def test_same_key_other_body_is_409(conn, seeded, admin, held, change):
    place_command(conn, AdminCommandIn("force_partial", K1, admin, held.trip_id))
    if change == "target":
        other = AdminCommandIn("force_partial", K1, admin, make_trip(conn, seeded)[1])
    elif change == "account":
        other_admin = conn.execute(
            "INSERT INTO account (login_id, password_hash, role, name) "
            "VALUES ('admin2', 'x', 'ADMIN', 'admin2') RETURNING account_id").fetchone()[0]
        other = AdminCommandIn("force_partial", K1, other_admin, held.trip_id)
    else:
        other = AdminCommandIn("fault_resolved", K1, admin, "arm_left")
    err = place_command(conn, other)
    assert isinstance(err, PlaceError) and err.status == 409 and err.code == "IDEMPOTENCY_CONFLICT"
    assert len(rows(conn)) == 1


def test_unknown_trip_is_404(conn, seeded, admin):
    err = place_command(conn, AdminCommandIn("force_partial", K1, admin, "T-없음"))
    assert (err.status, err.code) == (404, "UNKNOWN_TRIP")
    assert rows(conn) == []


def test_fault_resolved_needs_an_arm(conn, seeded, admin):
    err = place_command(conn, AdminCommandIn("fault_resolved", K1, admin, "pode1"))
    assert (err.status, err.code) == (404, "UNKNOWN_ROBOT")
    assert rows(conn) == []
    v = place_command(conn, AdminCommandIn("fault_resolved", K1, admin, "arm_left"))
    assert v.target == "arm_left" and v.result == "SENT"
    assert rows(conn) == [(admin, "FAULT_RESOLVED", None, None, "arm_left", "SENT", None,
                           {"via": "button", "confirm": None})]


def test_same_key_at_once_makes_one_row(pool, conn, seeded, admin, held):
    barrier = threading.Barrier(2, timeout=5)
    out = []

    def go():
        with pool.connection() as c:
            barrier.wait()
            out.append(place_command(c, AdminCommandIn("force_partial", K1, admin, held.trip_id)))

    threads = [threading.Thread(target=go) for _ in range(2)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=10)
    assert len(out) == 2 and all(isinstance(v, AdminCommandView) for v in out)
    assert {v.request_id for v in out} == {K1}
    assert sorted(v.replayed for v in out) == [False, True]
    assert len(rows(conn)) == 1


def test_read_command_adds_trip_status(conn, seeded, admin, held):
    place_command(conn, AdminCommandIn("force_partial", K1, admin, held.trip_id))
    got = read_command(conn, K1)
    assert got.get_body() == {"request_id": K1, "command": "force_partial",
                              "target": held.trip_id, "result": "SENT", "reason": "",
                              "final_result": None, "trip_status": "HELD"}
    assert read_command(conn, str(uuid.uuid4())) is None
    k2 = str(uuid.uuid4())
    place_command(conn, AdminCommandIn("fault_resolved", k2, admin, "arm_right"))
    got = read_command(conn, k2)
    assert got.target == "arm_right" and got.trip_status is None
    assert got.get_body()["trip_status"] is None


def test_commands_and_arms_match_contract():
    contract = yaml.safe_load((REPO / "interfaces/fleet_interfaces/contract.yaml").read_text())
    assert set(contract["placeholders"]["arm"]) == ARMS
    services = {s["key"]: s for s in contract["services"]}
    for key, spec in COMMANDS.items():
        assert services[key]["type"] == f"fleet_interfaces/srv/{spec.srv}"
    assert ADMIN_ROLES == {"ADMIN", "DEV"}


def test_account_role(conn, seeded):
    assert intake.account_role(conn, seeded["accounts"]["admin"]) == "ADMIN"
    assert intake.account_role(conn, seeded["accounts"]["tester"]) == "USER"
    assert intake.account_role(conn, 999999) is None
