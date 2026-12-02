"""board_trips_stub: DB 없는 브리지 대역. DB 틀(pool · conn · seeded)을 쓰지 않는다."""
import json
import os
import subprocess
import sys
import threading

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

from fleet_interfaces.srv import Hello, ListOpenTrips, ReportCommand, ReportTrip  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402

DOMAIN = 93


def call(node, srv_type, name, req, timeout=5.0):
    cli = node.create_client(srv_type, name)
    assert cli.wait_for_service(timeout_sec=timeout)
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    assert fut.done()
    return fut.result()


@pytest.fixture
def stub_env(tmp_path):
    """같은 프로세스에 대역 노드 + 클라이언트 노드. make(trips_file=None)로 대역을 띄운다."""
    from service_bridge.tools.board_trips_stub import BoardTripsStub, load_trips
    rclpy.init(domain_id=DOMAIN)
    made = []

    def make(trips_file=None):
        trips = load_trips(trips_file) if trips_file else []
        stub = BoardTripsStub(trips)
        client = rclpy.create_node("stub_test_client")
        ex = SingleThreadedExecutor()
        ex.add_node(stub)
        t = threading.Thread(target=ex.spin, daemon=True)
        t.start()
        made.append((ex, t, stub, client))
        return client

    try:
        yield make
    finally:
        for ex, t, stub, client in made:
            ex.shutdown(timeout_sec=2.0)
            t.join(timeout=3)
            stub.destroy_node()
            client.destroy_node()
        rclpy.shutdown()


def hello(client, boot):
    r = call(client, Hello, "/bridge/hello", Hello.Request(node="fleet", boot_id=boot))
    return r.accepted, r.epoch


def test_hello_same_boot_same_epoch_new_boot_next_epoch(stub_env):
    c = stub_env()
    assert hello(c, "b1") == (True, 1)
    assert hello(c, "b1") == (True, 1)
    assert hello(c, "b2") == (True, 2)


def test_report_trip_is_always_applied(stub_env):
    c = stub_env()
    for trip_id, status in (("T-1", "FILLING"), ("zzz", "SHIPPED"), ("", "HELD")):
        r = call(c, ReportTrip, "/bridge/report_trip",
                 ReportTrip.Request(trip_id=trip_id, report_epoch=1, report_n=1, status=status))
        assert (r.accepted, r.result) == (True, "APPLIED")


def test_report_command_is_accepted(stub_env):
    c = stub_env()
    r = call(c, ReportCommand, "/bridge/report_command",
             ReportCommand.Request(request_id="r1", command="set_lock", target="pode1",
                                   result="ACCEPTED"))
    assert r.accepted is True


def test_list_board_trips_still_answers(stub_env, tmp_path):
    f = tmp_path / "trips.json"
    f.write_text(json.dumps([
        {"trip_id": "T-1", "items": {"mentos": 1}, "submitted_at": "2026-11-28T09:00:00+00:00"},
        {"trip_id": "T-2", "items": {"mygummy": 2}, "status": "ASSIGNED",
         "submitted_at": "2026-11-28T09:01:00+00:00"}]))
    c = stub_env(str(f))
    r = call(c, ListOpenTrips, "/bridge/list_board_trips", ListOpenTrips.Request())
    assert r.accepted and [t.trip_id for t in r.trips] == ["T-1", "T-2"]
    assert r.trips[1].status == "ASSIGNED" and r.trips[1].items[0].count == 2


def test_list_board_trips_empty_without_file(stub_env):
    c = stub_env()
    r = call(c, ListOpenTrips, "/bridge/list_board_trips", ListOpenTrips.Request())
    assert r.accepted and list(r.trips) == []


def test_stub_logs_that_it_is_a_stand_in():
    env = dict(os.environ, ROS_DOMAIN_ID="94", PYTHONUNBUFFERED="1")
    p = subprocess.Popen([sys.executable, "-m", "service_bridge.tools.board_trips_stub"],
                         env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        out = ""
        timer = threading.Timer(4.0, p.terminate)
        timer.start()
        for line in p.stdout:
            out += line
            if "브리지 대역(DB 없음)" in line:
                break
        timer.cancel()
    finally:
        p.terminate()
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
    assert "브리지 대역(DB 없음)" in out


def test_stub_does_not_import_psycopg():
    r = subprocess.run(
        [sys.executable, "-c",
         "import sys; import service_bridge.tools.board_trips_stub; "
         "assert 'psycopg' not in sys.modules"],
        timeout=30)
    assert r.returncode == 0


def test_rejection_note_warns_on_transitions_the_real_bridge_rejects():
    from service_bridge.tools.board_trips_stub import rejection_note
    assert rejection_note("HELD", "CANCELLED", "T-1") == "진짜 브리지는 거절: HELD→CANCELLED (T-1)"
    assert rejection_note("HELD", "RECEIVED", "T-1") == ""
    assert rejection_note("RECEIVED", "RECEIVED", "T-1") == ""


def test_stub_logs_rejected_transition_but_still_answers_applied(stub_env):
    c = stub_env()
    for status in ("ASSIGNED", "HELD"):
        req = ReportTrip.Request(trip_id="T-9", status=status)
        r = call(c, ReportTrip, "/bridge/report_trip", req)
        assert r.accepted and r.result == "APPLIED"
    req = ReportTrip.Request(trip_id="T-9", status="CANCELLED")
    r = call(c, ReportTrip, "/bridge/report_trip", req)
    assert r.accepted and r.result == "APPLIED"
