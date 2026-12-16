"""Pi 중계(가짜 로봇): 값 검사, 연결이 끊기면 정지, 요청이 없으면 정지. torch가 없어도 돈다."""
import pytest
from arm_stand_box.robot import Robot, RobotError
from fake_relay import FakeRelay, wait_until

FAR = [90.0, 0, 0, 0, 0, 0]


@pytest.fixture
def relay(request):
    made = FakeRelay(*getattr(request, "param", ("--dry-run-deg-per-s", "20")))
    yield made
    made.close()


def test_a_move_runs_and_stop_freezes_it(relay):
    robot = Robot("127.0.0.1", relay.port)
    assert robot.call("ping")["dry_run"] is True
    robot.call("move_to", angles=FAR, speed=20)
    wait_until(lambda: robot.call("get_angles")["angles"][0] > 2)
    assert robot.stop() is True
    where = robot.call("get_angles")["angles"]
    assert robot.call("is_moving")["moving"] is False
    assert where[0] < 60 and robot.call("get_angles")["angles"] == where
    robot.close()


def test_a_lost_client_stops_a_moving_robot(relay):
    robot = Robot("127.0.0.1", relay.port)
    robot.call("move_to", angles=FAR, speed=20)
    robot.close()
    state = relay.state()
    assert state["moving"] is False and state["log"][-1][0] == "stop"


def test_a_lost_client_sends_nothing_to_a_resting_robot(relay):
    robot = Robot("127.0.0.1", relay.port)
    robot.call("ping")
    robot.close()
    assert relay.state()["log"] == []


@pytest.mark.parametrize("relay", [("--dry-run-deg-per-s", "20", "--watchdog-s", "0.5")],
                         indirect=True)
def test_silence_while_moving_stops_the_robot(relay):
    robot = Robot("127.0.0.1", relay.port)
    robot.call("move_to", angles=FAR, speed=20)
    wait_until(lambda: any("watchdog" in line for line in relay.output), 5)
    assert robot.call("is_moving")["moving"] is False
    robot.close()


@pytest.mark.parametrize("command, values, why", [
    ("step", dict(angles=[16, 0, 0, 0, 0, 0], speed=30, seq=1), "over 15"),
    ("step", dict(angles=[1, 0, 0, 0, 0, 0], speed=99, seq=1), "speed"),
    ("step", dict(angles=[1, 0, 0, 0, 0, 0], speed=30), "seq"),
    ("move_to", dict(angles=[0, 141, 0, 0, 0, 0], speed=20), "J2"),
    ("move_to", dict(angles=[0, 0, 0], speed=20), "six"),
    ("move_to", dict(angles=[0, 0, 0, 0, 0, 0], speed=31), "speed"),
    ("release_all_servos", {}, "unknown cmd"),
])
def test_bad_requests_never_reach_the_robot(relay, command, values, why):
    robot = Robot("127.0.0.1", relay.port)
    with pytest.raises(RobotError, match=why):
        robot.call(command, **values)
    assert robot.call("dry_state")["log"] == []
    robot.close()


def test_an_old_step_number_is_refused(relay):
    robot = Robot("127.0.0.1", relay.port)
    robot.call("step", angles=[1, 0, 0, 0, 0, 0], speed=30, seq=5)
    with pytest.raises(RobotError, match="not after"):
        robot.call("step", angles=[2, 0, 0, 0, 0, 0], speed=30, seq=5)
    robot.close()


def test_a_silent_relay_times_out_and_late_answers_are_skipped(relay):
    robot = Robot("127.0.0.1", relay.port, timeout_s=0.3)
    relay.freeze()
    with pytest.raises(RobotError, match="get_angles"):
        robot.call("get_angles")
    assert robot.stop() is False
    relay.thaw()
    assert robot.call("ping")["dry_run"] is True       # 늦게 온 앞 응답이 아니라 ping의 답
    robot.close()
