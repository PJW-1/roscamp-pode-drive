"""loc_watch를 켠 pode_fsm 노드: 달리는 중 스캔이 지도와 어긋나면 서서 LOCALIZING과 POSE_SUSPECT를 알리고, 다시 맞으면 푼다."""
import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")
pytest.importorskip("nav2_msgs.action")

from conftest import CONTRACT, wait_until  # noqa: E402
from fake_nav import FakeNav  # noqa: E402
from fleet_interfaces.msg import RobotState  # noqa: E402
from loc_scan_sim import RayMap, cast  # noqa: E402
from probe import Probe, lane_goal  # noqa: E402
from test_ros_loc_trust import START, MapAndScan, room  # noqa: E402


class Follow(MapAndScan):
    """로봇이 믿는 자리에 off를 더한 곳에서 본 스캔을 낸다: off가 0이면 자리가 맞다."""

    def __init__(self, fake):
        super().__init__(START)
        self.fake, self.off, self.walls = fake, (0.0, 0.0, 0.0), RayMap(room())

    def _send(self):
        if not hasattr(self, "walls"):
            return
        with self.fake.lock:
            pose = tuple(self.fake.pose)
            stamp = self.get_clock().now().to_msg()
        at = tuple(a + b for a, b in zip(pose, self.off, strict=True))
        self._scan.ranges = [float(r) for r in cast(self.walls, at, mount=(0.0, 0.0, 0.0))]
        self._scan.header.stamp = stamp
        self._pub.publish(self._scan)


def start(harness, on=True, speed=0.5):
    from pode_fsm.node import PodeFsmNode
    fake = harness.add(FakeNav(start=START, speed=speed))
    world = harness.add(Follow(fake))
    params = harness.params(robot_id="pode1", contract_file=str(CONTRACT), heartbeat_timeout_s=0.0,
                            local_yield=False, loc_watch=on)
    harness.fsm = harness.add(PodeFsmNode(parameter_overrides=params))
    probe = harness.add(Probe())
    assert probe.ready()
    probe.set_mode()
    assert wait_until(lambda: is_state(probe, RobotState.STATE_IDLE), 15.0)
    return fake, world, probe


def is_state(probe, state):
    s = probe.last_state()
    return s is not None and s.state == state


def test_a_pose_lost_while_driving_stops_the_robot_and_a_found_one_lets_it_go(harness):
    fake, world, probe = start(harness, speed=0.03)
    handle = probe.send(lane_goal(["P-3", "P-4"]))
    # 맞는 동안에는 헛경보 없이 달린다
    assert not wait_until(lambda: not is_state(probe, RobotState.STATE_MOVING) and len(probe.states) > 5
                          and probe.last_state().state == RobotState.STATE_LOCALIZING, 5.0)
    world.off = (0.0, 0.0, math.radians(60))
    result = probe.result(handle, 12.0)
    assert not result.result.success and result.result.reason == "NAV_ABORTED"
    assert wait_until(lambda: is_state(probe, RobotState.STATE_LOCALIZING), 2.0)
    assert probe.last_state().detail.startswith("POSE_SUSPECT through=")
    assert (probe.last_state().pose.x, probe.last_state().pose.y) == (0.0, 0.0)  # 틀린 자리는 보내지 않는다
    assert wait_until(lambda: fake.current is None, 2.0)
    refused = probe.result(probe.send(lane_goal(["P-3", "P-4"])), 5.0)
    assert refused.result.reason == "NAV_UNAVAILABLE"
    world.off = (0.0, 0.0, 0.0)
    assert wait_until(lambda: is_state(probe, RobotState.STATE_IDLE), 12.0)
    assert probe.last_state().detail.startswith("POSE_RECOVERED")


def test_a_dock_run_by_another_node_is_not_judged_until_it_ends(harness):
    """도킹은 pode_dock(시뮬은 대역)이 몬다: 그동안은 서지도 않으면서 LOCALIZING이라고 알리지 않는다."""
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from pode_fsm.loc_watch_ros import STATUS_QOS
    from rclpy.node import Node
    fake, world, probe = start(harness)
    dock = harness.add(Node("dock_status"))
    pub = dock.create_publisher(GoalStatusArray, "/pode1/dock/_action/status", STATUS_QOS)
    pub.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
    assert wait_until(lambda: pub.get_subscription_count() > 0, 5.0)
    assert not wait_until(lambda: False, 1.5)
    world.off = (0.0, 0.0, math.radians(60))
    assert not wait_until(lambda: is_state(probe, RobotState.STATE_LOCALIZING), 6.0)
    pub.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_SUCCEEDED)]))
    assert wait_until(lambda: is_state(probe, RobotState.STATE_LOCALIZING), 8.0)


def test_the_watch_is_off_by_default_and_a_wrong_pose_goes_unseen(harness):
    fake, world, probe = start(harness, on=False)
    assert harness.fsm._loc_watch is None
    world.off = (0.0, 0.0, math.radians(60))
    assert not wait_until(lambda: is_state(probe, RobotState.STATE_LOCALIZING), 6.0)


@pytest.mark.parametrize("measures", [True, False])
def test_it_says_which_thread_it_runs_on_once_it_has_measured(harness, monkeypatch, measures):
    """cpu_log.py는 스레드마다 CPU를 번호로 남긴다: 이 확인만의 CPU를 재려면 그 번호를 알아야 한다.
    실물 시험은 이 줄로 기능이 켜졌는지도 본다: 지도나 스캔이 없어 못 재면 적지 않는다."""
    import threading

    from pode_fsm import loc_watch_ros
    said, seen = [], set()
    look = loc_watch_ros.LocWatchIO._look

    def spy(self):
        seen.add(threading.get_native_id())
        look(self)
    monkeypatch.setattr(loc_watch_ros.LocWatchIO, "_look", spy)
    monkeypatch.setattr(loc_watch_ros.LocWatchIO, "_say", lambda self, text: said.append(text))
    if not measures:
        monkeypatch.setattr(loc_watch_ros.LocWatchIO, "_on_map", lambda self, msg: None)
    start(harness)
    assert wait_until(lambda: len(seen) > 0, 5.0) and not wait_until(lambda: False, 2.5)
    [tid] = seen
    assert [t for t in said if "thread" in t] == ([f"pose watch thread {tid}"] if measures else [])


def test_without_scans_the_robot_is_not_stopped(harness):
    """라이다가 끊기면 모르는 것이지 잃은 것이 아니다."""
    fake, world, probe = start(harness)
    world._left = 0
    world._send = lambda: None
    harness.executor.remove_node(world)
    assert not wait_until(lambda: is_state(probe, RobotState.STATE_LOCALIZING), 6.0)
