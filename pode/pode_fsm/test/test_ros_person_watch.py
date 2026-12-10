"""사람 모형 판단 헤드리스: pode_fsm 노드 + FakeNav + 대역 감지(Detection3DArray).

네 경우를 고정 경로 다리와 nav_goal 다리 둘 다에서 본다.
사람이 길 위에 섰다가 기다림 안에 비킴 · 계속 있음 · 카트 · 비전 끊김."""
import math
import threading
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")
pytest.importorskip("nav2_msgs.action")
pytest.importorskip("vision_msgs.msg")

from conftest import CONTRACT, wait_until  # noqa: E402
from fake_nav import FakeNav  # noqa: E402
from fleet_interfaces.action import MoveTo  # noqa: E402
from fleet_interfaces.msg import RobotState  # noqa: E402
from geometry_msgs.msg import Pose, Pose2D  # noqa: E402
from probe import Probe  # noqa: E402
from rclpy.node import Node  # noqa: E402
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose  # noqa: E402

START, END = (0.35, 1.55), (0.35, 2.85)
SPOT = (0.35, 2.35)  # 길 위 사람 자리(시작에서 0.80, stop_m 0.65 밖)
FOV_RAD, RANGE_M = math.radians(35.0), 1.0  # 대역과 같은 70도, 1 m
WAIT_S = 2.0


class Vision(Node):
    """대역 감지: FakeNav 자세에서 본 물체를 base_footprint 틀로 10 Hz에 낸다."""

    def __init__(self, fake):
        super().__init__("vision_stand_in_test")
        self.fake = fake
        self.item: tuple[str, float, float] | None = None
        self.on = True
        self._lock = threading.Lock()
        self._pub = self.create_publisher(Detection3DArray, "vision/detections", 5)
        self.create_timer(0.1, self._publish)

    def put(self, kind, xy):
        with self._lock:
            self.item = (kind, *xy) if kind else None

    def _publish(self):
        with self._lock:
            item, on = self.item, self.on
        if not on:
            return
        # 실물 카메라처럼 찍은 시각(그때 TF로 나간 자세)을 감지 시각으로 쓴다
        seen = getattr(self.fake, "stamped_pose", None)
        if seen is None:
            return
        stamp, x, y, yaw = seen
        msg = Detection3DArray()
        msg.header.stamp = stamp
        msg.header.frame_id = "base_footprint"
        if item is not None:
            kind, ox, oy = item
            dx, dy = ox - x, oy - y
            bx = math.cos(yaw) * dx + math.sin(yaw) * dy
            by = -math.sin(yaw) * dx + math.cos(yaw) * dy
            if 0.0 < math.hypot(bx, by) <= RANGE_M and abs(math.atan2(by, bx)) <= FOV_RAD:
                det = Detection3D()
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id, hyp.hypothesis.score = kind, 1.0
                det.results.append(hyp)
                det.bbox.center.position.x, det.bbox.center.position.y = bx, by
                msg.detections.append(det)
        self._pub.publish(msg)


def line_goal(mode=""):
    goal = MoveTo.Goal(target_id="T", target_pose=Pose2D(x=END[0], y=END[1], theta=math.pi / 2))
    if mode:
        goal.mode = mode
        return goal
    for x, y in (START, END):
        p = Pose()
        p.position.x, p.position.y = x, y
        goal.path.append(p)
    return goal


MODES = [pytest.param("", id="fixed_path"), pytest.param(MoveTo.Goal.MODE_NAV_GOAL, id="nav_goal")]


def start(harness, **params):
    from pode_fsm.node import PodeFsmNode
    fake = harness.add(FakeNav(speed=0.2))
    values = dict(robot_id="pode1", contract_file=str(CONTRACT), heartbeat_timeout_s=0.0,
                  local_yield=False, recovery_attempts=0, blocked_after_s=3.0,
                  person_watch=True, person_wait_s=WAIT_S,
                  person_detour_zones="T:0,1,1,3")
    values.update(params)
    harness.add(PodeFsmNode(parameter_overrides=harness.params(**values)))
    vision = harness.add(Vision(fake))
    probe = harness.add(Probe())
    assert probe.ready()
    assert wait_until(lambda: (s := probe.last_state()) is not None
                      and s.state == RobotState.STATE_IDLE, 10.0)
    return fake, vision, probe


class Track:
    """물체까지 로봇 중심의 가장 가까운 거리를 잰다."""

    def __init__(self, fake, spot):
        self.fake, self.spot, self.min = fake, spot, math.inf
        self.on = True
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        while self.on:
            with self.fake.lock:
                x, y, _ = self.fake.pose
            self.min = min(self.min, math.dist((x, y), self.spot))
            time.sleep(0.01)


def place(fake, vision, kind="person"):
    fake.obstacle = SPOT  # 라이다(코스트맵)도 본다
    vision.put(kind, SPOT)
    return Track(fake, SPOT)


def remove(fake, vision):
    fake.obstacle = None
    vision.put(None, None)


def blocked_with(probe, kind, timeout=6.0):
    return wait_until(lambda: (s := probe.last_state()).state == RobotState.STATE_BLOCKED
                      and s.obstacle_kind == kind, timeout)


@pytest.mark.parametrize("mode", MODES)
def test_a_person_who_leaves_within_the_wait_lets_the_robot_go_on_the_same_path(harness, mode):
    fake, vision, probe = start(harness, person_wait_s=3.0)
    track = place(fake, vision)
    h = probe.send(line_goal(mode))
    assert blocked_with(probe, RobotState.OBSTACLE_PERSON)
    t_stop = time.monotonic()
    assert wait_until(lambda: fake.v == 0.0, 0.5), "cancel reached FakeNav"
    assert track.min >= 0.50, "stopped by vision before the lidar gap 0.25"
    time.sleep(1.0)
    remove(fake, vision)
    res = probe.result(h, timeout=15.0)
    assert res.result.success is True
    assert fake.plans == [], "no detour asked"
    assert time.monotonic() - t_stop < 3.0 + 8.0
    track.on = False


@pytest.mark.parametrize("mode", MODES)
def test_a_person_who_stays_is_passed_by_a_detour_after_the_wait(harness, mode):
    fake, vision, probe = start(harness, through_controller_id="FollowPathThrough")
    track = place(fake, vision)
    h = probe.send(line_goal(mode))
    assert blocked_with(probe, RobotState.OBSTACLE_PERSON)
    t_stop = time.monotonic()
    assert wait_until(lambda: fake.plans, WAIT_S + 3.0)
    asked = fake.plans[0][0] - t_stop
    assert WAIT_S - 0.3 <= asked <= WAIT_S + 1.0, asked
    res = probe.result(h, timeout=20.0)
    assert res.result.success is True
    assert len(fake.plans) == 1
    assert 0.15 <= track.min, track.min  # 코스트맵 팽창 0.15 밖으로 지났다
    # 우회 길은 through가 있어도 충돌 검사가 켜진 controller로
    assert "FollowPathGoal" in fake.controller_ids
    assert "FollowPathThrough" not in fake.controller_ids
    track.on = False


@pytest.mark.parametrize("mode", MODES)
def test_a_cart_is_passed_by_a_detour_without_the_person_wait(harness, mode):
    fake, vision, probe = start(harness, person_wait_s=5.0, person_cart_classes="cart",
                                through_controller_id="FollowPathThrough")
    track = place(fake, vision, kind="cart")
    h = probe.send(line_goal(mode))
    assert blocked_with(probe, RobotState.OBSTACLE_OBJECT)
    t_stop = time.monotonic()
    assert wait_until(lambda: fake.plans, 4.0)
    asked = fake.plans[0][0] - t_stop
    assert asked < 5.0 - 2.0, asked  # 카트는 사람 기다림(5 s)보다 훨씬 먼저 묻는다
    res = probe.result(h, timeout=20.0)
    assert res.result.success is True and track.min >= 0.15
    assert "FollowPathGoal" in fake.controller_ids
    assert "FollowPathThrough" not in fake.controller_ids
    track.on = False


@pytest.mark.parametrize("mode", MODES)
def test_without_vision_a_lidar_obstacle_on_the_path_is_taken_for_a_person(harness, mode):
    """비전이 처음부터 없음: 고정 경로는 라이다 장애물을 사람으로 보고 서고, 기다린 뒤 우회한다.
    nav_goal은 Nav2 길(plan)이 있어야 라이다로 보는데 FakeNav는 길을 내지 않아 지금처럼 라이다 틈에서 선다.
    """
    fake, vision, probe = start(harness, through_controller_id="FollowPathThrough")
    vision.on = False
    track = place(fake, vision)
    h = probe.send(line_goal(mode))
    if mode:
        assert wait_until(lambda: probe.last_state().state == RobotState.STATE_BLOCKED, 10.0)
        assert probe.last_state().obstacle_kind != RobotState.OBSTACLE_PERSON
        assert track.min == pytest.approx(0.25, abs=0.03), "the FakeNav lidar gap stopped it"
        assert fake.plans == []
        remove(fake, vision)
        assert probe.result(h, timeout=15.0).result.success is True
        track.on = False
        return
    assert blocked_with(probe, RobotState.OBSTACLE_PERSON)
    t_stop = time.monotonic()
    assert wait_until(lambda: fake.v == 0.0, 0.5)
    assert track.min >= 0.50, track.min
    assert wait_until(lambda: fake.plans, WAIT_S + 3.0)
    asked = fake.plans[0][0] - t_stop
    assert WAIT_S - 0.3 <= asked <= WAIT_S + 1.0, asked
    res = probe.result(h, timeout=20.0)
    assert res.result.success is True and track.min >= 0.15
    assert "FollowPathGoal" in fake.controller_ids
    assert "FollowPathThrough" not in fake.controller_ids
    track.on = False


@pytest.mark.parametrize("mode", MODES)
def test_vision_cut_while_waiting_keeps_standing_then_detours_like_for_a_person(harness, mode):
    fake, vision, probe = start(harness, through_controller_id="FollowPathThrough")
    track = place(fake, vision)
    h = probe.send(line_goal(mode))
    assert blocked_with(probe, RobotState.OBSTACLE_PERSON)
    t_stop = time.monotonic()
    time.sleep(0.5)
    vision.on = False
    assert wait_until(lambda: fake.plans, WAIT_S + 3.0)
    asked = fake.plans[0][0] - t_stop
    assert WAIT_S - 0.3 <= asked <= WAIT_S + 1.0, asked
    assert probe.last_state().obstacle_kind == RobotState.OBSTACLE_PERSON
    res = probe.result(h, timeout=20.0)
    assert res.result.success is True
    assert track.min >= 0.15, track.min
    assert "FollowPathGoal" in fake.controller_ids
    track.on = False
