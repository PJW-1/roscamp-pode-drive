"""person_dodge: pode_fsm 노드 + FakeNav + 가짜 라이다 · 검출 · 지도. 규칙이 cmd_vel을 직접 내고, 끝나면 Nav2가 목표를 마친다."""
import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")
pytest.importorskip("nav2_msgs.action")
pytest.importorskip("vision_msgs.msg")

import dodge_scenes as ds  # noqa: E402
import numpy as np  # noqa: E402
from conftest import CONTRACT, wait_until  # noqa: E402
from fake_nav import FakeNav  # noqa: E402
from fleet_interfaces.action import MoveTo  # noqa: E402
from fleet_interfaces.msg import RobotState  # noqa: E402
from geometry_msgs.msg import Pose, Pose2D, PoseStamped, TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path  # noqa: E402
from pode_fsm.person_table import TURN_M  # noqa: E402
from probe import Probe  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose  # noqa: E402

START, END, SPOT = (0.60, 0.58), (1.75, 0.58), (1.30, 0.58)
RES, LIDAR = 0.02, (-0.017, 0.0, 0.0)


class World(Node):
    """로봇 하나와 사람 하나의 바닥. Nav2 대역이 몰지 않을 때는 cmd_vel로 움직인다. 카메라는 앞 ±31도, 라이다는 한 바퀴."""

    def __init__(self, fake):
        super().__init__("dodge_world")
        self.fake, self.person, self.cmd, self.cmds, self.gap = fake, None, (0.0, 0.0), [], math.inf
        self.late = 0.0  # 스캔을 이만큼 전에 찍은 것으로 낸다
        self.blind = False  # 카메라가 아무것도 못 본다
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.create_publisher(OccupancyGrid, "map_fine", latched)
        self.scan = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.det = self.create_publisher(Detection3DArray, "vision/detections", 5)
        self.path = self.create_publisher(Path, "plan_kept", 1)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 1)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.now(), "base_footprint", "rplidar_link"
        t.transform.translation.x, t.transform.rotation.w = LIDAR[0], 1.0
        self.fixed = StaticTransformBroadcaster(self)
        self.fixed.sendTransform(t)
        g = OccupancyGrid()
        g.info.resolution, g.info.width, g.info.height = RES, 110, 60
        g.info.origin.position.x = g.info.origin.position.y = -0.06
        x, y = (np.arange(n) * RES + RES / 2 - 0.06 for n in (110, 60))
        full = np.zeros((60, 110), dtype=bool)
        for x0, y0, x1, y1 in ds.BOXES:
            full |= (y[:, None] > y0) & (y[:, None] < y1) & (x > x0) & (x < x1)
        g.data = [int(v) for v in np.where(full, 100, 0).ravel()]
        self.map.publish(g)
        self.create_timer(0.02, self.move)
        self.create_timer(0.1, self.look)

    def now(self):
        return self.get_clock().now().to_msg()

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.cmds.append(self.cmd)

    def move(self):
        with self.fake.lock:
            p = self.fake.pose
            if self.fake.current is None:
                v, w = self.cmd
                p[0], p[1], p[2] = p[0] + 0.02 * v * math.cos(p[2]), p[1] + 0.02 * v * math.sin(p[2]), p[2] + 0.02 * w
            if self.person is not None:
                self.gap = min(self.gap, math.dist(p[:2], self.person))

    def look(self):
        with self.fake.lock:
            x, y, yaw = self.fake.pose
            stamp = self.now()
        who = None if self.person is None else np.array(self.person)
        at = np.array(ds.compose((x, y, yaw), LIDAR)[:2])
        m = LaserScan(angle_min=-math.pi, angle_increment=math.radians(1), range_min=0.05, range_max=12.0)
        when = Time.from_msg(stamp) - Duration(seconds=self.late)
        m.header.stamp, m.header.frame_id = when.to_msg(), "rplidar_link"
        m.ranges = [float(r) for r in ds.raycast(at, yaw + np.radians(np.arange(-180, 180)), ds.BOXES, who)]
        self.scan.publish(m)
        msg = Detection3DArray()
        msg.header.stamp, msg.header.frame_id = stamp, "base_footprint"
        if who is not None and not self.blind:
            b = ds.compose(ds.inverse((x, y, yaw)), (*who, 0.0))
            if abs(math.atan2(b[1], b[0])) < 0.54 and math.hypot(*b[:2]) < 1.0:
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id, hyp.hypothesis.score = "person", 0.9
                d = Detection3D(results=[hyp])
                d.header.stamp = stamp
                near = 1.0 - ds.PERSON_R / math.hypot(*b[:2])
                d.bbox.center.position.x, d.bbox.center.position.y = b[0] * near, b[1] * near
                msg.detections.append(d)
        self.det.publish(msg)
        line = Path()
        line.header.frame_id = "map"
        for px, py in ((x, y), END):
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y = px, py
            line.poses.append(p)
        self.path.publish(line)


def goal(mode):
    g = MoveTo.Goal(target_id="T", target_pose=Pose2D(x=END[0], y=END[1], theta=0.0), mode=mode)
    if not mode:
        for x, y in (START, END):
            p = Pose()
            p.position.x, p.position.y = x, y
            g.path.append(p)
    return g


def start(harness, **params):
    from pode_fsm.node import PodeFsmNode
    fake = harness.add(FakeNav(start=(*START, 0.0), speed=0.12))
    values = {"robot_id": "pode1", "contract_file": str(CONTRACT), "heartbeat_timeout_s": 0.0, "vision_link": True,
              "person_dodge": True, "horizon_cap_mps": 0.12, **params}
    fsm = harness.add(PodeFsmNode(parameter_overrides=harness.params(**values)))
    world, probe = harness.add(World(fake)), harness.add(Probe())
    assert probe.ready()
    probe.set_mode()
    assert wait_until(lambda: (s := probe.last_state()) is not None and s.state == RobotState.STATE_IDLE, 10.0)
    return fake, fsm, world, probe


def steps(probe):
    return {(s.state, s.local_yield) for _, s in probe.states}


@pytest.mark.parametrize("mode", ["", MoveTo.Goal.MODE_NAV_GOAL])
def test_it_stands_for_a_person_then_hands_over_and_goes_on_when_the_way_is_clear(harness, mode):
    fake, _, world, probe = start(harness)
    world.person = SPOT
    handle = probe.send(goal(mode))
    assert wait_until(lambda: (RobotState.STATE_RECOVERING, "wait") in steps(probe), 15.0)
    stood = next(t for t, s in probe.states if s.state == RobotState.STATE_RECOVERING)
    assert wait_until(lambda: (RobotState.STATE_BLOCKED, "handover") in steps(probe), 8.0)
    at, s = next((t, s) for t, s in probe.states if s.local_yield == "handover")
    assert 2.7 < at - stood < 4.5
    assert s.obstacle_kind == RobotState.OBSTACLE_PERSON and math.dist((s.obstacle_x, s.obstacle_y), SPOT) < 0.05
    assert fake.current is None and world.cmds and world.gap > 0.35
    world.person = None
    assert probe.result(handle, 30.0).result.success
    assert math.dist(fake.pose[:2], END) < 0.15 and len(fake.nav_goals if mode else fake.goals) >= 2
    count = len(world.cmds)
    assert world.cmds[-1] == (0.0, 0.0)
    assert not wait_until(lambda: len(world.cmds) > count, 0.5)  # 몰지 않는 동안은 내지 않는다


def test_it_moves_away_from_a_person_who_walks_up(harness):
    fake, _, world, probe = start(harness)
    fake.pose[0] = 1.00
    world.person = (1.60, 0.58)
    probe.send(goal(MoveTo.Goal.MODE_NAV_GOAL))
    assert wait_until(lambda: fake.nav_goals, 5.0)
    world.create_timer(0.05, lambda: setattr(world, "person", (max(world.person[0] - 0.003, 0.9), 0.58)))
    assert wait_until(lambda: (RobotState.STATE_RECOVERING, "backup") in steps(probe), 15.0)
    assert wait_until(lambda: min(v for v, _ in world.cmds) < -0.05, 3.0)


@pytest.mark.parametrize("movers", [True, False])
def test_a_person_the_camera_misses_is_avoided_only_with_movers(harness, movers):
    fake, _, world, probe = start(harness, person_dodge_movers=movers)
    fake.pose[0], world.blind = 1.00, True
    world.person = (1.60, 0.58)
    probe.send(goal(MoveTo.Goal.MODE_NAV_GOAL))
    assert wait_until(lambda: fake.nav_goals, 5.0)
    world.create_timer(0.05, lambda: setattr(world, "person", (max(world.person[0] - 0.003, 0.9), 0.58)))
    assert wait_until(lambda: bool(world.cmds), 8.0) is movers


@pytest.mark.parametrize("name", ["person_dodge_movers", "person_dodge_turn_room"])
def test_movers_and_the_turn_room_need_the_dodge(rclpy_session, harness, name):
    from pode_fsm.node import PodeFsmNode
    with pytest.raises(ValueError, match=f"{name} needs person_dodge"):
        PodeFsmNode(parameter_overrides=harness.params(
            robot_id="pode1", contract_file=str(CONTRACT), vision_link=True, **{name: True}))


@pytest.mark.parametrize("given, want", [({}, 0.0), ({"person_dodge_turn_room": True}, TURN_M)])
def test_room_to_turn_is_kept_only_when_asked(harness, given, want):
    _, fsm, _, _ = start(harness, **given)
    assert wait_until(lambda: fsm._fsm.pilot is not None, 10.0)
    assert fsm._fsm.pilot.table.cfg.turn_m == want


def test_scans_taken_long_ago_leave_the_old_wait_in_charge(harness):
    fake, fsm, world, probe = start(harness)
    world.late, world.person = 0.7, SPOT
    probe.send(goal(""))
    assert wait_until(lambda: (RobotState.STATE_BLOCKED, "") in steps(probe), 15.0)
    assert fsm._fsm.pilot is not None and not world.cmds and not [s for _, s in steps(probe) if s]


def test_off_neither_listens_nor_drives(harness):
    fake, fsm, world, probe = start(harness, person_dodge=False)
    assert world.count_subscribers("/scan") == 0 and world.count_subscribers("/map_fine") == 0
    assert world.count_publishers("/cmd_vel") == 0 and not fsm.get_parameter("person_dodge").value
    world.person = SPOT
    probe.send(goal(""))
    assert wait_until(lambda: (RobotState.STATE_BLOCKED, "") in steps(probe), 15.0)
    assert not [s for _, s in steps(probe) if s]


def test_it_needs_the_camera(rclpy_session, harness):
    from pode_fsm.node import PodeFsmNode
    with pytest.raises(ValueError, match="vision_link"):
        PodeFsmNode(parameter_overrides=harness.params(
            robot_id="pode1", contract_file=str(CONTRACT), person_dodge=True))
