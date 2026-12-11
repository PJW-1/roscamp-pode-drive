"""slowdown_cause.py 시험. 셈 단위 시험은 ROS 없이, 끝에서 끝 시험은 가짜 rosbag2 mcap으로 돈다.
  source /opt/ros/jazzy/setup.bash && python3 -m pytest -q results/2026-12-12/slowdown_cause/
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import slowdown_cause as sc  # noqa: E402

RES, ORG, N = 0.0125, -1.0, 160
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"


def grid(t=0.0, cells=(), frame="odom"):
    """cells: [(x, y, cost)] → 그 점이 든 칸에 OccupancyGrid 값으로."""
    d = np.zeros((N, N), dtype=np.int16)
    g = sc.Grid(t, ORG, ORG, RES, d, frame)
    for x, y, c in cells:
        i, j = g.cell(x, y)
        d[j, i] = sc.cost_to_occ(c)
    return g


def band(g, x0, x1, cost):
    """x0 ≤ 칸 중심 < x1인 열 전체를 cost로."""
    for i in range(N):
        cx = ORG + (i + 0.5) * RES
        if x0 <= cx < x1:
            g.data[:, i] = sc.cost_to_occ(cost)
    return g


def test_block_values_come_from_the_a3g_block():
    assert sc.read_block() == (56, 0.05)


@pytest.mark.parametrize("cost,stage", [(0, "free"), (1, "mid"), (128, "mid"), (252, "mid"),
                                        (253, "253"), (254, "254"), (255, "unk")])
def test_stage_boundaries_survive_the_publisher_translation(cost, stage):
    occ = sc.cost_to_occ(cost)
    assert sc.occ_stage(occ) == stage
    assert sc.cost_stage(sc.occ_to_cost(occ)) == stage


def test_publisher_table_matches_nav2():
    # Nav2 costmap_2d_publisher.cpp: 0→0, 253→99, 254→100, 255→-1, 1~252 → 1 + 97(i-1)/251
    assert [sc.cost_to_occ(c) for c in (0, 1, 252, 253, 254, 255)] == [0, 1, 98, 99, 100, -1]
    assert sc.occ_to_cost(98) == 252 and sc.occ_to_cost(1) == 1


def test_body_rectangle_rotates_with_the_robot():
    behind = grid(cells=[(-0.07, 0.0, 254)])  # 로봇 뒤 7 cm(직사각형 x -0.08 ~ 0.04 안)
    assert sc.body_max(behind, 0.0, 0.0, 0.0) == 254
    assert sc.body_max(behind, 0.0, 0.0, math.pi) == 0  # 돌면 앞 7 cm → 0.04 밖
    side = grid(cells=[(0.0, -0.07, 253)])
    assert sc.body_max(side, 0.0, 0.0, 0.0) == 0  # 옆 7 cm > 반폭 0.056
    assert sc.body_max(side, 0.0, 0.0, math.pi / 2) == 253  # 왼쪽으로 90° 돌면 그 점이 뒤 7 cm
    assert sc.body_max(grid(cells=[(0.0, 0.0, 200)]), 0.0, 0.0, 1.0) == sc.occ_to_cost(sc.cost_to_occ(200))


def test_rollout_takes_every_second_point_like_costcritic():
    pts = sc.rollout(0.0, 0.0, 0.0, 0.1, 0.0, 56, 0.05)
    assert len(pts) == 28
    assert pts[0][0] == pytest.approx(0.005) and pts[-1][0] == pytest.approx(0.005 * 55)
    turn = sc.rollout(0.0, 0.0, 0.0, 0.0, 1.0, 56, 0.05)
    assert all(p == (0.0, 0.0) for p in turn)


def test_stage_counts_split_at_252_253_254():
    g = grid()
    band(g, 0.0, 0.05, 252)
    band(g, 0.05, 0.10, 253)
    band(g, 0.10, 0.15, 254)
    pts = [(0.025, 0), (0.075, 0), (0.125, 0), (0.30, 0), (5.0, 0)]
    assert sc.stage_counts(g, pts) == {"254": 1, "253": 1, "mid": 1, "free": 1, "unk": 1}


def test_update_patches_the_last_full_grid():
    g = grid()
    u = sc.apply_update(g, 1.0, 2, 3, 2, 1, [100, 99])
    assert u.data[3, 2] == 100 and u.data[3, 3] == 99 and g.data[3, 2] == 0


def test_flicker_counts_each_lethal_flip_near_the_robot_across_a_shifted_window():
    a = grid(0.0, [(0.2, 0.0, 254)])
    b = grid(0.5)  # 그 칸이 비었다(1번)
    c = grid(1.0, [(0.2, 0.0, 254), (0.5, 0.5, 254)])  # 다시 254(2번), 먼 칸은 반경 밖
    c = sc.Grid(1.0, ORG + 4 * RES, ORG, RES, np.roll(c.data, -4, axis=1), "odom")  # 창이 4칸 옮겨감
    f = sc.Flicker([a, b, c])
    assert f.count(1.0, 0.0, 0.0) == 2
    assert f.count(0.6, 0.0, 0.0) == 1
    assert f.count(1.0, 0.0, 0.0, win=0.4) == 1


@pytest.mark.parametrize("vx,clear,goal_d,want", [
    (0.005, 0.12, 1.0, None),  # 멈춤
    (0.05, 0.0999, 1.0, None), (0.05, 0.10, 1.0, "slow"), (0.05, 0.1499, 1.0, "slow"), (0.05, 0.15, 1.0, None),
    (0.05, 0.12, 0.2999, None), (0.05, 0.12, 0.30, "slow"),  # goal 앞 0.3 m 뺌
    (0.0799, 0.12, 1.0, "slow"), (0.08, 0.12, 1.0, "fast"),
    (0.05, None, 1.0, None), (0.05, 0.12, None, None)])
def test_sample_split(vx, clear, goal_d, want):
    assert sc.classify(vx, clear, goal_d) == want


def test_verdict_rule():
    d = lambda hi, n: {"254": hi, "253": 0, "mid": 0, "free": n - hi, "unk": 0}
    assert sc.verdict(d(20, 100), d(10, 100))[0] == "비용 가설 지지"  # 정확히 2배
    assert sc.verdict(d(19, 100), d(10, 100))[0] == "지지 안 함"
    assert sc.verdict(d(1, 100), d(0, 100))[0] == "비용 가설 지지"
    assert sc.verdict(d(0, 100), d(0, 100))[0] == "지지 안 함"
    assert sc.verdict(d(0, 0), d(1, 100))[0] == "판정 못 함"


# ---- 가짜 bag 끝에서 끝 ----
def write_fake_bag(path: Path):
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from rclpy.serialization import serialize_message
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {"cmd_vel": "geometry_msgs/msg/Twist", "odom": "nav_msgs/msg/Odometry", "scan": "sensor_msgs/msg/LaserScan",
             "tf": "tf2_msgs/msg/TFMessage", "plan": "nav_msgs/msg/Path", "controller_selector": "std_msgs/msg/String",
             "local_costmap/costmap": "nav_msgs/msg/OccupancyGrid"}
    for i, (k, ty) in enumerate(types.items()):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=f"/pode2/{k}", type=ty, serialization_format="cdr"))
    ev = []

    def put(t, k, m):
        ev.append((t, k, m))

    put(0.5, "controller_selector", String(data=A3G))
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "map", "odom"
    tf.transform.rotation.w = 1.0
    put(0.2, "tf", TFMessage(transforms=[tf]))
    for k in range(1, 41):
        o = Odometry()
        o.header.frame_id, o.child_frame_id = "odom", "base_footprint"
        o.pose.pose.orientation.w = 1.0
        put(k * 0.1, "odom", o)

    def scan(t, r):
        s = LaserScan()
        s.header.frame_id = "laser"
        s.angle_min, s.angle_increment, s.range_min, s.range_max = -math.pi, math.pi / 4, 0.05, 8.0
        s.ranges = [r] * 8
        put(t, "scan", s)

    scan(0.9, 0.12)
    scan(2.0, 0.20)
    scan(2.9, 0.12)

    def plan(t, x):
        p = PathMsg()
        p.header.frame_id = "map"
        ps = PoseStamped()
        ps.pose.position.x = x
        p.poses = [ps]
        put(t, "plan", p)

    plan(0.8, 1.0)
    plan(3.0, 0.2)

    def costmap(t, g):
        m = OccupancyGrid()
        m.header.frame_id = "odom"
        m.info.resolution, m.info.width, m.info.height = RES, N, N
        m.info.origin.position.x = m.info.origin.position.y = ORG
        m.data = [int(v) for v in g.data.flatten()]
        put(t, "local_costmap/costmap", m)

    a = band(grid(), 0.10, 0.15, 253)
    costmap(1.0, a)
    # 깜빡임 칸: 로봇 왼쪽 0.2 m(반경 0.3 안). 직진 궤적(y = 0)과 몸 직사각형(|y| ≤ 0.056) 밖에 둔다
    b = band(grid(cells=[(0.0, 0.2, 254)]), 0.10, 0.15, 253)
    costmap(1.55, b)

    def cmd(t, vx):
        put(t, "cmd_vel", Twist(linear=type(Twist().linear)(x=vx)))

    cmd(1.5, 0.05)   # 느린: 28점 가운데 x 0.1025 ~ 0.1375의 8점이 253
    cmd(1.6, 0.10)   # 빠른: x 0.105 ~ 0.145의 5점이 253, 깜빡임 1
    cmd(1.7, 0.005)  # 멈춤 → 뺌
    cmd(2.1, 0.05)   # 라이다 0.20 → 뺌
    cmd(3.1, 0.05)   # plan 끝점 0.2 m → 뺌
    for t, k, m in sorted(ev, key=lambda e: e[0]):
        w.write(f"/pode2/{k}", serialize_message(m), int(t * 1e9))
    del w


def test_fake_bag_end_to_end(tmp_path):
    bag = tmp_path / "fake_bag"
    write_fake_bag(bag)
    out = tmp_path / "out"
    sc.main([str(bag), "--out", str(out)])
    text = (out / "report.md").read_text(encoding="utf-8")
    rows = (out / "samples_fake_bag.csv").read_text(encoding="utf-8").splitlines()
    assert len(rows) == 3  # 머리 + 표본 둘
    topics, _ = sc.read_bag(bag, "/pode2")
    got, dropped = sc.analyze(topics, 56, 0.05)
    assert dropped == {"no_costmap": 0, "no_plan_or_map_tf": 0, "no_odom": 0}
    slow, fast = got
    assert (slow["group"], slow["r253"], slow["r254"], slow["rfree"], slow["flicker"]) == ("slow", 8, 0, 20, 0)
    assert (fast["group"], fast["r253"], fast["r254"], fast["rfree"], fast["flicker"]) == ("fast", 5, 0, 23, 1)
    assert slow["controller"] == A3G and slow["costmap_age_s"] == 0.5 and fast["costmap_age_s"] == 0.05
    assert slow["body_cost"] == 0 and fast["body_cost"] == 0
    # 8/28 = 28.6 % < 2 × 5/28 → 지지 안 함
    assert "판정(criteria.md, FollowPathMPPI_G_settle_A3_e_f_g, bag 합침): **지지 안 함**" in text
    assert "| /pode2/local_costmap/costmap | 2 | 1.82 |" in text
