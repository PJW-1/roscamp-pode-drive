"""bridge_math 시험. Isaac과 ROS 없이 돈다: python -m pytest learning/isaac_ros2 -p no:cacheprovider"""

import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bridge_math as bm  # noqa: E402
import nav_check  # noqa: E402

START = (0.40, 0.49, 0.0)


def perfect_scan(base):
    x, y, yaw = bm.lidar_pose(base)
    return [bm.expected_hit(x, y, yaw + a)[0] for a in bm.ray_angles()]


def test_geometry_matches_the_learning_robot():
    pytest.importorskip("torch")
    sys.path.insert(0, str(HERE.parent / "goal_reach"))
    import task_spec as ts

    geo = ts.RobotGeometry()
    assert (bm.WHEEL_RADIUS, bm.WHEEL_SEPARATION) == (geo.wheel_radius, geo.wheel_separation)


def test_static_tf_adds_up_to_the_lidar_position():
    lidar = [tf for tf in bm.STATIC_TF if tf[1] != "base_link"]
    assert [sum(tf[2][i] for tf in lidar) for i in range(3)] == pytest.approx(bm.LIDAR_IN_BASE)


def test_twist_to_wheels():
    assert bm.twist_to_wheels(0.1, 0.0) == pytest.approx((0.1 / 0.028, 0.1 / 0.028))
    left, right = bm.twist_to_wheels(0.0, 0.5)
    assert left == -right and right > 0  # 왼쪽으로 돌 때 오른 바퀴가 앞으로


@pytest.mark.parametrize("v, w", [(0.1, 0.0), (0.0, 0.5), (0.1, -0.4)])
def test_wheel_odom_follows_the_commanded_arc(v, w):
    odom = bm.WheelOdom(3.0, -1.0)
    left, right = bm.twist_to_wheels(v, w)
    for i in range(1, 201):  # 2 s
        odom.update(3.0 + left * i * 0.01, -1.0 + right * i * 0.01)
    x = v * 2 if w == 0 else v / w * math.sin(w * 2)
    y = 0 if w == 0 else v / w * (1 - math.cos(w * 2))
    assert (odom.x, odom.y, odom.yaw) == pytest.approx((x, y, w * 2), abs=1e-5)


def test_limit_rate():
    assert bm.limit_rate(0.0, 0.1, 0.02) == 0.02
    assert bm.limit_rate(0.09, 0.1, 0.02) == 0.1
    assert bm.limit_rate(0.0, -0.1, 0.02) == -0.02


def test_rotate_and_yaw():
    half = math.radians(30) / 2
    q = (math.cos(half), 0.0, 0.0, math.sin(half))
    assert bm.yaw_of(*q) == pytest.approx(math.radians(30))
    assert bm.rotate(q, (1.0, 0.0, 0.5)) == pytest.approx((math.cos(half * 2), 0.5, 0.5))


def test_relative_is_seen_from_the_start_pose():
    got = bm.relative((1.0, 1.0, math.pi / 2), (1.0, 1.5, math.pi))
    assert got == pytest.approx((0.5, 0.0, math.pi / 2))


def test_wall_distances_from_the_start_pose():
    walls = bm.wall_distances(perfect_scan(START), START)
    assert {k: v["hit"] for k, v in walls.items()} == {k: k for k in walls}  # 상자에 가리지 않는 자리
    want = {"east": 1.98 - 0.383, "west": 0.383, "north": 0.49, "south": 0.49}
    assert {k: v["measured"] for k, v in walls.items()} == pytest.approx(want)


def test_boxes_hide_the_walls():
    assert bm.expected_hit(0.65, 0.49, -math.pi / 2) == (pytest.approx(0.29), "box1")
    assert bm.expected_hit(1.45, 0.49, math.pi / 2) == (pytest.approx(0.21), "box0")
    assert bm.expected_hit(1.45, 0.49, 0.0)[1] == "east"


def test_scan_errors_see_a_lidar_mounted_backwards():
    base = (0.9, 0.49, 3.0)
    good = perfect_scan(base)
    assert max(abs(e) for e, _ in bm.scan_errors(good, base)) < 1e-9
    turned = good[180:] + good[:180]
    assert max(abs(e) for e, _ in bm.scan_errors(turned, base)) > 0.1


def test_tf_chain():
    parents = {child: parent for parent, child, _, _ in bm.STATIC_TF}
    assert bm.tf_chain(parents, "rplidar_link", "odom") == []  # odom -> base_footprint가 빠짐
    parents["base_footprint"] = "odom"
    assert bm.tf_chain(parents, "rplidar_link", "odom") == ["odom", "base_footprint", "base_link", "rplidar_mount",
                                                            "rplidar_link"]


def test_window_rate_counts_the_whole_window():
    steady = [10 + 0.1 * i for i in range(101)]  # 10 ~ 20 s, 10 Hz
    assert bm.window_rate(steady, 10.0, 20.0) == (pytest.approx(10.0, abs=0.11), pytest.approx(0.1))
    assert bm.window_rate(steady[:50], 10.0, 20.0) == (pytest.approx(5.0), pytest.approx(5.1))  # 도중에 끊김
    assert bm.window_rate(steady[:30] + steady[34:], 10.0, 20.0)[1] == pytest.approx(0.5)  # 가운데 공백
    assert bm.window_rate(steady, 5.0, 20.0)[1] == pytest.approx(5.0)  # 늦게 시작
    assert bm.window_rate([1.0, 2.0], 10.0, 20.0) == (0.0, 10.0)  # 구간 밖의 것은 세지 않는다


GOOD_NAV = dict(result="STATUS_SUCCEEDED", sim_s=9.0, wall_s=9.0, goal_error_m=0.05, amcl_error_m=0.01,
                truth_age_s=0.03, truth_silent_s=0.03, tf_age_s=0.03, publishers={"/clock": 1, "sim/truth": 1})


def test_nav_verdict_passes_a_good_run():
    assert all(nav_check.checks(GOOD_NAV).values())


@pytest.mark.parametrize("bad, name", [
    (dict(result="STATUS_ABORTED"), "result"),
    (dict(wall_s=61.0), "time"),  # 시간이 넘어 취소를 기다리는 사이에 온 성공
    (dict(sim_s=61.0), "time"),
    (dict(goal_error_m=0.081), "goal"),
    (dict(amcl_error_m=0.031), "amcl"),
    (dict(truth_age_s=0.6), "truth is fresh"),
    (dict(truth_silent_s=0.6), "truth is fresh"),  # /clock과 함께 끊기면 두 시각의 차이는 그대로다
    (dict(tf_age_s=-0.6), "tf is fresh"),
    (dict(publishers={"/clock": 2, "sim/truth": 1}), "one bridge"),
])
def test_nav_verdict_fails(bad, name):
    checks = nav_check.checks(GOOD_NAV | bad)
    assert [n for n, ok in checks.items() if not ok] == [name]


def test_nav_verdict_fails_without_values():
    assert not any(nav_check.checks(dict(result="Nav2 not ready")).values())
