"""비전 대역의 기하: 상자 면 위의 점 가운데 카메라 원뿔 안의 것만 고르는지 본다(ROS 없음)."""
import math

import pytest
from pode_avoidance.vision_cone import (
    OBJECT,
    PERSON,
    ROBOT,
    Box,
    Disc,
    box_from_marker,
    detections,
    disc_from_marker,
    face_points,
    make_cone,
    nearest_point,
    pode_box,
    seen_points,
    to_body,
    yaw_of,
)

CONE = make_cone(70.0, 1.0)
BOX = Box(x=0.5, y=0.0, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)  # 로봇 앞 0.5 m
STEP = 0.02


def test_a_box_straight_ahead_shows_only_its_near_face():
    points = seen_points([BOX], (0.0, 0.0, 0.0), CONE, STEP)
    assert points
    assert all(x == pytest.approx(0.44) for x, _, _ in points), "only the face toward the robot"
    ys = sorted({round(y, 6) for _, y, _ in points})
    assert ys[0] == pytest.approx(-0.06) and ys[-1] == pytest.approx(0.06)
    zs = sorted({round(z, 6) for _, _, z in points})
    assert zs[0] == pytest.approx(0.0) and zs[-1] == pytest.approx(0.12)
    assert all(abs(b - a) <= STEP + 1e-9 for a, b in zip(ys, ys[1:], strict=False))


def test_a_box_seen_from_a_corner_shows_two_faces():
    pose = (0.0, -0.5, math.atan2(0.5, 0.5))
    points = seen_points([BOX], pose, CONE, STEP)
    near_x = [p for p in points if p[0] == pytest.approx(0.44)]
    near_y = [p for p in points if p[1] == pytest.approx(-0.06)]
    assert len(near_x) > 7 and len(near_y) > 7, "both faces toward the robot"
    assert all(p in near_x or p in near_y for p in points), "nothing from the far faces"


@pytest.mark.parametrize("pose", [(0.0, 0.0, math.pi), (0.0, 0.0, math.pi / 2),
                                  (0.0, 0.0, -math.pi / 2)])
def test_a_box_behind_or_beside_the_camera_is_not_seen(pose):
    assert seen_points([BOX], pose, CONE, STEP) == []


def test_a_box_beyond_the_range_is_not_seen():
    far = Box(x=1.2, y=0.0, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)
    assert seen_points([far], (0.0, 0.0, 0.0), CONE, STEP) == []
    assert seen_points([far], (0.0, 0.0, 0.0), make_cone(70.0, 1.5), STEP)


def test_only_the_part_of_a_face_inside_the_cone_is_seen():
    wide = Box(x=0.5, y=0.0, yaw=0.0, size_x=0.1, size_y=2.0, height=0.1)
    points = seen_points([wide], (0.0, 0.0, 0.0), CONE, STEP)
    half = math.radians(35.0)
    assert points
    assert all(abs(math.atan2(y, x)) <= half + 1e-9 for x, y, _ in points)
    assert all(math.hypot(x, y) <= 1.0 + 1e-9 for x, y, _ in points)
    assert max(abs(y) for _, y, _ in points) == pytest.approx(0.45 * math.tan(half), abs=STEP)


def test_a_turned_box_has_its_faces_turned_too():
    turned = Box(x=0.0, y=0.0, yaw=math.pi / 4, size_x=0.2, size_y=0.2, height=0.1)
    corners = {(round(x, 6), round(y, 6)) for x, y, _ in face_points(turned, 0.2)}
    r = 0.1 * math.sqrt(2.0)
    assert (0.0, round(r, 6)) in corners and (round(r, 6), 0.0) in corners


def test_the_points_sit_on_the_box_height_from_its_marker_centre():
    box = box_from_marker(0.5, 0.0, 0.06, 0.0, 0.0, 0.0, 1.0, 0.12, 0.12, 0.12)
    assert box.base_z == pytest.approx(0.0) and box.height == pytest.approx(0.12)
    raised = box_from_marker(0.5, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0, 0.12, 0.12, 0.2)
    zs = [z for _, _, z in face_points(raised, STEP)]
    assert min(zs) == pytest.approx(0.4) and max(zs) == pytest.approx(0.6)


def test_the_yaw_comes_from_the_quaternion():
    assert yaw_of(0.0, 0.0, math.sin(0.3), math.cos(0.3)) == pytest.approx(0.6)
    box = box_from_marker(0.0, 0.0, 0.05, 0.0, 0.0, math.sin(-0.5), math.cos(-0.5), 1, 1, 0.1)
    assert box.yaw == pytest.approx(-1.0)


def test_points_in_the_robot_frame():
    pose = (1.0, 2.0, math.pi / 2)
    [(x, y, z)] = to_body([(1.0, 2.5, 0.1)], pose)
    assert (x, y, z) == pytest.approx((0.5, 0.0, 0.1))
    [(x, y, _)] = to_body([(0.5, 2.0, 0.0)], pose)
    assert (x, y) == pytest.approx((0.0, 0.5))


def test_no_boxes_no_points():
    assert seen_points([], (0.0, 0.0, 0.0), CONE, STEP) == []


@pytest.mark.parametrize("fov, reach", [(0.0, 1.0), (180.0, 1.0), (70.0, 0.0),
                                        (float("nan"), 1.0), (70.0, float("inf"))])
def test_a_cone_must_be_a_forward_cone(fov, reach):
    with pytest.raises(ValueError):
        make_cone(fov, reach)


def test_a_step_must_be_positive():
    with pytest.raises(ValueError, match="step_m"):
        face_points(BOX, 0.0)


# ---- 판단 결과(종류 · 가장 가까운 표면 점) ----
ORIGIN = (0.0, 0.0, 0.0)


def _one(found):
    assert len(found) == 1
    return found[0]


def test_nothing_in_view_gives_an_empty_list():
    assert detections([], [], [], ORIGIN, CONE, STEP) == []
    behind = Box(x=-0.5, y=0.0, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)
    assert detections([behind], [Disc(0.0, 0.6, 0.04)], [], ORIGIN, CONE, STEP) == []


def test_a_box_ahead_is_an_object_at_its_nearest_face_point():
    kind, x, y = _one(detections([BOX], [], [], ORIGIN, CONE, STEP))
    assert kind == OBJECT
    assert (x, y) == pytest.approx((0.44, 0.0))


def test_an_object_on_the_left_has_a_positive_y():
    left = Box(x=0.5, y=0.3, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)
    kind, x, y = _one(detections([left], [], [], ORIGIN, CONE, STEP))
    assert (kind, x, y) == (OBJECT, pytest.approx(0.44), pytest.approx(0.24))
    right = Box(x=0.5, y=-0.3, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)
    assert _one(detections([right], [], [], ORIGIN, CONE, STEP))[2] == pytest.approx(-0.24)


def test_a_cylinder_is_a_person_at_its_nearest_rim_point():
    person = disc_from_marker(0.6, 0.0, 0.08)
    assert person == Disc(0.6, 0.0, 0.04)
    kind, x, y = _one(detections([], [person], [], ORIGIN, CONE, STEP))
    assert (kind, x, y) == (PERSON, pytest.approx(0.56), pytest.approx(0.0))
    side = Disc(0.6, 0.3, 0.04)
    _, x, y = _one(detections([], [side], [], ORIGIN, CONE, STEP))
    d = math.hypot(0.6, 0.3)
    assert (x, y) == pytest.approx((0.6 * (d - 0.04) / d, 0.3 * (d - 0.04) / d))


def test_another_pode_is_a_robot_at_its_nearest_body_point():
    # 마주 보는 Pode(yaw pi): 몸 가운데는 바퀴 축 뒤 0.018 m, 몸 길이 0.116 m
    peer = pode_box(0.6, 0.0, math.pi)
    kind, x, y = _one(detections([], [], [peer], ORIGIN, CONE, STEP))
    assert (kind, x, y) == (ROBOT, pytest.approx(0.6 + 0.018 - 0.058), pytest.approx(0.0))


def test_outside_the_cone_or_beyond_the_range_is_left_out():
    far = Box(x=1.2, y=0.0, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)
    assert detections([far], [Disc(1.1, 0.0, 0.04)], [], ORIGIN, CONE, STEP) == []
    assert len(detections([far], [], [], ORIGIN, make_cone(70.0, 1.5), STEP)) == 1
    beside = Box(x=0.0, y=0.5, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)
    assert detections([beside], [Disc(0.1, -0.5, 0.04)], [], ORIGIN, CONE, STEP) == []


def test_a_long_box_half_outside_uses_the_nearest_point_inside_the_cone():
    # 가장 가까운 점 (0.1, 0.45)은 원뿔 밖이다. 원뿔 안 부분의 가장 가까운 점은 (0.45/tan35°, 0.45)
    long = Box(x=0.5, y=0.5, yaw=0.0, size_x=0.8, size_y=0.1, height=0.1)
    kind, x, y = _one(detections([long], [], [], ORIGIN, CONE, STEP))
    assert kind == OBJECT
    assert (x, y) == pytest.approx((0.45 / math.tan(math.radians(35.0)), 0.45), abs=STEP)


def test_each_thing_in_view_is_one_detection_nearest_first():
    found = detections([BOX], [Disc(0.3, 0.1, 0.04)], [pode_box(0.8, -0.2, 0.0)],
                       ORIGIN, CONE, STEP)
    assert [kind for kind, _, _ in found] == [PERSON, OBJECT, ROBOT]


def test_detections_are_in_the_robot_frame():
    box = Box(x=1.0, y=2.5, yaw=0.0, size_x=0.12, size_y=0.12, height=0.12)
    _, x, y = _one(detections([box], [], [], (1.0, 2.0, math.pi / 2), CONE, STEP))
    assert (x, y) == pytest.approx((0.44, 0.0))


def test_nearest_point_of_a_turned_box_and_of_a_disc():
    turned = Box(x=1.0, y=0.0, yaw=math.pi / 4, size_x=0.2, size_y=0.2, height=0.1)
    assert nearest_point(turned, (0.0, 0.0)) == pytest.approx((1.0 - 0.1 * math.sqrt(2.0), 0.0))
    assert nearest_point(Disc(1.0, 1.0, 0.5), (1.0, 0.0)) == pytest.approx((1.0, 0.5))
