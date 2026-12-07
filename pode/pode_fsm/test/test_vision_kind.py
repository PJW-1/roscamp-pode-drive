"""비전 판단 결과(vision/detections)로 BLOCKED의 obstacle_kind를 고르는 규칙. ROS 없이 본다."""
import math
from types import SimpleNamespace as NS

import pytest
from pode_fsm.vision_kind import (
    UNKNOWN,
    VisionParams,
    blocked_kind,
    from_msg,
    is_unknown,
    kind_at,
)

P = VisionParams(stale_s=0.5, score_min=0.5, match_m=0.15)
NOW = 100.0
# 로봇은 map (1, 2)에서 +x를 본다
POSE = (1.0, 2.0, 0.0)


def det(kind, score, x, y):
    return (kind, score, x, y)


def fresh(*items):
    return (NOW - 0.1, tuple(items))


def test_off_keeps_unknown_even_with_a_person_at_the_point():
    rx = fresh(det("person", 0.9, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, None, NOW) == UNKNOWN


def test_nothing_received_is_unknown():
    assert blocked_kind((1.3, 2.0), POSE, None, P, NOW) == UNKNOWN


def test_a_person_near_the_blocked_point_is_person():
    rx = fresh(det("person", 0.9, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == "person"


@pytest.mark.parametrize("kind", ["object", "robot"])
def test_object_and_robot_pass_through(kind):
    rx = fresh(det(kind, 0.9, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == kind


def test_stale_message_is_unknown():
    rx = (NOW - 0.51, (det("person", 0.9, 0.3, 0.0),))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == UNKNOWN
    assert is_unknown(rx, NOW, P.stale_s)


def test_no_pose_is_unknown():
    rx = fresh(det("person", 0.9, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), None, rx, P, NOW) == UNKNOWN


@pytest.mark.parametrize("lost", ["camera_lost", "scan_lost"])
def test_lost_marker_is_unknown(lost):
    rx = fresh(det("person", 0.9, 0.3, 0.0), det(lost, 0.0, 0.0, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == UNKNOWN
    assert is_unknown(rx, NOW, P.stale_s)


def test_fresh_empty_message_is_known_but_matches_nothing():
    rx = fresh()
    assert not is_unknown(rx, NOW, P.stale_s)
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == UNKNOWN


def test_is_unknown_without_any_message():
    assert is_unknown(None, NOW, P.stale_s)


def test_low_score_is_unknown():
    rx = fresh(det("person", 0.49, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == UNKNOWN


def test_nan_score_is_unknown():
    rx = fresh(det("person", math.nan, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == UNKNOWN


def test_unknown_class_is_not_taken():
    rx = fresh(det("unknown", 0.0, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == UNKNOWN


def test_outside_match_distance_is_unknown():
    rx = fresh(det("person", 0.9, 0.3 + 0.16, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == UNKNOWN


def test_the_nearest_match_wins():
    rx = fresh(det("object", 0.9, 0.40, 0.0), det("person", 0.9, 0.32, 0.0))
    assert blocked_kind((1.3, 2.0), POSE, rx, P, NOW) == "person"


def test_left_is_plus_y_after_turning_to_the_map():
    # 로봇이 map +y(90도)를 보면 왼쪽(+y)은 map -x다
    pose = (1.0, 2.0, math.pi / 2)
    rx = fresh(det("robot", 0.9, 0.0, 0.3))
    assert kind_at((0.7, 2.0), pose, rx[1], P) == "robot"
    assert kind_at((1.3, 2.0), pose, rx[1], P) == UNKNOWN


def test_pose_with_stamp_is_accepted():
    rx = fresh(det("person", 0.9, 0.3, 0.0))
    assert blocked_kind((1.3, 2.0), POSE + ("stamp",), rx, P, NOW) == "person"


def _msg(*dets):
    def one(kind, score, x, y):
        hyp = NS(hypothesis=NS(class_id=kind, score=score))
        return NS(results=[hyp], bbox=NS(center=NS(position=NS(x=x, y=y, z=0.0))))
    return NS(detections=[one(*d) for d in dets])


def test_from_msg_reads_first_result_and_position():
    msg = _msg(("person", 0.8, 0.4, -0.1), ("camera_lost", 0.0, 0.0, 0.0))
    assert from_msg(msg) == (("person", 0.8, 0.4, -0.1), ("camera_lost", 0.0, 0.0, 0.0))


def test_from_msg_skips_detections_without_results():
    msg = _msg(("object", 0.7, 0.2, 0.0))
    msg.detections.append(NS(results=[], bbox=NS(center=NS(position=NS(x=0.1, y=0.0, z=0.0)))))
    assert from_msg(msg) == (("object", 0.7, 0.2, 0.0),)
