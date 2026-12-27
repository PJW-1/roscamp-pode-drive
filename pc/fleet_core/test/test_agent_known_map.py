"""local costmap에 진열대가 안 보일 때도 회전 검사가 지도의 진열대를 보는가(12-24 Gazebo 접촉).

3대 시뮬의 스캔 거르개는 가운데 통로와 진열대 끝에서 진열대 5 cm 안의 점을 costmap에서 지운다. 아래 장면의 frame()은
with_site를 주지 않으면 진열대가 없는 costmap이다: 그 판과 같은 모습이다."""
import math
import random

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import drive, known_map
from fleet_core.agent_recovery.view import (
    FrozenGateway,
    can_turn,
    inside_held,
    snapshot,
    turn_in_place,
)
from fleet_core.coverage import FOOTPRINT
from fleet_core.fleet_map import load_fleet_map
from test_agent_local_map import frame

V7 = load_fleet_map("v7")
NORTH, SOUTH_WEST = V7.shelves[0], V7.shelves[1]
# 12-24 여섯 판에서 "turn right 90; forward 0.25"를 받아 준 때의 보고 자세(GA1 두 번, GA2b, GB1, GB2 두 번)
TOOK = ((0.643, 0.708, -6), (0.637, 0.710, -7), (0.642, 0.709, -7), (0.673, 0.709, -7), (0.651, 0.714, -6), (0.647, 0.714, -7))
TURN = "turn right 90; forward 0.25"
MIDDLE = (1.10, 0.579, 0.0)


def blind(pose, *points, **kw):
    """진열대가 보이지 않는 costmap을 가진 로봇."""
    x, y, deg = pose
    return frame((x, y, math.radians(deg)), ("HALL",), points, layout="v7", **kw)


def asked(f, steps):
    return FrozenGateway(f).drive("pode1", steps)


# ---- 회전 검사 ----
@pytest.mark.parametrize("pose", TOOK)
def test_the_turns_that_touched_the_shelf_are_refused(pose):
    f = blind(pose)
    assert not len(f.near.cells)  # 로봇에게는 아무것도 보이지 않는다
    result = asked(f, TURN)
    assert result.status == C.REJECTED and "touch" in result.detail


@pytest.mark.parametrize("pose", TOOK)
def test_the_fleet_no_longer_offers_or_expects_a_turn_there(pose):
    f = blind(pose)
    assert can_turn(f) is False and turn_in_place(f)["now"] is False
    moves = [m["steps"] for m in snapshot(f)["moves"]]
    assert not any(m.startswith("turn") for m in moves)
    assert moves or pose[0] == 0.673  # 이미 닿아 선 이 자세(GB1)에서는 내줄 움직임이 없다: 위치부터 다시 잡아야 한다
    for steps in moves:
        assert drive.check(f, drive.parse(steps), inside_held) == ""


def test_a_turn_in_the_middle_of_the_aisle_is_still_allowed():
    f = blind(MIDDLE)
    assert can_turn(f) and asked(f, "turn left 90; forward 0.10").status == C.REJECTED  # 앞으로 가면 진열대다
    assert asked(f, "turn left 180; forward 0.25").ok


def test_the_turn_part_of_move_to_is_checked_too():
    x, y = (NORTH[0] + NORTH[2]) / 2, NORTH[1] - 0.09
    goal = (x + 0.12 * math.cos(math.radians(60)), y - 0.12 * math.sin(math.radians(60)))
    assert FrozenGateway(blind((x, y, -60))).move_to("pode1", *goal).ok  # 그쪽을 보고 있어 돌지 않는다
    turned = FrozenGateway(blind((x, y, 0))).move_to("pode1", *goal)
    assert turned.status == C.REJECTED and "while it turns" in turned.detail


def test_the_straight_part_of_move_to_and_back_up_may_not_push_a_side_into_the_shelf():
    x, y = (NORTH[0] + NORTH[2]) / 2, NORTH[1] - 0.056 - 0.002  # 나란히 2 mm
    assert FrozenGateway(blind((x, y, 2))).move_to("pode1", x + 0.12, y + 0.12 * math.tan(math.radians(2))).status == C.REJECTED
    assert FrozenGateway(blind((x, y, -4))).back_up("pode1", 0.10).status == C.REJECTED  # 꼬리가 진열대 쪽으로 간다
    assert FrozenGateway(blind((x, y, 4))).back_up("pode1", 0.10).ok


# ---- 틀린 자리를 믿어 몸이 진열대와 겹쳐 보여도, 멀어지는 움직임은 막지 않는다 ----
def test_moves_that_leave_the_shelf_pass_even_when_the_believed_body_overlaps_it():
    f = blind((0.651, 0.714, -6))
    assert known_map.gap(V7, f.pose) < 0.0
    assert asked(f, "back 0.10").ok and asked(f, "back 0.10 left 30").ok
    assert asked(f, "forward 0.25 right 40").ok is False  # 꼬리가 진열대 쪽으로 돈다


def test_a_bend_that_swings_a_corner_into_the_shelf_is_refused():
    x0, y0, x1, _ = NORTH
    f = blind(((x0 + x1) / 2, y0 - 0.058, 0))
    assert asked(f, "forward 0.25").ok
    assert asked(f, "forward 0.25 left 60").status == C.REJECTED
    assert asked(f, "back 0.10").ok


# ---- 틈 재기 ----
def test_the_gap_is_the_distance_between_the_two_shapes_and_the_depth_when_they_overlap():
    x0, y0, x1, _ = NORTH
    x = (x0 + x1) / 2
    assert known_map.gap(V7, (x, y0 - 0.10, 0.0)) == pytest.approx(0.10 - 0.056)
    assert known_map.gap(V7, (x, y0 - 0.05, 0.0)) == pytest.approx(-0.006)
    assert known_map.gap(V7, (0.10, 0.5, 0.0)) == pytest.approx(0.10 - 0.076)  # 서쪽 벽
    assert known_map.gap(V7, (x0 - 0.10, y0 - 0.10, 0.0)) == pytest.approx(math.hypot(0.10 - 0.029, 0.10 - 0.056), abs=0.004)
    rng = random.Random(3)
    for _ in range(200):  # 겹치지 않으면 몸 겉면의 점(약 2 mm 간격)에서 가장 가까운 거리와 같다
        pose = (rng.uniform(0.1, 1.88), rng.uniform(0.1, 0.88), rng.uniform(-3.1, 3.1))
        got = known_map.gap(V7, pose)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        body = [(pose[0] + a * c - b * s, pose[1] + a * s + b * c) for a, b in FOOTPRINT]
        edge = [(p[0] + (q[0] - p[0]) * k / 40, p[1] + (q[1] - p[1]) * k / 40)
                for p, q in zip(body, body[1:] + body[:1], strict=True) for k in range(40)]
        bx0, by0, bx1, by1 = V7.bounds()
        far = min(min(math.hypot(max(r[0] - x, 0.0, x - r[2]), max(r[1] - y, 0.0, y - r[3])) for r in V7.shelves for x, y in edge),
                  min(min(x - bx0, bx1 - x, y - by0, by1 - y) for x, y in edge))
        assert got <= far + 1e-9 if far <= 0.0 else got == pytest.approx(far, abs=1e-3)


def test_the_overlap_depth_is_the_shortest_push_that_separates_them():
    """볼록한 두 모양의 겹친 깊이 = 모든 방향 가운데, 그 방향으로 떼어 놓는 데 드는 가장 짧은 거리."""
    rng, seen = random.Random(5), 0
    for _ in range(400):
        r = rng.choice(V7.shelves)
        pose = (rng.uniform(r[0] - 0.05, r[2] + 0.05), rng.uniform(r[1] - 0.05, r[3] + 0.05), rng.uniform(-3.1, 3.1))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        body = [(pose[0] + a * c - b * s, pose[1] + a * s + b * c) for a, b in FOOTPRINT]
        push = min(max(x * ux + y * uy for x, y in body) - min(x * ux + y * uy for x in (r[0], r[2]) for y in (r[1], r[3]))
                   for ux, uy in ((math.cos(math.radians(k / 2)), math.sin(math.radians(k / 2))) for k in range(720)))
        bx0, by0, bx1, by1 = V7.bounds()
        wall = min(min(x - bx0, bx1 - x, y - by0, by1 - y) for x, y in body)
        if push > 0.0 and wall > -push:  # 벽과 더 깊이 겹치는 자세는 벽의 깊이가 나온다
            seen += 1
            assert known_map.gap(V7, pose) == pytest.approx(-push, abs=1.5e-3)
    assert seen > 200
