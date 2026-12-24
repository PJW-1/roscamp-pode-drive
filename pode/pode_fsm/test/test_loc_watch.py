"""달리는 중 위치 잃음 확인(loc_watch, ROS 없음): 지도 벽을 뚫고 지나간 빔의 비율과 이어진 시간."""
import math

import numpy as np
import pytest
from conftest import REPO
from loc_scan_sim import ANGLE_INC, ANGLE_MIN, MOUNT, RayMap, cast
from pode_fsm.loc_trust import WallMap, laser_pose
from pode_fsm.loc_watch import POSE_RECOVERED, POSE_SUSPECT, LocWatch, WallGrid, WatchParams, compare

V7 = REPO / "sim" / "fleet_gz_sim" / "maps" / "arena_v7_fine.yaml"
P = WatchParams()
SPOTS = [(0.64, 0.10, math.pi / 2), (0.64, 0.58, 0.0), (1.40, 0.58, math.pi), (1.80, 0.12, 2.0)]


@pytest.fixture(scope="module")
def arena():
    return RayMap.from_yaml(V7), WallGrid(WallMap.from_yaml(V7))


def ratio(arena, truth, said, peers=(), **kw):
    ranges = cast(arena[0], truth, peers=peers, **kw)
    return compare(arena[1], laser_pose(said, MOUNT), ranges, ANGLE_MIN, ANGLE_INC, 0.05, 12.0, P)[0]


@pytest.mark.parametrize("spot", SPOTS)
def test_a_right_pose_lets_almost_no_beam_through_the_walls(arena, spot):
    """선 자리가 맞으면 다른 로봇이 가려도(빔이 짧아질 뿐) 벽을 뚫는 빔은 거의 없다."""
    assert ratio(arena, spot, spot, noise=0.003) < 0.10
    beside = (spot[0] + 0.12 * math.cos(spot[2]), spot[1] + 0.12 * math.sin(spot[2]))
    assert ratio(arena, spot, spot, peers=[beside], noise=0.003) < 0.10


@pytest.mark.parametrize("spot", SPOTS)
def test_the_fitting_beams_tell_a_right_pose_from_a_lost_heading(arena, spot):
    ranges = cast(arena[0], spot, noise=0.003)
    fits = [compare(arena[1], laser_pose((*spot[:2], spot[2] + math.radians(d)), MOUNT), ranges, ANGLE_MIN, ANGLE_INC,
                    0.05, 12.0, P)[1] for d in (0, 60)]
    assert fits[0] > 0.9 and fits[1] < P.found_fit


@pytest.mark.parametrize("spot", SPOTS)
def test_a_small_error_stays_under_the_line(arena, spot):
    """주행 중 늘 있는 오차(3 cm, 3도)로는 멈추지 않는다."""
    said = (spot[0] + 0.03, spot[1], spot[2] + math.radians(3))
    assert ratio(arena, spot, said, noise=0.003) < P.lost_ratio


@pytest.mark.parametrize("spot", SPOTS)
def test_a_lost_heading_is_over_the_line(arena, spot):
    said = (*spot[:2], spot[2] + math.radians(60))
    assert ratio(arena, spot, said, noise=0.003) > P.lost_ratio


def test_a_pose_inside_a_wall_counts_as_all_through(arena):
    grid = arena[1]
    j, i = np.argwhere(grid.dist == 0.0)[0]
    at = (grid.origin_x + (i + 0.5) * grid.resolution, grid.origin_y + (j + 0.5) * grid.resolution)
    said = (at[0] - MOUNT[0], at[1], 0.0)
    assert ratio(arena, SPOTS[1], said) == 1.0


def test_too_few_beams_give_no_answer(arena):
    r = np.full(640, np.inf)
    r[:20] = 0.3
    assert compare(arena[1], laser_pose(SPOTS[1], MOUNT), r, ANGLE_MIN, ANGLE_INC, 0.05, 12.0, P) is None


def feed(watch, start, ratios, pose=(0.6, 0.1, 0.0)):
    """ratios: 뚫은 비율, 또는 (뚫은 비율, 맞은 비율). 하나면 나머지는 모두 맞은 것으로 본다."""
    return [watch.step(start + k, seen(r), pose) for k, r in enumerate(ratios)]


def seen(r):
    return r if r is None or isinstance(r, tuple) else (r, 1.0 - r)


def test_it_is_lost_after_three_seconds_over_the_line_and_says_where():
    w = LocWatch(P)
    assert feed(w, 0.0, [0.02, 0.30, 0.30, 0.30]) == [False] * 4 and not w.lost
    assert w.step(4.0, (0.30, 0.3), (0.6, 0.1, 0.0)) is True
    assert w.lost and w.note.startswith(f"{POSE_SUSPECT} through=0.30")
    assert "(0.60, 0.10, 0 deg)" in w.note


def test_one_good_look_starts_the_count_over():
    w = LocWatch(P)
    feed(w, 0.0, [0.30, 0.30, 0.30, 0.05, 0.30, 0.30, 0.30])
    assert not w.lost


def test_a_look_without_an_answer_starts_the_count_over_but_does_not_clear_a_lost_pose():
    w = LocWatch(P)
    feed(w, 0.0, [0.30, 0.30, None, 0.30, 0.30, 0.30])
    assert not w.lost
    feed(w, 6.0, [0.30, None, None, None, None, None])
    assert w.lost


def test_it_is_found_again_after_three_seconds_under_the_lower_line():
    w = LocWatch(P)
    feed(w, 0.0, [0.30] * 4)
    assert w.lost
    # 두 줄 사이(0.15 ~ 0.17)는 되찾은 것이 아니다
    feed(w, 4.0, [0.16] * 5)
    assert w.lost
    assert feed(w, 9.0, [0.05, 0.05, 0.05]) == [False] * 3
    assert w.step(12.0, (0.05, 0.9), (0.6, 0.1, 0.0)) is True
    assert not w.lost and w.note.startswith(POSE_RECOVERED)


def test_few_beams_through_is_not_enough_to_be_found_when_few_beams_fit():
    """1 m 틀린 자리에서도 벽을 뚫는 빔이 잠깐 적을 수 있다(movers_1의 551 ~ 555초): 맞는 빔도 많아야 되찾은 것이다."""
    w = LocWatch(P)
    feed(w, 0.0, [0.30] * 4)
    feed(w, 4.0, [(0.13, 0.53), (0.14, 0.59), (0.12, 0.61), (0.12, 0.57), (0.14, 0.57), (0.12, 0.59)])
    assert w.lost
    feed(w, 10.0, [(0.12, 0.66)] * 4)
    assert not w.lost


def test_a_pause_between_looks_starts_the_count_over():
    """스캔이나 자세가 끊긴 동안은 모르는 시간이라 이어진 것으로 세지 않는다."""
    w = LocWatch(P)
    w.step(0.0, (0.30, 0.3), (0, 0, 0))
    w.step(5.0, (0.30, 0.3), (0, 0, 0))
    assert not w.lost
