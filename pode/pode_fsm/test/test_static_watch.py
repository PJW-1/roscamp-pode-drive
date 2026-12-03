"""FollowWall static_watch 신호를 받은 판단(TT-75).

설계 docs/design_cleaner_static_obstacle_2026-12-03.md 3 · 4.1절.
감지기가 "있음"이면 서 있을 때 자가 복구 없이 BLOCKED, 보고 점은 감지기 점.
진행 없음이면 NO_PROGRESS로 끝낸다.
끼임 의심(suspect) 중이나 그 뒤 suspect_grace_s 안에 온 FollowPath 성공도 NO_PROGRESS다.
신호를 받지 않으면(기본) 지금과 같다. ROS 없이 돈다.
"""
import pytest
from pode_fsm.core import BLOCKED, IDLE, MOVING, RECOVERING, CancelNav, Finish, FsmParams
from pode_fsm.results import NO_PROGRESS
from test_core import (
    BEHIND,
    DRIVING,
    STILL,
    STUCK,
    backups,
    kinds,
    move,
    no_obstacle,
    ready,
    sends,
    stand,
)

BOX = (0.35, 1.95)


def watch(fsm, t, obstacle=False, point=None, suspect=False, no_progress=False):
    return fsm.see_static_watch(t, obstacle, point, suspect, no_progress)


def stand_watched(fsm, t0, pose, seen=no_obstacle):
    """t0부터 1초 넘게 서 있고, 그동안 감지기는 BOX를 본다(costmap은 seen)."""
    cmds = []
    for t in (t0, t0 + 0.5, t0 + 1.05):
        fsm.heartbeat(t)
        watch(fsm, t, True, BOX)
        cmds = fsm.tick(t, pose, STILL, seen)
    return cmds


def finishes(cmds):
    return [c for c in cmds if isinstance(c, Finish)]


def test_defaults():
    p = FsmParams()
    assert p.suspect_grace_s == 1.0
    assert p.static_watch_timeout_s == 1.5


# ---- 감지기 "있음": 자가 복구 없이 BLOCKED, 점은 감지기 점 ----
def test_a_watched_obstacle_reports_blocked_without_backing_up():
    fsm = ready()
    move(fsm, "g1", 0.0)
    cmds = stand_watched(fsm, 1.0, STUCK)
    assert backups(cmds) == [] and fsm.state() == BLOCKED
    assert fsm.static_point(2.05) == BOX


def test_a_watched_obstacle_blocks_even_if_the_costmap_sees_nothing():
    fsm = ready()
    move(fsm, "g1", 0.0)
    stand_watched(fsm, 1.0, STUCK, seen=no_obstacle)
    assert fsm.state() == BLOCKED and fsm.is_running("g1")


def test_without_the_watch_the_costmap_obstacle_still_backs_up():
    fsm = ready()
    move(fsm, "g1", 0.0)
    cmds = stand(fsm, 1.0, STUCK)
    assert kinds(cmds) == ["CancelNav", "BackUp"] and fsm.state() == RECOVERING


def test_an_aborted_follow_path_with_a_watched_obstacle_waits_without_backing_up():
    fsm = ready()
    [send] = sends(move(fsm, "g1", 0.0))
    fsm.heartbeat(2.0)
    watch(fsm, 2.0, True, BOX)
    fsm.tick(2.0, STUCK, STILL, no_obstacle)
    cmds = fsm.nav_result(send.seq, "aborted", 2.1, STUCK, no_obstacle)
    assert backups(cmds) == [] and finishes(cmds) == []
    assert fsm.is_running("g1")


def test_the_watched_obstacle_clears_and_the_goal_goes_on():
    fsm = ready()
    move(fsm, "g1", 0.0)
    stand_watched(fsm, 1.0, STUCK)
    assert fsm.state() == BLOCKED
    for k in range(12):
        t = 2.2 + 0.1 * k
        fsm.heartbeat(t)
        watch(fsm, t, False)
        fsm.tick(t, STUCK, STILL, no_obstacle)
    fsm.heartbeat(3.5)
    fsm.tick(3.5, (0.35, 1.90, 1.5708), DRIVING, no_obstacle)
    assert fsm.is_running("g1") and fsm.static_point(3.5) is None


def test_a_stale_watch_is_ignored():
    fsm = ready()
    move(fsm, "g1", 0.0)
    watch(fsm, 0.5, True, BOX)
    assert fsm.static_point(1.9) == BOX
    assert fsm.static_point(2.1) is None
    cmds = stand(fsm, 2.0, STUCK)
    assert kinds(cmds) == ["CancelNav", "BackUp"]


# ---- 진행 없음 ----
def test_no_progress_ends_the_goal():
    fsm = ready()
    move(fsm, "g1", 0.0)
    fsm.heartbeat(1.0)
    fsm.tick(1.0, STUCK, DRIVING, no_obstacle)
    cmds = watch(fsm, 1.1, suspect=True, no_progress=True)
    assert Finish("g1", False, NO_PROGRESS) in cmds and CancelNav() in cmds
    assert not fsm.has_goal() and fsm.state() == IDLE


def test_a_success_during_a_suspicion_is_no_progress():
    fsm = ready()
    [send] = sends(move(fsm, "g1", 0.0))
    fsm.heartbeat(1.0)
    fsm.tick(1.0, STUCK, DRIVING, no_obstacle)
    watch(fsm, 1.2, suspect=True)
    target = (0.80, 2.05, 0.0)
    cmds = fsm.nav_result(send.seq, "succeeded", 1.5, target, no_obstacle)
    assert finishes(cmds) == [Finish("g1", False, NO_PROGRESS)]


def test_a_success_shortly_after_a_suspicion_is_no_progress():
    fsm = ready()
    [send] = sends(move(fsm, "g1", 0.0))
    watch(fsm, 1.0, suspect=True)
    watch(fsm, 1.3, suspect=False)
    cmds = fsm.nav_result(send.seq, "succeeded", 2.2, (0.80, 2.05, 0.0), no_obstacle)
    assert finishes(cmds) == [Finish("g1", False, NO_PROGRESS)]


def test_a_success_well_after_a_suspicion_is_a_success():
    fsm = ready()
    [send] = sends(move(fsm, "g1", 0.0))
    watch(fsm, 1.0, suspect=True)
    watch(fsm, 1.3, suspect=False)
    fsm.heartbeat(3.0)
    cmds = fsm.nav_result(send.seq, "succeeded", 3.0, (0.80, 2.05, 0.0), no_obstacle)
    assert finishes(cmds) == [Finish("g1", True, "")]


# ---- 감지기를 켜면 성공을 success_hold_s 미뤄, 결과보다 늦게 온 의심도 본다 ----
def test_defaults_for_the_success_hold():
    p = FsmParams()
    assert p.static_watch is False
    assert p.success_hold_s == 0.3


def _succeed(fsm, send, t):
    return fsm.nav_result(send.seq, "succeeded", t, (0.80, 2.05, 0.0), no_obstacle)


def _tick(fsm, t):
    fsm.heartbeat(t)
    return fsm.tick(t, (0.80, 2.05, 0.0), STILL, no_obstacle)


def test_a_suspicion_arriving_after_the_success_is_no_progress():
    fsm = ready(static_watch=True)
    [send] = sends(move(fsm, "g1", 0.0))
    assert finishes(_succeed(fsm, send, 2.0)) == []
    assert fsm.is_running("g1")
    # FollowWall은 결과 전에 의심을 냈지만, 다른 토픽이라 결과보다 늦게 닿았다
    watch(fsm, 2.05, suspect=True)
    cmds = _tick(fsm, 2.1) + _tick(fsm, 2.35)
    assert finishes(cmds) == [Finish("g1", False, NO_PROGRESS)]
    assert not fsm.has_goal()


def test_a_no_progress_arriving_after_the_success_is_no_progress():
    fsm = ready(static_watch=True)
    [send] = sends(move(fsm, "g1", 0.0))
    assert finishes(_succeed(fsm, send, 2.0)) == []
    cmds = watch(fsm, 2.05, suspect=True, no_progress=True)
    assert finishes(cmds) == [Finish("g1", False, NO_PROGRESS)]
    assert finishes(_tick(fsm, 2.4)) == []


def test_with_the_watch_a_clean_success_finishes_after_the_hold():
    fsm = ready(static_watch=True)
    [send] = sends(move(fsm, "g1", 0.0))
    assert finishes(_succeed(fsm, send, 2.0)) == []
    assert fsm.is_running("g1")
    assert finishes(_tick(fsm, 2.2)) == []
    cmds = _tick(fsm, 2.31)
    assert finishes(cmds) == [Finish("g1", True, "")]
    assert not fsm.has_goal() and fsm.state() == IDLE


def test_without_the_watch_a_success_finishes_at_once():
    fsm = ready()
    [send] = sends(move(fsm, "g1", 0.0))
    assert finishes(_succeed(fsm, send, 2.0)) == [Finish("g1", True, "")]


def test_no_progress_without_a_goal_does_nothing():
    fsm = ready()
    assert watch(fsm, 1.0, no_progress=True) == []
    assert fsm.state() == IDLE


@pytest.mark.parametrize("state", [MOVING])
def test_an_empty_watch_changes_nothing(state):
    fsm = ready()
    move(fsm, "g1", 0.0)
    watch(fsm, 0.5)
    fsm.heartbeat(0.6)
    fsm.tick(0.6, BEHIND, DRIVING, no_obstacle)
    assert fsm.state() == state
