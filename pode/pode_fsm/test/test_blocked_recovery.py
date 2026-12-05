"""막힘 복구(blocked_recovery, 기본 끔)의 pode_fsm 쪽(ROS 없음).

Nav2 goal 트리가 막혔을 때 기다린 뒤 짧게 후진하면(pode_nav_config blocked_recovery), pode_fsm은 그 후진을
관제에 RECOVERING · backup으로 알린다(숨은 움직임 없음). 끄면 예전과 똑같다. follow_path는 트리를 거치지 않는다."""
import math

from pode_fsm.core import BLOCKED, MOVING, RECOVERING, FsmParams, PodeFsm
from pode_fsm.local_yield import BACKUP
from pode_fsm.nav_goal import MODE_NAV_GOAL

START = (0.35, 0.30, 0.0)
TARGET = (1.58, 0.30, 0.0)
STILL = (0.0, 0.0)
DRIVING = (0.12, 0.0)
# node는 FSM에 |v|를 넘기므로 후진도 양수다. 부호 있는 앞 속도는 see_forward_speed로 따로 받는다
REVERSING = (0.05, 0.0)


def no_obstacle(_points):
    return False


def ready(**params):
    params.setdefault("local_yield", False)
    fsm = PodeFsm(FsmParams(**params), robot_id="pode1")
    fsm.tick(0.0, START, STILL, no_obstacle)
    return fsm


def tick(fsm, t, pose, speed=STILL, vx=0.0, odom=True):
    fsm.heartbeat(t)
    if odom:
        fsm.see_forward_speed(vx, t)
    return fsm.tick(t, pose, speed, no_obstacle)


def nav(fsm, t=0.0):
    return fsm.move("g1", t, "N_E", TARGET, [], START, mode=MODE_NAV_GOAL)


def test_blocked_recovery_is_off_by_default():
    assert FsmParams().blocked_recovery is False


def test_off_a_tree_back_up_still_reports_moving_as_before():
    fsm = ready()
    nav(fsm)
    tick(fsm, 0.1, (0.34, 0.30, 0.0), REVERSING, vx=-0.05)
    assert fsm.state() == MOVING and fsm.local_yield_step() == ""


def test_on_a_tree_back_up_is_reported_as_recovering_backup():
    fsm = ready(blocked_recovery=True)
    nav(fsm)
    tick(fsm, 0.1, (0.34, 0.30, 0.0), REVERSING, vx=-0.05)
    assert fsm.state() == RECOVERING and fsm.local_yield_step() == BACKUP


def test_on_driving_forward_or_creeping_back_is_still_moving():
    fsm = ready(blocked_recovery=True)
    nav(fsm)
    tick(fsm, 0.1, (0.36, 0.30, 0.0), DRIVING, vx=0.12)
    assert fsm.state() == MOVING
    # stopped_speed_mps(0.02) 안의 흔들림은 후진으로 보지 않는다
    tick(fsm, 0.2, (0.36, 0.30, 0.0), (0.01, 0.0), vx=-0.01)
    assert fsm.state() == MOVING and fsm.local_yield_step() == ""


def test_on_the_report_ends_when_the_back_up_stops():
    fsm = ready(blocked_recovery=True)
    nav(fsm)
    tick(fsm, 0.1, (0.34, 0.30, 0.0), REVERSING, vx=-0.05)
    tick(fsm, 0.2, (0.33, 0.30, 0.0), STILL, vx=0.0)
    assert fsm.state() == MOVING and fsm.local_yield_step() == ""


def test_on_a_back_up_while_blocked_is_reported_as_recovering_then_blocked_again():
    """nav_goal BLOCKED(진전 없이 blocked_after_s) 동안 트리가 후진하면 그동안만 RECOVERING이다."""
    fsm = ready(blocked_recovery=True, blocked_after_s=5.0)
    nav(fsm)
    t = 0.1
    while t <= 5.5:
        tick(fsm, t, START)
        t = round(t + 0.1, 6)
    assert fsm.state() == BLOCKED
    tick(fsm, 5.6, (0.34, 0.30, 0.0), REVERSING, vx=-0.05)
    assert fsm.state() == RECOVERING and fsm.local_yield_step() == BACKUP
    tick(fsm, 5.7, (0.33, 0.30, 0.0), STILL, vx=0.0)
    assert fsm.state() == BLOCKED  # 0.15 m(unblock_m)를 벗어나지 않았다


def test_on_a_follow_path_goal_never_reports_a_tree_back_up():
    fsm = ready(blocked_recovery=True)
    fsm.move("g1", 0.0, "N_E", TARGET, [START[:2], TARGET[:2]], START)
    tick(fsm, 0.1, (0.34, 0.30, 0.0), REVERSING, vx=-0.05)
    assert fsm.state() == MOVING and fsm.local_yield_step() == ""


def test_on_no_goal_no_report():
    fsm = ready(blocked_recovery=True)
    tick(fsm, 0.1, START, REVERSING, vx=-0.05)
    assert fsm.state() != RECOVERING and fsm.local_yield_step() == ""


def test_on_the_fsms_own_yield_steps_are_kept():
    """pode_fsm 자신의 교착 처리(RECOVERING wait)는 그 단계 이름을 그대로 보낸다."""
    fsm = ready(blocked_recovery=True, local_yield=True)
    nav(fsm)
    for k in range(1, 51):
        tick(fsm, k * 0.1, (START[0] + 0.012 * k, 0.30, 0.0), DRIVING, vx=0.12)
    here = (START[0] + 0.6, 0.30, 0.0)
    t = 5.1
    while t <= 6.3:
        tick(fsm, t, here)
        t = round(t + 0.1, 6)
    assert fsm.state() == RECOVERING and fsm.local_yield_step() == "wait"
    assert math.isclose(fsm.distance_remaining(here), TARGET[0] - here[0], abs_tol=1e-6)


def _stand_in_own_wait(fsm):
    nav(fsm)
    for k in range(1, 51):
        tick(fsm, k * 0.1, (START[0] + 0.012 * k, 0.30, 0.0), DRIVING, vx=0.12)
    here = (START[0] + 0.6, 0.30, 0.0)
    t = 5.1
    while t <= 6.3:
        tick(fsm, t, here)
        t = round(t + 0.1, 6)
    assert fsm.state() == RECOVERING and fsm.local_yield_step() == "wait"
    return here


def test_on_a_tree_back_up_during_the_fsms_own_wait_is_reported_as_backup():
    """pode_fsm이 1 s 정체 뒤 자기 대기를 하는 동안에도 Nav2 goal은 돌고 있어 트리가 후진할 수 있다."""
    fsm = ready(blocked_recovery=True, local_yield=True)
    here = _stand_in_own_wait(fsm)
    tick(fsm, 6.4, (here[0] - 0.01, 0.30, 0.0), REVERSING, vx=-0.05)
    assert fsm.state() == RECOVERING and fsm.local_yield_step() == BACKUP


def test_off_a_back_up_during_the_fsms_own_wait_keeps_the_wait_step():
    fsm = ready(local_yield=True)
    here = _stand_in_own_wait(fsm)
    tick(fsm, 6.4, (here[0] - 0.01, 0.30, 0.0), REVERSING, vx=-0.05)
    assert fsm.local_yield_step() != BACKUP


def test_on_stale_odom_stops_the_report():
    """odom이 0.5 s(ODOM_FRESH_S) 넘게 오지 않으면 마지막 후진 속도를 믿지 않는다."""
    fsm = ready(blocked_recovery=True)
    nav(fsm)
    tick(fsm, 0.1, (0.34, 0.30, 0.0), REVERSING, vx=-0.05)
    tick(fsm, 0.5, (0.34, 0.30, 0.0), odom=False)
    assert fsm.state() == RECOVERING  # 0.4 s 지남: 아직 믿는다
    tick(fsm, 0.7, (0.34, 0.30, 0.0), odom=False)
    assert fsm.state() == MOVING and fsm.local_yield_step() == ""


def test_on_a_new_goal_forgets_the_last_back_up_speed():
    fsm = ready(blocked_recovery=True)
    nav(fsm)
    tick(fsm, 0.1, (0.34, 0.30, 0.0), REVERSING, vx=-0.05)
    assert fsm.state() == RECOVERING
    fsm.move("g2", 0.15, "N_E", TARGET, [], (0.34, 0.30, 0.0), mode=MODE_NAV_GOAL)
    assert fsm.state() == MOVING and fsm.local_yield_step() == ""
