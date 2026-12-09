"""ahead_stop: 청소 줄(clean_line_*)을 달리는 중에도 앞길 costmap이 막히면 서고 BLOCKED. ROS 없이 돈다.

바퀴가 헛돌아 odom이 움직인다고 해도(속도 0.12) 앞길 검사로 선다(G-B 12-09 원인)."""
import pytest

from pode_fsm.core import BLOCKED, MOVING, CancelNav, FsmParams, LimitSpeed, PodeFsm, SendPath

DRIVING = (0.12, 0.0)
STILL = (0.0, 0.0)
START = (0.20, 0.30, 0.0)
TARGET = (1.00, 0.30, 0.0)
BOX_X = 0.60


def clear(_points):
    return False


def box(points):
    """경로 위 x 0.57~0.63에 막힌 칸."""
    return any(abs(p[0] - BOX_X) <= 0.03 and abs(p[1] - 0.30) <= 0.03 for p in points)


def wall_beside(points):
    """경로 옆(중심선에서 0.06 m 넘게 떨어진 곳)에만 막힌 칸: 중심선 점은 걸리지 않는다."""
    return any(abs(p[1] - 0.30) > 0.06 for p in points)


def tick(fsm, t, x, seen=clear, speed=DRIVING):
    fsm.heartbeat(t)
    return [c for c in fsm.tick(t, (x, 0.30, 0.0), speed, seen) if not isinstance(c, LimitSpeed)]


def started(target_id="clean_line_6", **kw):
    fsm = PodeFsm(FsmParams(**kw), robot_id="pode3")
    fsm.tick(0.0, START, STILL, clear)
    cmds = fsm.move("g1", 0.0, target_id, TARGET, [START[:2], TARGET[:2]], START)
    [send] = [c for c in cmds if isinstance(c, SendPath)]
    return fsm, send


def test_off_by_default_drives_into_the_box_as_main():
    fsm, _ = started()
    for k, x in enumerate((0.30, 0.40, 0.48, 0.52, 0.56)):
        cmds = tick(fsm, 0.1 * (k + 1), x, box)
        assert not any(isinstance(c, CancelNav) for c in cmds)
        assert fsm.state() == MOVING


def test_stops_and_blocks_when_the_path_ahead_is_blocked_while_odom_says_moving():
    fsm, _ = started(ahead_stop=True)
    assert tick(fsm, 0.1, 0.30, box) == [] and fsm.state() == MOVING  # 상자까지 0.27 m: 아직 멀다
    cmds = tick(fsm, 0.2, 0.46, box)  # 0.11 m 앞부터 막힘(ahead_stop_m 0.15 안)
    assert [type(c) for c in cmds] == [CancelNav]
    assert fsm.state() == BLOCKED and fsm.is_running("g1")
    x, y = fsm.ahead_point()
    assert x == pytest.approx(0.57, abs=0.011) and y == pytest.approx(0.30)
    # 선 뒤로는 다시 보내지 않고 BLOCKED를 유지한다(관제 규칙 1이 2 s 뒤 줄을 거둔다)
    for k in range(1, 30):
        assert not any(isinstance(c, SendPath) for c in tick(fsm, 0.2 + 0.1 * k, 0.46, box, STILL))
        assert fsm.state() == BLOCKED


def test_ahead_stop_m_is_the_distance_along_the_path():
    fsm, _ = started(ahead_stop=True, ahead_stop_m=0.05)
    assert tick(fsm, 0.1, 0.46, box) == [] and fsm.state() == MOVING
    assert [type(c) for c in tick(fsm, 0.2, 0.54, box)] == [CancelNav]  # 0.04 m 앞 점이 막힘


def test_only_clean_line_targets():
    fsm, _ = started(target_id="O_IN", ahead_stop=True)
    assert not any(isinstance(c, CancelNav) for c in tick(fsm, 0.1, 0.48, box))
    assert fsm.state() == MOVING


def test_prefix_is_a_parameter():
    fsm, _ = started(target_id="O_IN", ahead_stop=True, ahead_stop_prefix="O_")
    assert [type(c) for c in tick(fsm, 0.1, 0.48, box)] == [CancelNav]


def test_cells_beside_the_path_do_not_stop_it():
    fsm, _ = started(ahead_stop=True)
    for k, x in enumerate((0.30, 0.50, 0.70, 0.90)):
        assert not any(isinstance(c, CancelNav) for c in tick(fsm, 0.1 * (k + 1), x, wall_beside))
    assert fsm.state() == MOVING


def test_own_cancel_result_is_ignored_even_if_the_box_flickers_away():
    fsm, send = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    assert fsm.nav_result(send.seq, "canceled", 0.15, (0.46, 0.30, 0.0), clear) == []
    assert fsm.state() == BLOCKED and fsm.is_running("g1")


def test_clears_and_resends_after_the_box_goes_away():
    fsm, send = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    fsm.nav_result(send.seq, "canceled", 0.15, (0.46, 0.30, 0.0), clear)
    tick(fsm, 0.3, 0.46, clear, STILL)
    cmds = tick(fsm, 1.4, 0.46, clear, STILL)  # block_clear_s 1.0 뒤
    [again] = [c for c in cmds if isinstance(c, SendPath)]
    assert again.seq != send.seq
    assert fsm.ahead_point() is None
    # 다시 달리다 또 막히면 또 선다
    assert [type(c) for c in tick(fsm, 1.6, 0.47, box)] == [CancelNav]


def test_a_new_goal_after_the_fleet_takes_the_line_keeps_the_report_until_clear():
    fsm, _ = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    fsm.cancel("g1", 2.2)
    assert fsm.state() == BLOCKED and fsm.ahead_point() is not None
