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


def beyond(x0):
    """경로 위 x0부터 앞이 모두 막힘."""
    return lambda points: any(p[0] >= x0 - 1e-9 and abs(p[1] - 0.30) <= 0.03 for p in points)


def test_a_cell_exactly_ahead_stop_m_ahead_stops_and_one_just_past_does_not():
    fsm, _ = started(ahead_stop=True)
    assert tick(fsm, 0.1, 0.40, beyond(0.561)) == []
    assert [type(c) for c in tick(fsm, 0.2, 0.40, beyond(0.55))] == [CancelNav]


def test_ahead_stop_m_longer_than_block_lookahead_is_checked_whole():
    fsm, _ = started(ahead_stop=True, ahead_stop_m=0.6)
    assert [type(c) for c in tick(fsm, 0.1, 0.30, beyond(0.85))] == [CancelNav]


def test_any_result_of_its_own_canceled_follow_path_is_ignored():
    fsm, send = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    assert fsm.nav_lost(send.seq, 0.2, (0.46, 0.30, 0.0), clear) == []
    assert fsm.nav_result(send.seq, "aborted", 0.3, (0.46, 0.30, 0.0), clear) == []
    assert fsm.state() == BLOCKED and fsm.is_running("g1")


def test_clearing_looks_only_as_far_as_the_stop_distance():
    fsm, send = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    far = beyond(0.80)  # 0.34 m 앞은 아직 막힘(block_lookahead_m 0.5 안), 0.15 m 안은 트임
    tick(fsm, 0.3, 0.46, far, STILL)
    cmds = tick(fsm, 1.4, 0.46, far, STILL)
    assert [c for c in cmds if isinstance(c, SendPath)]


def test_a_new_line_after_the_fleet_takes_the_blocked_one_still_stops_and_reports_its_own_point():
    fsm, _ = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    fsm.cancel("g1", 2.2)
    here = (0.46, 0.30, 3.14159)
    cmds = fsm.move("g2", 2.3, "clean_line_7", (0.10, 0.30, 3.14159), [here[:2], (0.10, 0.30)], here)
    assert [c for c in cmds if isinstance(c, SendPath)]
    assert fsm.ahead_point() is None  # 앞 goal의 점은 새 goal에 알리지 않는다
    wall_west = lambda pts: any(p[0] <= 0.35 for p in pts)  # noqa: E731 - 시험용 짧은 판정
    fsm.heartbeat(2.4)
    out = [c for c in fsm.tick(2.4, here, DRIVING, wall_west) if not isinstance(c, LimitSpeed)]
    assert [type(c) for c in out] == [CancelNav]
    x, _ = fsm.ahead_point()
    assert x == pytest.approx(0.35, abs=0.011)


def at(fsm, t, x, seen=clear, speed=DRIVING):
    fsm.heartbeat(t)
    return [c for c in fsm.tick(t, (x, 0.30, 0.0), speed, seen) if not isinstance(c, LimitSpeed)]


def test_a_new_stop_starts_its_own_clear_timer():
    fsm, _ = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    fsm.cancel("g1", 2.2)
    at(fsm, 2.3, 0.46, clear, STILL)  # 앞 goal의 상자가 사라짐: 풀림 시계가 돈다
    here = (0.46, 0.30, 0.0)
    fsm.move("g2", 2.4, "clean_line_7", (1.00, 0.30, 0.0), [here[:2], (1.00, 0.30)], here)
    assert [type(c) for c in at(fsm, 2.5, 0.46, box)] == [CancelNav]  # 새 상자에 섬
    at(fsm, 2.6, 0.46, clear, STILL)
    assert not [c for c in at(fsm, 3.4, 0.46, clear, STILL) if isinstance(c, SendPath)]  # 2.6부터 1 s 전
    assert [c for c in at(fsm, 3.7, 0.46, clear, STILL) if isinstance(c, SendPath)]


def test_a_new_stop_holds_its_report_at_its_own_place():
    fsm, _ = started(ahead_stop=True)
    tick(fsm, 0.1, 0.46, box)
    fsm.cancel("g1", 2.2)
    at(fsm, 2.3, 0.80, box, STILL)  # 앞 goal의 막힘이 남은 채 0.34 m 옮김
    here = (0.80, 0.30, 0.0)
    fsm.move("g3", 2.4, "clean_line_8", (1.40, 0.30, 0.0), [here[:2], (1.40, 0.30)], here)
    far = lambda pts: any(0.92 <= p[0] <= 0.95 for p in pts)  # noqa: E731 - 시험용 짧은 판정
    assert [type(c) for c in at(fsm, 2.5, 0.80, far)] == [CancelNav]
    at(fsm, 2.6, 0.80, clear, STILL)
    assert [c for c in at(fsm, 3.7, 0.80, clear, STILL) if isinstance(c, SendPath)]
    at(fsm, 3.8, 0.80, clear)
    assert fsm.state() == BLOCKED  # 새로 선 자리에서 보고 유지(unblock_m 안)
