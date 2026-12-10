"""회전 안전(rotate_guard)과 넓힌 앞길 검사(ahead_all_legs)의 상태 기계 동작. ROS 없이 돈다.

카트 · 진열대 모양과 boxq_2 · boxq_5 자세는 12-09 stage1c 판에서 가져온 시험 입력이다(알고리즘은 모른다)."""
import math

from pode_fsm.commands import CancelNav, LimitSpeed, SendPath
from pode_fsm.core import BLOCKED, MOVING, FsmParams, PodeFsm
from pode_fsm.costmap import LETHAL, CostmapQuery, Grid, lethal_in, obstacle_on
from pode_fsm.loc_trust import Log
from pode_fsm.nav_goal import CancelNavGoal, SendNavGoal
from pode_fsm.params import FOOTPRINT
from pode_fsm.results import Finish
from pode_fsm.sweep import Reach, query

RES = 0.025
REACH = Reach(FOOTPRINT)
CART = (1.353, 1.473, 0.588, 0.688)
SHELF = (1.264, 1.574, 0.364, 0.404)
BOXQ5 = (1.314, 0.523, -0.37)
STILL = (0.0, 0.0)
DRIVING = (0.12, 0.0)
ON = {"rotate_guard": True}


def grid_of(rects, ox=0.004, oy=0.011):
    w, h = int(2.2 / RES), int(1.2 / RES)
    data = [0] * (w * h)
    grid = Grid(RES, ox - RES, oy - RES, 0.0, w, h, data)
    for x0, x1, y0, y1 in rects:
        for k in range(81):
            f = k / 80
            for px, py in ((x0 + (x1 - x0) * f, y0), (x0 + (x1 - x0) * f, y1),
                           (x0, y0 + (y1 - y0) * f), (x1, y0 + (y1 - y0) * f)):
                gx, gy = grid.local(px, py)
                i, j = math.floor(gx / RES), math.floor(gy / RES)
                if 0 <= i < w and 0 <= j < h:
                    data[j * w + i] = LETHAL
    return grid


def seen(rects):
    grid = grid_of(rects)
    return CostmapQuery(
        lambda pts: obstacle_on(grid, pts),
        lambda shapes, margin, centres=None: lethal_in(grid, shapes, margin, centres=centres),
        lambda op, x, y, a=0.0, b=0.0, margin=0.0, extra=0.0, centre=False, side=0.0:
            query(grid, REACH, op, x, y, a, b, margin, extra, centre, side))


CARTED = seen([CART, SHELF])
CLEAR = seen([])
NO_SWEEP = CostmapQuery(lambda pts: False, lambda shapes, margin, centres=None: None)


def real(cmds):
    return [c for c in cmds if not isinstance(c, LimitSpeed)]


def logs(cmds, word=""):
    return [c.text for c in cmds if isinstance(c, Log) and word in c.text]


def paths(cmds):
    return [c for c in cmds if isinstance(c, SendPath)]


def tick(fsm, t, pose, seen_=CARTED, speed=STILL):
    fsm.heartbeat(t)
    return real(fsm.tick(t, pose, speed, seen_))


def fsm_at(pose, seen_=CARTED, **kw):
    fsm = PodeFsm(FsmParams(**kw), robot_id="pode3")
    fsm.heartbeat(0.0)
    fsm.tick(0.0, pose, STILL, seen_)
    return fsm


# 출발 방향이 boxq_5 회전(-0.37 → -2.31)과 같은 길: 남서쪽으로 0.5 m
SW = (BOXQ5[0] + 0.5 * math.cos(-2.31), BOXQ5[1] + 0.5 * math.sin(-2.31))


def test_off_by_default_sends_the_turning_path_as_main():
    assert FsmParams().rotate_guard is False and FsmParams().ahead_all_legs is False
    fsm = fsm_at(BOXQ5)
    cmds = fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    assert len(paths(cmds)) == 1 and not logs(cmds)


def test_r1_does_not_turn_at_boxq_5_shifts_back_then_turns():
    fsm = fsm_at(BOXQ5, **ON)
    cmds = real(fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5))
    assert not paths(cmds)  # 그 자리에서 돌 경로를 보내지 않는다
    assert logs(cmds, "kind=blocked site=R1 ") and fsm.state() == MOVING
    # 멈춘 것을 확인한 뒤 뒤로 곧게 옮긴다(후진, 방향 그대로)
    cmds = tick(fsm, 0.2, BOXQ5)
    [go] = paths(cmds)
    assert go.reverse and logs(cmds, "kind=shift site=R1 leg=E-1 d=-")
    end = go.poses[-1]
    back = (BOXQ5[0] - end[0]) * math.cos(BOXQ5[2]) + (BOXQ5[1] - end[1]) * math.sin(BOXQ5[2])
    assert 0.04 <= back <= 0.20 + 0.02 and all(abs(p[2] - BOXQ5[2]) < 1e-6 for p in go.poses)
    # 옮긴 자리에 닿으면 원래 다리를 다시 보낸다(이번에는 그 자리 회전이 빔)
    spot = (end[0], end[1], BOXQ5[2])
    cmds = real(fsm.nav_result(go.seq, "succeeded", 2.0, spot, CARTED))
    [leg] = paths(cmds)
    assert not leg.reverse and logs(cmds, "kind=done site=R1")
    assert math.dist(leg.poses[-1][:2], SW) < 1e-6


def test_canceled_leg_result_during_a_fix_is_ignored():
    fsm = fsm_at(BOXQ5, **ON)
    fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    assert not [c for c in fsm.nav_result(0, "aborted", 0.15, BOXQ5, CARTED) if isinstance(c, Finish)]
    assert fsm.state() == MOVING


def test_no_spot_stands_blocked_then_goes_when_the_turn_clears():
    boxed = seen([(0.90, 1.70, 0.43, 0.44), (0.90, 1.70, 0.60, 0.61)])
    pose = (1.30, 0.52, 0.0)
    target = (1.30, 0.20, -math.pi / 2)
    fsm = fsm_at(pose, boxed, **ON)
    fsm.move("g", 0.1, "E-1", target, [pose[:2], target[:2]], pose)
    cmds = tick(fsm, 0.2, pose, boxed)
    assert logs(cmds, "kind=no_spot site=R1") and not paths(cmds)
    assert fsm.state() == BLOCKED
    assert not logs(tick(fsm, 0.3, pose, boxed), "no_spot")  # 한 번만 남긴다
    cmds = tick(fsm, 1.5, pose, CLEAR)
    [leg] = paths(cmds)
    assert logs(cmds, "kind=done") and fsm.state() == MOVING and not leg.reverse


def test_skip_list_leg_is_not_guarded():
    fsm = fsm_at(BOXQ5, **ON)
    cmds = fsm.move("g", 0.1, "P-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    assert len(paths(cmds)) == 1 and not logs(cmds)


def test_unknown_costmap_does_not_hold_the_robot_and_says_so_once():
    fsm = fsm_at(BOXQ5, NO_SWEEP, **ON)
    cmds = fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    assert len(paths(cmds)) == 1
    notes = logs(tick(fsm, 0.2, BOXQ5, NO_SWEEP, DRIVING), "kind=no_costmap")
    assert notes == ["ROTATE_GUARD kind=no_costmap leg=E-1"]
    assert not logs(tick(fsm, 0.3, BOXQ5, NO_SWEEP, DRIVING), "no_costmap")


def test_r3_end_turn_next_to_the_cart_turns_short_of_the_target_and_arrives():
    # 남쪽에서 북쪽으로 카트 남서 모서리 아래까지 와서 서쪽(+π)으로 돌아야 하는 끝
    start = (1.30, 0.20, math.pi / 2)
    target = (1.30, 0.53, math.pi)
    cart = seen([CART])
    fsm = fsm_at(start, cart, **ON)
    cmds = fsm.move("g", 0.1, "clean_start_9", target, [start[:2], target[:2]], start)
    [leg] = paths(cmds)
    near = (1.30, 0.30, math.pi / 2)
    cmds = tick(fsm, 1.0, near, cart, speed=DRIVING)
    assert any(isinstance(c, CancelNav) for c in cmds) and logs(cmds, "kind=blocked site=R3")
    assert not tick(fsm, 1.1, near, cart)  # 취소한 경로의 결과가 오기 전에는 멈추기를 기다린다
    assert not real(fsm.nav_result(leg.seq, "canceled", 1.15, near, cart))
    cmds = tick(fsm, 1.2, near, cart)
    [go] = paths(cmds)
    assert go.free_heading and not go.reverse
    stop_at = go.poses[-1]
    assert stop_at[1] < target[1] and target[1] - stop_at[1] <= 0.10 + 1e-6
    here = (stop_at[0], stop_at[1], math.pi / 2)
    [turn] = paths(real(fsm.nav_result(go.seq, "succeeded", 3.0, here, cart)))
    assert len(turn.poses) == 1 and abs(turn.poses[0][2] - math.pi) < 1e-9 and not turn.free_heading
    done = real(fsm.nav_result(turn.seq, "succeeded", 5.0, (here[0], here[1], math.pi), cart))
    assert [c for c in done if isinstance(c, Finish)] == [Finish("g", True, "")]


def test_r4_nav_goal_start_inside_the_gap_backs_out_before_sending():
    fsm = fsm_at(BOXQ5, **ON)
    cmds = real(fsm.move("g", 0.1, "clean_start_9", (0.9, 0.2, 0.0), [], BOXQ5, mode="nav_goal"))
    assert not [c for c in cmds if isinstance(c, SendNavGoal)] and logs(cmds, "site=R4")
    cmds = tick(fsm, 0.2, BOXQ5)
    [go] = paths(cmds)
    assert go.reverse
    end = go.poses[-1]
    cmds = real(fsm.nav_result(go.seq, "succeeded", 2.0, (end[0], end[1], BOXQ5[2]), CARTED))
    assert [c for c in cmds if isinstance(c, SendNavGoal)] and logs(cmds, "kind=done site=R4")


def test_r6_nav_goal_end_turn_from_the_plan():
    start = (1.30, 0.20, math.pi / 2)
    target = (1.30, 0.53, math.pi)
    cart = seen([CART])
    fsm = fsm_at(start, cart, **ON)
    cmds = real(fsm.move("g", 0.1, "clean_start_9", target, [], start, mode="nav_goal"))
    assert [c for c in cmds if isinstance(c, SendNavGoal)]
    fsm.nav_plan([(1.30, 0.20 + 0.01 * k) for k in range(33)] + [target[:2]])
    near = (1.30, 0.30, math.pi / 2)
    cmds = tick(fsm, 1.0, near, cart, speed=DRIVING)
    assert any(isinstance(c, CancelNavGoal) for c in cmds) and logs(cmds, "site=R6")
    # 스스로 취소한 goal의 결과는 버린다
    assert not [c for c in fsm.nav_goal_result(1, "canceled", 1.1, near) if isinstance(c, Finish)]
    [go] = paths(tick(fsm, 1.2, near, cart))
    assert go.free_heading


def test_r7_watch_stops_an_unpredicted_turn_into_the_cart():
    # 경로는 곧은데(출발 회전 없음) 로봇이 제자리로 돌고 있다: 남은 회전 영역이 카트에 닿으면 취소
    pose = (1.314, 0.523, -0.37)
    fsm = fsm_at(pose, **ON)
    far = (pose[0] + 0.6 * math.cos(-0.37), pose[1] + 0.6 * math.sin(-0.37))
    fsm.move("g", 0.1, "E-1", (*far, -0.37), [pose[:2], far], pose)
    turned = (pose[0], pose[1], -1.2)  # 경로 방향(-0.37)에서 시계로 돌아간 자세, 되돌아오는 회전이 모서리를 쓸고 감
    cmds = tick(fsm, 0.5, turned, speed=(0.0, 0.8))
    assert logs(cmds, "kind=blocked site=R7") and any(isinstance(c, CancelNav) for c in cmds)
    # 같은 자세라도 돌지 않고 있으면(앞으로 달림) R7은 보지 않는다
    fsm2 = fsm_at(pose, **ON)
    fsm2.move("g", 0.1, "E-1", (*far, -0.37), [pose[:2], far], pose)
    assert not logs(tick(fsm2, 0.5, turned, speed=DRIVING), "R7")


def test_ahead_all_legs_stops_any_leg_but_skip_list_and_keeps_the_prefix_rule():
    box = seen([(0.60, 0.62, 0.29, 0.31)])
    start, target = (0.20, 0.30, 0.0), (1.00, 0.30, 0.0)

    def run(target_id, **kw):
        fsm = fsm_at(start, box, ahead_stop=True, ahead_footprint=True, **kw)
        fsm.move("g", 0.1, target_id, target, [start[:2], target[:2]], start)
        return fsm, tick(fsm, 0.5, (0.50, 0.30, 0.0), box, DRIVING)

    _, cmds = run("E-1")
    assert not any(isinstance(c, CancelNav) for c in cmds)  # 넓히기 전: 청소 줄만
    fsm, cmds = run("E-1", ahead_all_legs=True)
    assert any(isinstance(c, CancelNav) for c in cmds) and logs(cmds, "AHEAD_STOP leg=E-1")
    assert fsm.state() == BLOCKED
    _, cmds = run("W", ahead_all_legs=True)
    assert not any(isinstance(c, CancelNav) for c in cmds)
    # 빼는 목록은 기존 접두어 규칙을 끄지 않는다
    _, cmds = run("clean_line_6", ahead_all_legs=True, guard_skip_ids="clean_line_6")
    assert any(isinstance(c, CancelNav) for c in cmds) and not logs(cmds, "AHEAD_STOP")


def test_ahead_all_legs_on_a_nav_goal_plan_stops_and_resends_when_clear():
    box = seen([(0.60, 0.62, 0.29, 0.31)])
    start, target = (0.20, 0.30, 0.0), (1.00, 0.30, 0.0)
    fsm = fsm_at(start, box, ahead_stop=True, ahead_footprint=True, ahead_all_legs=True)
    fsm.move("g", 0.1, "E-1", target, [], start, mode="nav_goal")
    fsm.nav_plan([(0.20 + 0.02 * k, 0.30) for k in range(41)])
    cmds = tick(fsm, 0.5, (0.50, 0.30, 0.0), box, DRIVING)
    assert any(isinstance(c, CancelNavGoal) for c in cmds) and logs(cmds, "AHEAD_STOP leg=E-1")
    assert fsm.state() == BLOCKED and fsm.ahead_point() is not None
    assert not [c for c in fsm.nav_goal_result(1, "canceled", 0.6, (0.5, 0.3, 0.0)) if isinstance(c, Finish)]
    tick(fsm, 1.0, (0.50, 0.30, 0.0), CLEAR)
    cmds = tick(fsm, 2.1, (0.50, 0.30, 0.0), CLEAR)
    assert [c for c in cmds if isinstance(c, SendNavGoal)] and fsm.state() != BLOCKED


# ---- 코드 검토(12-10) 지적: 멈춤 확인, 옮기는 길 감시, 늦은 결과, 계획 없는 R7, 지난 계획 ----
def blocked_r1():
    fsm = fsm_at(BOXQ5, **ON)
    fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    return fsm


def test_stop_phase_never_plans_while_the_robot_still_turns():
    fsm = blocked_r1()
    turning = (0.0, 0.8)
    for t in (0.2, 2.0, 3.5, 4.0):
        assert not paths(tick(fsm, t, BOXQ5, speed=turning))
    [go] = paths(tick(fsm, 4.1, BOXQ5))
    assert go.reverse


def test_stop_phase_holds_blocked_when_the_robot_never_stops():
    fsm = blocked_r1()
    cmds = []
    for k in range(1, 120):
        cmds += tick(fsm, 0.1 * k, BOXQ5, speed=(0.0, 0.8))
    assert not paths(cmds) and logs(cmds, "why=not_stopped") and fsm.state() == BLOCKED


def go_sent():
    fsm = blocked_r1()
    [go] = paths(tick(fsm, 0.2, BOXQ5))
    return fsm, go


def test_go_path_is_watched_by_body_and_holds_on_a_new_obstacle():
    fsm, go = go_sent()
    end = go.poses[-1]
    # 옮기는 길 끝 바로 뒤(지나온 쪽)에 새 물체
    bx = end[0] - 0.10 * math.cos(BOXQ5[2])
    by = end[1] - 0.10 * math.sin(BOXQ5[2])
    late = seen([CART, SHELF, (bx - 0.01, bx + 0.01, by - 0.01, by + 0.01)])
    cmds = tick(fsm, 0.3, BOXQ5, late, speed=(-0.03, 0.0))
    assert any(isinstance(c, CancelNav) for c in cmds) and logs(cmds, "why=go_blocked")
    assert fsm.state() == BLOCKED
    # 다시 계획한 길은 그 물체 앞에서 끝나고, 감시도 그 길을 막혔다고 보지 않는다(계획과 감시가 같은 기준)
    [again] = paths(tick(fsm, 2.0, BOXQ5, late))
    assert again.reverse and math.dist(again.poses[-1][:2], BOXQ5[:2]) < math.dist(end[:2], BOXQ5[:2])
    for k in range(1, 4):
        cmds = tick(fsm, 2.0 + 0.1 * k, BOXQ5, late, speed=(-0.03, 0.0))
        assert not any(isinstance(c, CancelNav) for c in cmds)


def test_go_path_watch_is_quiet_when_the_way_stays_clear():
    fsm, _ = go_sent()
    for k in range(1, 6):
        cmds = tick(fsm, 0.2 + 0.1 * k, BOXQ5, speed=(-0.03, 0.0))
        assert not any(isinstance(c, CancelNav) for c in cmds) and not logs(cmds, "no_spot")


def test_a_late_success_of_a_timed_out_fix_path_does_not_resume():
    fsm, go = go_sent()
    cmds = tick(fsm, 60.0, BOXQ5)
    assert logs(cmds, "why=go_timeout") and fsm.state() == BLOCKED
    late = real(fsm.nav_result(go.seq, "succeeded", 60.1, BOXQ5, CARTED))
    assert not paths(late) and not [c for c in late if isinstance(c, Finish)]
    assert fsm.state() == BLOCKED


def test_no_send_while_a_fix_is_running():
    fsm = fsm_at(BOXQ5, **ON)
    fsm.move("g", 0.1, "clean_start_9", (0.9, 0.2, 0.0), [], BOXQ5, mode="nav_goal")
    g = fsm._active
    assert g.fix is not None
    assert fsm._send_goal(g, 0.15, BOXQ5) == []
    mv = blocked_r1()
    assert mv._active.fix is not None and mv._send_rest(mv._active, 0.15, BOXQ5) == []


def nav_sent(start=(1.10, 0.25, -0.37), target=(0.9, 0.2, 0.0)):
    fsm = fsm_at(start, CLEAR, **ON)
    cmds = real(fsm.move("g", 0.1, "clean_start_9", target, [], start, mode="nav_goal"))
    assert [c for c in cmds if isinstance(c, SendNavGoal)]
    return fsm


def test_r7_watches_a_nav_goal_turn_before_any_plan_arrives():
    fsm = nav_sent()
    cmds = tick(fsm, 0.5, BOXQ5, speed=(0.0, -1.3))
    assert logs(cmds, "kind=blocked site=R7") and any(isinstance(c, CancelNavGoal) for c in cmds)


def test_no_plan_is_noted_once_per_goal():
    fsm = nav_sent()
    assert not logs(tick(fsm, 1.0, (1.10, 0.25, -0.37), CLEAR, DRIVING), "no_plan")
    notes = logs(tick(fsm, 2.5, (1.10, 0.25, -0.37), CLEAR, DRIVING), "no_plan")
    assert notes == ["ROTATE_GUARD kind=no_plan site=R5 leg=clean_start_9"]
    assert not logs(tick(fsm, 3.0, (1.10, 0.25, -0.37), CLEAR, DRIVING), "no_plan")


def test_a_plan_that_does_not_end_at_the_goal_is_not_taken():
    fsm = nav_sent()
    g = fsm._active
    fsm.nav_plan([(1.10, 0.25), (1.30, 0.40), (1.50, 0.60)])  # 앞 goal의 늦은 계획
    assert g.plan is None
    fsm.nav_plan([(1.10, 0.25), (1.00, 0.22), (0.9, 0.2)])
    assert g.plan is not None and g.plan_seq == g.seq


# ---- 코드 재검토(12-10) 지적: 복구 접기, 길 끝 감시, no_costmap 귀속 ----
def test_a_fix_started_by_a_recovery_resend_folds_the_recovery():
    from pode_fsm.records import Recovery
    fsm = fsm_at(BOXQ5, CLEAR, **ON)
    fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    tick(fsm, 0.2, BOXQ5, CARTED)
    g = fsm._active
    r = Recovery(stuck_s=0.0)
    fsm._recovery = r
    cmds = real(fsm._follow_again(g, r, 0.3, BOXQ5))
    assert not paths(cmds) and logs(cmds, "kind=blocked site=R1") and fsm._recovery is None


def test_go_watch_still_checks_the_end_when_the_robot_is_past_it():
    fsm, go = go_sent()
    end = go.poses[-1]
    c, s = math.cos(BOXQ5[2]), math.sin(BOXQ5[2])
    past = (end[0] - 0.01 * c, end[1] - 0.01 * s, BOXQ5[2])
    bx, by = end[0] - 0.09 * c, end[1] - 0.09 * s
    late = seen([CART, SHELF, (bx - 0.01, bx + 0.01, by - 0.01, by + 0.01)])
    cmds = tick(fsm, 0.3, past, late, speed=(-0.03, 0.0))
    assert logs(cmds, "why=go_blocked")


def test_no_costmap_note_names_the_goal_that_was_checked():
    fsm = fsm_at(BOXQ5, NO_SWEEP, **ON)
    fsm.move("g1", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    far = (BOXQ5[0] + 0.5 * math.cos(-0.37), BOXQ5[1] + 0.5 * math.sin(-0.37))
    fsm.move("g2", 0.15, "E-2", (*far, -0.37), [BOXQ5[:2], far], BOXQ5)
    notes = logs(tick(fsm, 0.2, BOXQ5, CLEAR, DRIVING), "no_costmap")
    assert "ROTATE_GUARD kind=no_costmap leg=E-1" in notes


# ---- GO 길 첫 방향이 몸 방향과 크게 다르면 먼저 제자리에서 돈다(12-10 cartq_new_1) ----
def r3_skewed(yaw_off):
    """test_r3 장면에서 선 자세의 방향만 길에서 yaw_off 어긋남(cartq_new_1은 0.96 rad)."""
    start = (1.30, 0.20, math.pi / 2)
    target = (1.30, 0.53, math.pi)
    cart = seen([CART])
    fsm = fsm_at(start, cart, **ON)
    [leg] = paths(fsm.move("g", 0.1, "clean_start_9", target, [start[:2], target[:2]], start))
    near = (1.30, 0.30, math.pi / 2 + yaw_off)
    cmds = tick(fsm, 1.0, near, cart, speed=DRIVING)
    assert logs(cmds, "kind=blocked site=R3")
    assert not real(fsm.nav_result(leg.seq, "canceled", 1.15, near, cart))
    return fsm, near, cart, target


def turn_hit_at(base, spot, asked=None):
    """base와 같되, spot에서 제자리로 도는 질의만 걸리는 costmap. asked에 그 질의의 (시작각, 끝각)을 모은다."""
    def sweep(op, x, y, a=0.0, b=0.0, margin=0.0, extra=0.0, centre=False, side=0.0):
        if op == "turn" and math.dist((x, y), spot) < 1e-6:
            if asked is not None:
                asked.append((a, b))
            return (x + 0.07, y)
        return base.sweep(op, x, y, a, b, margin, extra, centre, side)
    return CostmapQuery(base, base.lethal_in, sweep)


def test_go_path_far_off_the_heading_aims_in_place_first_then_goes():
    fsm, near, cart, target = r3_skewed(0.96)
    [aim] = paths(tick(fsm, 1.2, near, cart))
    assert len(aim.poses) == 1 and not aim.free_heading and not aim.reverse
    assert math.dist(aim.poses[0][:2], near[:2]) < 1e-9 and abs(aim.poses[0][2] - math.pi / 2) < 1e-6
    here = (near[0], near[1], math.pi / 2)
    [go] = paths(real(fsm.nav_result(aim.seq, "succeeded", 2.0, here, cart)))
    assert go.free_heading and not go.reverse and len(go.poses) > 1
    stop_at = go.poses[-1]
    assert stop_at[1] < target[1] and target[1] - stop_at[1] <= 0.10 + 1e-6
    end = (stop_at[0], stop_at[1], math.pi / 2)
    [turn] = paths(real(fsm.nav_result(go.seq, "succeeded", 4.0, end, cart)))
    assert len(turn.poses) == 1 and abs(turn.poses[0][2] - math.pi) < 1e-9
    done = real(fsm.nav_result(turn.seq, "succeeded", 6.0, (end[0], end[1], math.pi), cart))
    assert [c for c in done if isinstance(c, Finish)] == [Finish("g", True, "")]


def test_go_path_close_to_the_heading_goes_without_aiming():
    fsm, near, cart, _ = r3_skewed(0.10)
    [go] = paths(tick(fsm, 1.2, near, cart))
    assert go.free_heading and len(go.poses) > 1


def test_aim_turn_into_something_holds_blocked():
    fsm, near, cart, _ = r3_skewed(0.96)
    asked = []
    cmds = tick(fsm, 1.2, near, turn_hit_at(cart, near[:2], asked))
    assert not paths(cmds) and logs(cmds, "why=aim_blocked")
    assert fsm.state() == BLOCKED
    # 지금 몸 방향에서 GO 길 첫 방향(북쪽)까지를 물었다
    assert asked and abs(asked[0][0] - near[2]) < 1e-9 and abs(asked[0][1] - math.pi / 2) < 1e-6


def test_aim_turn_is_watched_and_holds_on_a_new_obstacle():
    fsm, near, cart, _ = r3_skewed(0.96)
    [aim] = paths(tick(fsm, 1.2, near, cart))
    mid = (near[0], near[1], near[2] - 0.3)
    asked = []
    cmds = tick(fsm, 1.3, mid, turn_hit_at(cart, near[:2], asked), speed=(0.0, -0.5))
    assert any(isinstance(c, CancelNav) for c in cmds) and logs(cmds, "why=aim_blocked")
    # 감시는 남은 회전(지금 방향 → GO 길 첫 방향)만 본다
    assert asked and abs(asked[0][0] - mid[2]) < 1e-9 and abs(asked[0][1] - math.pi / 2) < 1e-6
    assert fsm.state() == BLOCKED
    # 늦게 온 돌기 성공은 HOLD를 풀지 못한다
    assert not paths(real(fsm.nav_result(aim.seq, "succeeded", 1.4, mid, cart)))


def test_nav_goal_plan_fix_aims_first_like_cartq_new_1():
    # Nav2 goal(R6 끝 회전) 계획에서 옮길 때도 같다: 선 자세가 길과 0.96 rad 어긋나면 먼저 돈다
    start = (1.30, 0.20, math.pi / 2)
    target = (1.30, 0.53, math.pi)
    cart = seen([CART])
    fsm = fsm_at(start, cart, **ON)
    assert [c for c in real(fsm.move("g", 0.1, "clean_start_9", target, [], start, mode="nav_goal"))
            if isinstance(c, SendNavGoal)]
    fsm.nav_plan([(1.30, 0.20 + 0.01 * k) for k in range(33)] + [target[:2]])
    near = (1.30, 0.30, math.pi / 2 + 0.96)
    cmds = tick(fsm, 1.0, near, cart, speed=DRIVING)
    assert any(isinstance(c, CancelNavGoal) for c in cmds) and logs(cmds, "site=R6")
    assert not [c for c in fsm.nav_goal_result(1, "canceled", 1.1, near) if isinstance(c, Finish)]
    [aim] = paths(tick(fsm, 1.2, near, cart))
    assert len(aim.poses) == 1 and not aim.free_heading and abs(aim.poses[0][2] - math.pi / 2) < 1e-6
    here = (near[0], near[1], math.pi / 2)
    [go] = paths(real(fsm.nav_result(aim.seq, "succeeded", 2.0, here, cart)))
    assert go.free_heading and len(go.poses) > 1
    end = (go.poses[-1][0], go.poses[-1][1], math.pi / 2)
    [turn] = paths(real(fsm.nav_result(go.seq, "succeeded", 4.0, end, cart)))
    assert len(turn.poses) == 1 and abs(turn.poses[0][2] - math.pi) < 1e-9


# ---- 12-11 사용자 결정 1: GO 길을 꺾는 점마다 끊어 "제자리 돌기 → 곧은 길"로 보낸다(cartq 두 번 불합격) ----
BEND = (1.30, 0.30)


def bent_fix(target=(1.30, 0.53, math.pi)):
    """Nav2 goal 계획이 동쪽으로 가다 BEND에서 북쪽으로 꺾여 카트 남서 모서리 아래 끝(서쪽으로 돎)에 닿는다.
    끝 회전(R6)이 카트에 걸려 멈춘 자세에서 옮기는 길은 로봇 → BEND → 옮길 자리로 한 번 꺾인다."""
    start = (1.10, 0.30, 0.0)
    cart = seen([CART])
    fsm = fsm_at(start, cart, **ON)
    assert [c for c in real(fsm.move("g", 0.1, "clean_start_9", target, [], start, mode="nav_goal"))
            if isinstance(c, SendNavGoal)]
    east = [(1.10 + 0.01 * k, 0.30) for k in range(21)]
    north = [(1.30, 0.30 + 0.01 * k) for k in range(1, 24)]
    fsm.nav_plan(east + north + [target[:2]])
    near = (1.25, 0.30, 0.0)
    cmds = tick(fsm, 1.0, near, cart, speed=DRIVING)
    assert any(isinstance(c, CancelNavGoal) for c in cmds) and logs(cmds, "site=R6")
    assert not [c for c in fsm.nav_goal_result(1, "canceled", 1.1, near) if isinstance(c, Finish)]
    return fsm, near, cart, target


def straight(path, yaw):
    return all(abs(math.remainder(p[2] - yaw, math.tau)) < 1e-6 for p in path.poses[:-1])


def test_go_path_with_a_bend_is_sent_as_straight_pieces_with_a_turn_in_place_between():
    fsm, near, cart, target = bent_fix()
    [go1] = paths(tick(fsm, 1.2, near, cart))
    # 첫 조각: 지금 자리에서 꺾는 점까지만, 몸 방향(동쪽) 그대로
    assert go1.free_heading and not go1.reverse and straight(go1, 0.0)
    assert math.dist(go1.poses[-1][:2], BEND) < 1e-6
    assert all(abs(p[1] - 0.30) < 1e-9 for p in go1.poses)
    # 꺾는 점: 제자리에서 다음 조각 방향(북쪽)으로 돈다
    at_bend = (BEND[0], BEND[1], 0.0)
    [aim] = paths(real(fsm.nav_result(go1.seq, "succeeded", 3.0, at_bend, cart)))
    assert len(aim.poses) == 1 and not aim.free_heading and abs(aim.poses[0][2] - math.pi / 2) < 1e-6
    # 다음 조각: 꺾는 점에서 옮길 자리까지 곧게 북쪽
    [go2] = paths(real(fsm.nav_result(aim.seq, "succeeded", 4.0, (*BEND, math.pi / 2), cart)))
    assert go2.free_heading and straight(go2, math.pi / 2)
    stop_at = go2.poses[-1]
    assert abs(stop_at[0] - 1.30) < 1e-6 and stop_at[1] < target[1] and target[1] - stop_at[1] <= 0.10 + 1e-6
    # 옮긴 자리에서 끝 방향으로 돌고 끝난다. 옮기기는 조각 수와 상관없이 한 번으로 센다
    end = (stop_at[0], stop_at[1], math.pi / 2)
    [turn] = paths(real(fsm.nav_result(go2.seq, "succeeded", 6.0, end, cart)))
    assert len(turn.poses) == 1 and abs(turn.poses[0][2] - math.pi) < 1e-9
    assert fsm._active.fixes == 1


def test_the_turn_at_a_bend_keeps_the_rotation_area_check():
    fsm, near, cart, _ = bent_fix()
    [go1] = paths(tick(fsm, 1.2, near, cart))
    at_bend = (BEND[0], BEND[1], 0.0)
    asked = []
    assert not tick(fsm, 2.9, at_bend, turn_hit_at(cart, BEND, asked))  # 곧은 조각 감시는 돌기를 묻지 않는다
    cmds = real(fsm.nav_result(go1.seq, "succeeded", 3.0, at_bend, cart))
    assert not paths(cmds) and logs(cmds, "why=aim_blocked") and fsm.state() == BLOCKED
    assert asked and abs(asked[0][0]) < 1e-9 and abs(asked[0][1] - math.pi / 2) < 1e-6


def test_after_an_aim_a_piece_heading_that_moved_is_checked_and_aimed_again():
    # Codex 검토(12-11): AIM 뒤 실제 자리에서 조각 끝 방향이 바뀌면 그 방향도 회전 영역을 보고 돈다
    fsm, near, cart, _ = bent_fix()
    [go1] = paths(tick(fsm, 1.2, near, cart))
    [aim] = paths(real(fsm.nav_result(go1.seq, "succeeded", 3.0, (*BEND, 0.0), cart)))
    moved = (BEND[0] + 0.03, BEND[1], math.pi / 2)  # 조각 끝(북쪽 약 0.15 m) 방향이 약 0.2 rad 바뀐 자리
    asked = []
    fsm._seen = turn_hit_at(cart, moved[:2], asked)  # 결과가 오는 때 그 자리 회전만 걸리는 costmap
    cmds = real(fsm.nav_result(aim.seq, "succeeded", 4.0, moved, cart))
    assert not paths(cmds) and logs(cmds, "why=aim_blocked") and asked and abs(asked[0][0] - moved[2]) < 1e-9


def test_aims_that_never_settle_on_a_piece_hold_blocked():
    # Codex 재검토(12-11): 돈 뒤마다 자리가 바뀌어 다시 돌아야 하면 끝없이 돌 수 있다. 한 조각에서 두 번 돌고도 안 맞으면 선다
    fsm, near, cart, _ = bent_fix()
    [go1] = paths(tick(fsm, 1.2, near, cart))
    [aim] = paths(real(fsm.nav_result(go1.seq, "succeeded", 3.0, (*BEND, 0.0), cart)))
    moved = (BEND[0] + 0.03, BEND[1], math.pi / 2)
    [aim2] = paths(real(fsm.nav_result(aim.seq, "succeeded", 4.0, moved, cart)))
    assert len(aim2.poses) == 1
    back = (BEND[0] - 0.03, BEND[1], aim2.poses[0][2])
    cmds = real(fsm.nav_result(aim2.seq, "succeeded", 5.0, back, cart))
    assert not paths(cmds) and logs(cmds, "why=aim_unsettled") and fsm.state() == BLOCKED


def test_the_aim_count_starts_again_on_a_skipped_to_piece():
    # Codex 재검토(12-11): 돌다 조각 끝에 닿아 그 조각을 건너뛰면 다음 조각의 AIM 수는 0부터다
    fsm, near, cart, _ = bent_fix()
    fsm._active.fix.aims = 2  # 앞 조각에서 이미 두 번 돈 것으로 둔다
    g = fsm._active
    g.fix.ends = [(1.25, 0.30), BEND, (1.30, 0.45)]
    g.fix.held = False
    cmds = real(fsm._next_piece(g, 1.3, (1.25, 0.30, math.pi / 2), after_aim=True))
    assert not logs(cmds, "aim_unsettled") and paths(cmds)


def test_reaching_the_cap_from_hold_is_logged():
    # Codex 검토(12-11): no_spot로 선 뒤 다시 찾다 상한을 넘으면 why=max_fixes도 남긴다(3회차 기준에서 센다)
    boxed = seen([(0.90, 1.70, 0.43, 0.44), (0.90, 1.70, 0.60, 0.61)])
    pose = (1.30, 0.52, 0.0)
    target = (1.30, 0.20, -math.pi / 2)
    fsm = fsm_at(pose, boxed, **ON)
    fsm.move("g", 0.1, "E-1", target, [pose[:2], target[:2]], pose)
    cmds = tick(fsm, 0.2, pose, boxed)
    assert logs(cmds, "why=no_spot")
    for k in range(1, 6):
        cmds += tick(fsm, 0.2 + 1.1 * k, pose, boxed)
    assert len(logs(cmds, "why=max_fixes")) == 1 and fsm.state() == BLOCKED


def test_a_go_piece_a_little_off_the_heading_still_turns_in_place_first():
    # cartq_new_4: 첫 마디가 몸 방향과 약 0.2 rad 달라 돌지 않고 호를 그렸다고 본다. 목표 확인 yaw(0.12)보다 크면 돈다
    fsm, near, cart, _ = r3_skewed(0.15)
    [aim] = paths(tick(fsm, 1.2, near, cart))
    assert len(aim.poses) == 1 and abs(aim.poses[0][2] - math.pi / 2) < 1e-6


def test_fix_paths_are_marked_for_recording_and_leg_paths_are_not():
    fsm, near, cart, _ = r3_skewed(0.96)
    [aim] = paths(tick(fsm, 1.2, near, cart))
    [go] = paths(real(fsm.nav_result(aim.seq, "succeeded", 2.0, (near[0], near[1], math.pi / 2), cart)))
    assert (aim.guard, go.guard) == ("aim", "go")
    fsm2 = fsm_at(BOXQ5, CLEAR, **ON)
    [leg] = paths(fsm2.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5))
    assert leg.guard == ""


# ---- 12-11 사용자 결정 3: 한 다리에서 옮기기는 종류와 상관없이 3번까지, 넘으면 서서 BLOCKED ----
def test_relocations_of_any_kind_are_capped_per_leg():
    # 12-10 cartn_new_3 · tfix_new_2: GO 길을 보내지 않는 옮기기(서서 다시 보면 빔 등)는 세지 않아 수십 번 되풀이됐다
    pose = (1.314, 0.523, -0.37)
    far = (pose[0] + 0.6 * math.cos(-0.37), pose[1] + 0.6 * math.sin(-0.37))
    fsm = fsm_at(pose, CLEAR, **ON)
    fsm.move("g", 0.1, "E-1", (*far, -0.37), [pose[:2], far], pose)
    turned = (pose[0], pose[1], -1.2)
    t = 0.5
    for k in range(3):
        cmds = tick(fsm, t, turned, speed=(0.0, 0.8))
        assert logs(cmds, "kind=blocked site=R7"), k
        cmds = tick(fsm, t + 4.0, turned, CLEAR)
        assert logs(cmds, "kind=done site=R7") and paths(cmds), k
        t += 5.0
    cmds = tick(fsm, t, turned, speed=(0.0, 0.8))
    assert logs(cmds, "kind=blocked site=R7") and logs(cmds, "why=max_fixes")
    assert any(isinstance(c, CancelNav) for c in cmds) and fsm.state() == BLOCKED
    # 서서 다시 봐도 옮기지 않는다(막혀 있으면 그대로 BLOCKED)
    assert not paths(tick(fsm, t + 4.0, turned))
    assert fsm.state() == BLOCKED


def test_a_fix_that_folds_a_recovery_gives_its_attempt_back():
    # Codex P1(12-10): 접은 복구의 시도 횟수가 남아 새 복구를 막았다. 그 몫은 옮기기 횟수로 센다
    from pode_fsm.records import Recovery
    fsm = fsm_at(BOXQ5, CLEAR, **ON)
    fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    tick(fsm, 0.2, BOXQ5, CARTED)
    g = fsm._active
    fsm._count_attempt(BOXQ5)
    r = fsm._recovery = Recovery(stuck_s=0.0)
    cmds = real(fsm._follow_again(g, r, 0.3, BOXQ5))
    assert logs(cmds, "kind=blocked site=R1") and fsm._recovery is None
    assert fsm.recovery_attempts_used == 0 and g.fixes == 1
