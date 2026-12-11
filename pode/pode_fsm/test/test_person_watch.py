"""사람 모형 · 카트 판단(먼저 멈춤 → 기다림 → 우회). ROS 없이 돌고 시각은 초로 준다."""
import math

import pytest
from pode_fsm.backup import BackUp
from pode_fsm.core import BLOCKED, MOVING, ClearCostmap, Finish, FsmParams, PodeFsm, SendPath
from pode_fsm.geometry import Polyline
from pode_fsm.nav_goal import MODE_NAV_GOAL, SendNavGoal
from pode_fsm.person_moves import PlanPath
from pode_fsm.person_watch import (
    COSTMAP,
    LEAVES_ZONE,
    NO_PATH,
    NOT_JOINED,
    TOO_CLOSE,
    TOO_LONG,
    PersonParams,
    Seen,
    along_on,
    detour_problem,
    kind_of,
    parse_zones,
    zones_on,
)

NORTH = math.pi / 2
START, END = (0.35, 1.55), (0.35, 2.65)
POSE = (0.35, 1.60, NORTH)
STILL, DRIVING = (0.0, 0.0), (0.2, 0.0)
PERSON_AT = (0.35, 2.00)  # 로봇 중심에서 길을 따라 0.40
ZONES = "T:0,1,1,3"
# 사람 동쪽으로 돌아 0.30 너머(2.30)에서 길로 돌아오는 우회 길
DETOUR = [(0.35, 1.60), (0.60, 2.00), (0.35, 2.30)]


def clear(_points):
    return False


def blocked(_points):
    return True


def lidar_at(x=PERSON_AT[0], y=PERSON_AT[1], r=0.08):
    """라이다 코스트맵: (x, y)에서 r 안의 점이 막혔다(inscribed 이상)."""
    return lambda points: any(math.dist(p, (x, y)) <= r for p in points)


def kinds(cmds):
    return [type(c).__name__ for c in cmds]


def of(cmds, kind):
    return [c for c in cmds if isinstance(c, kind)]


def make(t=0.0, pose=POSE, local_yield=False, fsm_params=None, **person):
    person.setdefault("enabled", True)
    person.setdefault("zones", parse_zones(ZONES))
    values = {"local_yield": local_yield, "heartbeat_timeout_s": 0.0, **(fsm_params or {})}
    fsm = PodeFsm(FsmParams(**values), person=PersonParams(**person))
    fsm.tick(t, pose, STILL, clear)
    return fsm


def go(fsm, t=0.0, pose=POSE, target_id="T", mode=""):
    return fsm.move("g", t, target_id, (*END, NORTH), [START, END], pose, mode=mode)


def person(x=PERSON_AT[0], y=PERSON_AT[1], kind="person"):
    return [Seen(kind, x, y)]


def logged(fsm, head):
    """take_person_logs에 head로 시작하는 줄이 있다(뒤에 횟수가 붙는다)."""
    return any(line.startswith(head + " ") for line in fsm.take_person_logs())


def old_seq(cmds):
    return [c.seq for c in cmds if isinstance(c, (SendPath, SendNavGoal))][-1]


def cancelled(fsm, seq, t, mode=""):
    """멈춘 Nav2 동작의 취소 결과가 온다."""
    if mode == MODE_NAV_GOAL:
        return fsm.nav_goal_result(seq, "canceled", t, POSE)
    return fsm.nav_result(seq, "canceled", t, POSE, clear)


def stopped_for(fsm, t=1.0, items=None, mode="", target_id="T", answer=True):
    """길 위 사람 앞에서 선 상태(시각 t)를 만든다. answer면 취소 결과도 곧 온다."""
    seq = old_seq(go(fsm, 0.0, mode=mode, target_id=target_id))
    fsm.see(t, items if items is not None else person())
    cmds = fsm.tick(t, POSE, DRIVING, clear)
    if answer:
        assert cancelled(fsm, seq, t + 0.01, mode) == []
    return cmds


def run(fsm, t0, t1, items=..., pose=POSE, speed=STILL, obstacle=clear, dt=0.05):
    """t0~t1을 dt마다 돈다. items가 ...이면 비전을 넣지 않는다(끊김)."""
    out, t = [], t0
    while t <= t1 + 1e-9:
        if items is not ...:
            fsm.see(t, items)
        out += fsm.tick(t, pose, speed, obstacle)
        t = round(t + dt, 6)
    return out


# ---- 순수 계산 ----
def test_zone_text_gives_named_rectangle_groups():
    zones = parse_zones("HALL:0,0,1.98,0.395, 0,0.395,1.78,0.63; EXPRESS:0.5,0.794,1.574,0.98")
    assert zones == (("HALL", ((0.0, 0.0, 1.98, 0.395), (0.0, 0.395, 1.78, 0.63))),
                     ("EXPRESS", ((0.5, 0.794, 1.574, 0.98),)))
    assert parse_zones("") == ()
    with pytest.raises(ValueError):
        parse_zones("HALL:0,0,1")


def test_only_zones_the_original_path_passes_are_allowed():
    zones = parse_zones("A:0,0,1,1;B:1,0,2,1;C:0,1,1,2")
    rects = zones_on(zones, [(0.5, 0.5), (1.5, 0.5)])
    assert rects == [(0.0, 0.0, 1.0, 1.0), (1.0, 0.0, 2.0, 1.0)]


def test_a_point_is_on_the_way_only_ahead_inside_the_corridor_and_reach():
    line = Polyline([START, END])
    assert along_on(line, 0.05, PERSON_AT, 0.12, 0.45) == pytest.approx(0.40)
    assert along_on(line, 0.05, (0.46, 2.0), 0.12, 0.45) == pytest.approx(0.40)
    assert along_on(line, 0.05, (0.48, 2.0), 0.12, 0.45) is None, "beside the corridor"
    assert along_on(line, 0.05, (0.35, 2.2), 0.12, 0.45) is None, "farther than the reach"


def test_class_names_come_from_the_parameters():
    p = PersonParams(person_classes=("human",), cart_classes=("cart", "object"))
    assert [kind_of(c, p) for c in ("human", "object", "person", "robot")] == [
        "person", "cart", None, None]


def test_detour_checks_each_bar():
    p = PersonParams(enabled=True)
    rects = [(0.0, 1.0, 1.0, 3.0)]
    start, goal = DETOUR[0], DETOUR[-1]
    ok = detour_problem(DETOUR, start, goal, rects, [PERSON_AT], p, 0.15)
    assert ok == ""
    assert detour_problem(DETOUR[:1], start, goal, rects, [PERSON_AT], p, 0.15) == NO_PATH
    assert detour_problem(DETOUR, start, (0.35, 2.6), rects, [PERSON_AT], p, 0.15) == NOT_JOINED
    out = [(0.35, 1.60), (1.20, 2.00), (0.35, 2.30)]
    assert detour_problem(out, start, goal, rects, [PERSON_AT], p, 0.15) == LEAVES_ZONE
    wide = [(0.35, 1.60), (0.95, 1.60), (0.95, 2.30), (0.35, 2.30)]
    assert detour_problem(wide, start, goal, rects, [PERSON_AT], p, 0.15) == TOO_LONG
    through = [(0.35, 1.60), (0.40, 2.00), (0.35, 2.30)]
    assert detour_problem(through, start, goal, rects, [PERSON_AT], p, 0.15) == TOO_CLOSE


# ---- 기본 꺼짐과 시작 조건 ----
def test_off_by_default_vision_changes_nothing():
    fsm = PodeFsm(FsmParams(local_yield=False, heartbeat_timeout_s=0.0))
    fsm.tick(0.0, POSE, STILL, clear)
    go(fsm)
    fsm.see(1.0, person())
    assert fsm.tick(1.0, POSE, DRIVING, clear) == []
    assert fsm.state() == MOVING and fsm.person_obstacle() is None


def test_a_person_on_the_path_within_reach_stops_the_leg_at_once():
    fsm = make()
    cmds = stopped_for(fsm)
    assert kinds(cmds) == ["CancelNav"]
    assert fsm.state() == BLOCKED
    assert fsm.person_obstacle() == (*PERSON_AT, "person")
    assert fsm.take_person_logs()[0].startswith("PERSON_STOP kind=person along=0.40")


def test_a_person_farther_than_the_reach_or_beside_the_path_is_left_alone():
    for spot in [(0.35, 2.30), (0.50, 2.00)]:
        fsm = make()
        assert stopped_for(fsm, items=person(*spot), answer=False) == []
        assert fsm.state() == MOVING


def test_no_vision_and_no_lidar_obstacle_means_no_new_stop():
    fsm = make()
    go(fsm)
    assert run(fsm, 0.0, 2.0, speed=DRIVING) == []
    fsm.see(2.0, person(), lost=True)  # 끊김 표지가 섞인 판단도 끊김이다
    assert fsm.tick(2.1, POSE, DRIVING, clear) == []
    assert fsm.state() == MOVING


def test_robots_and_unknown_kinds_are_not_fed_in():
    fsm = make()
    assert stopped_for(fsm, items=[], answer=False) == []


# ---- 기다림 안에 비키면 가던 길로 ----
def test_a_person_who_leaves_within_the_wait_lets_the_robot_go_on_the_same_path():
    fsm = make()
    stopped_for(fsm)
    assert run(fsm, 1.05, 2.0, person()) == []
    assert run(fsm, 2.05, 2.45, []) == [], "waits clear_s after the last sight"
    cmds = run(fsm, 2.5, 2.6, [])
    [send] = of(cmds, SendPath)
    assert not of(cmds, PlanPath)
    xs = {round(x, 3) for x, _, _ in send.poses}
    assert xs == {0.35} and send.poses[-1][:2] == pytest.approx(END)
    assert fsm.state() == MOVING and fsm.person_obstacle() is None


def test_after_the_person_leaves_lidar_still_seeing_something_hands_over_to_lidar():
    fsm = make()
    stopped_for(fsm)
    cmds = run(fsm, 1.05, 1.6, [], obstacle=blocked)
    assert cmds == [] and fsm.person_obstacle() is None
    assert logged(fsm, "PERSON_FALLBACK why=lidar_only")
    assert fsm._active.waiting_since is not None
    cmds = run(fsm, 1.65, 3.0, [])  # 라이다 흐름: 트이면 남은 길을 다시 보낸다
    assert len(of(cmds, SendPath)) == 1


# ---- 계속 있으면 기다린 뒤 우회 ----
def test_a_person_who_stays_gets_a_detour_request_only_after_the_wait():
    fsm = make(wait_s=3.0)
    stopped_for(fsm)
    assert of(run(fsm, 1.05, 3.95, person()), PlanPath) == []
    [ask] = of(run(fsm, 4.0, 4.0, person()), PlanPath)
    assert ask.start == pytest.approx(POSE)
    assert ask.goal == pytest.approx((0.35, 2.30, NORTH))  # 사람 너머 rejoin_m 0.30
    assert fsm.state() == BLOCKED


def test_a_checked_detour_is_driven_as_a_path_then_the_leg_goes_on():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    assert isinstance(send, SendPath) and send.seq == ask.seq and send.final_goal is False
    assert send.poses[0][:2] == pytest.approx(DETOUR[0])
    assert send.poses[-1] == pytest.approx((0.35, 2.30, NORTH))
    assert fsm.state() == MOVING and fsm.person_obstacle() is None
    assert run(fsm, 2.1, 3.0, person(), speed=DRIVING) == [], "no stop for the known person"
    rejoin = (0.35, 2.30, NORTH)
    cmds = fsm.nav_result(send.seq, "succeeded", 3.05, rejoin, clear)
    [rest] = of(cmds, SendPath)
    assert rest.seq > send.seq and rest.final_goal is True
    assert rest.poses[0][:2] == pytest.approx((0.35, 2.30), abs=0.03)
    assert rest.poses[-1][:2] == pytest.approx(END)
    assert any(t.startswith("PERSON_REJOIN") for t in fsm.take_person_logs())


@pytest.mark.parametrize("points, why", [
    ([(0.35, 1.60), (1.20, 2.00), (0.35, 2.30)], LEAVES_ZONE),
    ([(0.35, 1.60), (0.40, 2.00), (0.35, 2.30)], TOO_CLOSE),
    ([], NO_PATH),
])
def test_a_bad_detour_is_refused_tried_once_more_then_the_robot_stays(points, why):
    fsm = make(wait_s=1.0, retry_s=1.0, detour_tries=2)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    assert fsm.plan_result(ask.seq, points, 2.05, POSE, clear) == []
    assert f"PERSON_DETOUR_REJECT why={why} tries_left=1" in fsm.take_person_logs()
    assert fsm.state() == BLOCKED
    [again] = of(run(fsm, 2.1, 3.1, person()), PlanPath)
    assert again.seq > ask.seq
    assert fsm.plan_result(again.seq, points, 3.15, POSE, clear) == []
    assert of(run(fsm, 3.2, 8.0, person()), PlanPath) == []
    assert fsm.state() == BLOCKED and fsm.has_goal()


def test_a_detour_over_a_lidar_obstacle_is_refused():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)

    def east(points):
        return any(x > 0.55 for x, _ in points)
    assert fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, east) == []
    assert f"PERSON_DETOUR_REJECT why={COSTMAP} tries_left=1" in fsm.take_person_logs()


def test_no_planner_answer_counts_as_a_refused_detour():
    fsm = make(wait_s=1.0, plan_timeout_s=2.0)
    stopped_for(fsm)
    run(fsm, 1.05, 2.0, person())
    run(fsm, 2.05, 4.0, person())
    assert "PERSON_DETOUR_REJECT why=plan_timeout tries_left=1" in fsm.take_person_logs()


def test_a_person_who_leaves_while_the_path_is_planned_lets_the_robot_go_on():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    run(fsm, 2.05, 2.6, [])
    assert fsm.plan_result(ask.seq, DETOUR, 2.65, POSE, clear) == []
    [send] = of(run(fsm, 2.7, 2.7, []), SendPath)
    assert {round(x, 3) for x, _, _ in send.poses} == {0.35}


def test_a_failed_detour_stands_again_and_goes_on_when_the_person_leaves():
    fsm = make(wait_s=1.0, detour_tries=1)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    mid = (0.55, 1.90, 1.2)
    assert fsm.nav_result(ask.seq, "aborted", 2.5, mid, clear) == []
    assert fsm.state() == BLOCKED
    assert of(run(fsm, 2.55, 4.0, person(), pose=mid), PlanPath) == []
    [send] = of(run(fsm, 4.05, 4.7, [], pose=mid), SendPath)
    assert send.poses[-1][:2] == pytest.approx(END)


def test_standing_on_the_detour_with_lidar_blocked_cancels_it():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    assert run(fsm, 2.1, 2.9, person(), obstacle=blocked) == []
    cmds = run(fsm, 2.95, 3.2, person(), obstacle=blocked)
    assert kinds(cmds) == ["CancelNav"]
    assert fsm.state() == BLOCKED


# ---- 카트: 기다리지 않고 정적 회피 ----
def test_a_cart_is_detoured_right_after_the_map_settles_without_the_person_wait():
    fsm = make(wait_s=3.0, cart_settle_s=1.2)
    cmds = stopped_for(fsm, items=person(kind="cart"))
    assert kinds(cmds) == ["CancelNav"] and fsm.person_obstacle()[2] == "cart"
    cart = person(kind="cart")
    assert of(run(fsm, 1.05, 2.15, cart), PlanPath) == []
    assert len(of(run(fsm, 2.2, 2.2, cart), PlanPath)) == 1


def test_a_cart_that_turns_out_to_be_a_person_waits_the_person_wait():
    fsm = make(wait_s=3.0, cart_settle_s=1.2)
    stopped_for(fsm, items=person(kind="cart"))
    assert of(run(fsm, 1.05, 3.95, person()), PlanPath) == []
    assert len(of(run(fsm, 4.0, 4.0, person()), PlanPath)) == 1


# ---- 비전 끊김: 길 위 stop_m 안 라이다 장애물을 사람으로 보고 똑같이 한다(사용자 12-10 저녁) ----
def test_vision_lost_while_waiting_keeps_standing_for_the_lidar_object_as_a_person():
    fsm = make(wait_s=3.0, stale_s=0.5)
    stopped_for(fsm)
    cmds = run(fsm, 1.05, 3.95, ..., obstacle=lidar_at())
    assert of(cmds, PlanPath) == [] and not (of(cmds, BackUp) or of(cmds, ClearCostmap))
    assert not logged(fsm, "PERSON_FALLBACK")
    assert fsm.person_obstacle()[2] == "person" and fsm.state() == BLOCKED
    assert len(of(run(fsm, 4.0, 4.0, ..., obstacle=lidar_at()), PlanPath)) == 1


def test_vision_lost_and_the_lidar_object_gone_lets_the_robot_go_on():
    fsm = make(wait_s=3.0)
    stopped_for(fsm)
    # 마지막 감지(1.0)는 stale_s 0.5 동안 쓰고, 그 뒤 라이다가 clear_s 0.5 동안 비면 간다
    assert run(fsm, 1.05, 1.95, ..., obstacle=clear) == []
    [send] = of(run(fsm, 2.0, 2.1, ..., obstacle=clear), SendPath)
    assert send.poses[-1][:2] == pytest.approx(END) and fsm.state() == MOVING


def test_a_lost_marker_in_the_message_is_vision_lost_too():
    fsm = make()
    stopped_for(fsm)
    fsm.see(1.1, [], lost=True)
    assert fsm.tick(1.1, POSE, STILL, lidar_at()) == []
    assert not logged(fsm, "PERSON_FALLBACK") and fsm.person_obstacle() is not None


def test_while_standing_for_a_person_lidar_never_starts_a_backup():
    fsm = make(wait_s=3.0)
    stopped_for(fsm)
    cmds = run(fsm, 1.05, 3.9, person(), obstacle=blocked)
    assert cmds == [] and fsm.state() == BLOCKED


# ---- 우회하지 않는 다리 ----
def test_a_cleaning_line_stands_but_never_detours():
    fsm = make(wait_s=1.0)
    stopped_for(fsm, target_id="clean_line_3")
    assert of(run(fsm, 1.05, 5.0, person()), PlanPath) == []
    assert "PERSON_HOLD kind=person why=no_detour_leg" in fsm.take_person_logs()
    assert fsm.state() == BLOCKED


def test_without_zones_the_robot_stands_and_leaves_it_to_the_fleet():
    fsm = make(wait_s=1.0, zones=())
    stopped_for(fsm)
    assert of(run(fsm, 1.05, 5.0, person()), PlanPath) == []
    assert fsm.state() == BLOCKED and fsm.person_obstacle() is not None


def test_the_late_cancel_result_of_the_stopped_path_does_not_end_the_goal():
    fsm = make()
    stopped_for(fsm)
    assert fsm.has_goal() and fsm.state() == BLOCKED


def test_a_new_goal_drops_the_hold():
    fsm = make()
    stopped_for(fsm)
    go(fsm, 1.5)
    assert fsm.person_obstacle() is None and fsm.state() == MOVING


# ---- nav_goal 다리 ----
def test_a_nav_goal_leg_pauses_and_sends_the_same_goal_again_when_the_person_leaves():
    fsm = make(local_yield=True)
    [goal] = of(go(fsm, mode=MODE_NAV_GOAL), SendNavGoal)
    fsm.see(1.0, person())
    assert kinds(fsm.tick(1.0, POSE, DRIVING, clear)) == ["CancelNavGoal"]
    assert fsm.nav_goal_result(goal.seq, "canceled", 1.1, POSE) == []
    assert fsm.has_goal() and fsm.state() == BLOCKED
    assert run(fsm, 1.05, 2.0, person()) == [], "no local yield while standing"
    [again] = of(run(fsm, 2.05, 2.6, []), SendNavGoal)
    assert again.pose == goal.pose and again.seq > goal.seq


def test_a_nav_goal_leg_detours_with_a_path_then_sends_its_goal_again():
    fsm = make(wait_s=1.0)
    stopped_for(fsm, mode=MODE_NAV_GOAL)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    assert isinstance(send, SendPath)
    cmds = fsm.nav_result(send.seq, "succeeded", 3.0, (0.35, 2.30, NORTH), clear)
    [again] = of(cmds, SendNavGoal)
    assert again.pose[:2] == pytest.approx(END)


def test_a_nav_goal_cancel_during_the_detour_also_cancels_the_path():
    fsm = make(wait_s=1.0)
    stopped_for(fsm, mode=MODE_NAV_GOAL)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    cmds = fsm.cancel("g", 2.5)
    assert "CancelNav" in kinds(cmds) and of(cmds, Finish)


def test_a_nav_goal_leg_watches_the_nav2_path_when_one_is_fresh():
    curve = [(0.35, 1.60), (0.35, 1.80), (0.70, 1.80), (0.70, 2.65), (0.35, 2.65)]
    fsm = make()
    go(fsm, mode=MODE_NAV_GOAL)
    fsm.nav_plan(0.9, curve)
    fsm.see(1.0, person(0.35, 2.15))  # 곧은 줄 위지만 Nav2 길에서 0.35 m
    assert fsm.tick(1.0, POSE, DRIVING, clear) == []
    fsm.see(1.1, person(0.60, 1.80))  # Nav2 길 위 0.45 안
    assert kinds(fsm.tick(1.1, POSE, DRIVING, clear)) == ["CancelNavGoal"]


def test_a_nav_goal_leg_stops_for_a_person_the_nav2_path_already_bends_around():
    # 전역 코스트맵이 사람을 실어 Nav2 길이 팽창(0.15)만큼 비켜 그려진 경우
    curve = [(0.35, 1.60), (0.35, 1.80), (0.70, 1.80), (0.70, 2.65), (0.35, 2.65)]
    fsm = make()
    go(fsm, mode=MODE_NAV_GOAL)
    fsm.nav_plan(0.9, curve)
    fsm.see(1.0, person(0.35, 1.95))  # Nav2 길에서 0.15 m: corridor_m 0.12 + plan_bend_m 0.15 안
    assert kinds(fsm.tick(1.0, POSE, DRIVING, clear)) == ["CancelNavGoal"]
    narrow = make(plan_bend_m=0.0)
    go(narrow, mode=MODE_NAV_GOAL)
    narrow.nav_plan(0.9, curve)
    narrow.see(1.0, person(0.35, 1.95))
    assert narrow.tick(1.0, POSE, DRIVING, clear) == []


# ---- Codex 1차 검토 뒤 더한 경우 ----
def test_standing_for_a_person_stops_on_comm_loss_even_with_the_base_end_policy():
    from pode_fsm.order_fsm import OrderFsm
    from pode_fsm.order_queue import MODE_FOLLOW_PATH, OrderGoal, Seg
    fsm = OrderFsm(FsmParams(comm_loss_policy="base_end", local_yield=False),
                   person=PersonParams(enabled=True, zones=parse_zones("T:0,0,2,1")))
    here = (0.3, 0.3, 0.0)
    fsm.tick(0.0, here, STILL, clear)
    seg = Seg(1, MODE_FOLLOW_PATH, "FollowPath", ((0.3, 0.3, 0.0), (1.5, 0.3, 0.0)), None, "N1")
    cmds = fsm.move("g1", 1.0, "", (0.0, 0.0, 0.0), [], here,
                    order=OrderGoal("o1", 0, "", (seg,), ()))
    fsm.see(1.0, person(0.8, 0.3))
    assert "CancelNav" in kinds(fsm.tick(1.0, here, DRIVING, clear))
    fsm.nav_result(old_seq(cmds), "canceled", 1.05, here, clear)
    fsm.see(2.6, person(0.8, 0.3))
    cmds = fsm.tick(2.6, here, STILL, clear)  # heartbeat 없이 1.6 s
    assert [f.reason for f in of(cmds, Finish)] == ["HEARTBEAT_LOST"]


def test_a_detour_whose_segment_leaves_the_zones_between_inside_points_is_refused():
    p = PersonParams(enabled=True, detour_max_m=5.0)
    rects = [(0.0, 0.0, 1.0, 0.2), (0.8, 0.0, 1.0, 1.0)]  # ㄱ자
    pts = [(0.1, 0.1), (0.9, 0.9)]
    assert detour_problem(pts, pts[0], pts[1], rects, [(5.0, 5.0)], p, 0.15) == LEAVES_ZONE


def test_a_new_person_on_the_detour_stops_it():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    both = person() + person(0.475, 1.80)  # 우회 길 한가운데
    cmds = run(fsm, 2.1, 2.1, both, speed=DRIVING)
    assert kinds(cmds) == ["CancelNav"] and fsm.state() == BLOCKED


def test_a_slow_planner_answer_is_kept_while_the_person_is_still_seen():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    run(fsm, 2.05, 2.9, person())
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.95, POSE, clear)
    assert isinstance(send, SendPath)


def test_vision_lost_while_planning_keeps_the_detour_with_lidar():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    assert run(fsm, 2.05, 2.7, ..., obstacle=lidar_at()) == []
    assert not logged(fsm, "PERSON_FALLBACK")
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.75, POSE, lidar_at())
    assert isinstance(send, SendPath) and send.controller == "FollowPathGoal"


def test_nothing_new_is_sent_until_the_stopped_action_has_answered():
    fsm = make(wait_s=1.0)
    seq = old_seq(go(fsm))
    fsm.see(1.0, person())
    fsm.tick(1.0, POSE, DRIVING, clear)
    assert of(run(fsm, 1.05, 2.5, person()), PlanPath) == [], "old FollowPath still live"
    assert of(run(fsm, 2.55, 3.0, []), SendPath) == []
    cancelled(fsm, seq, 3.05)
    assert len(of(run(fsm, 3.1, 3.1, []), SendPath)) == 1


def test_a_stopped_action_that_never_answers_ends_the_goal():
    fsm = make(fsm_params={"retreat_stop_wait_s": 3.0})
    go(fsm)
    fsm.see(1.0, person())
    fsm.tick(1.0, POSE, DRIVING, clear)
    cmds = run(fsm, 1.05, 4.1, [])
    assert [f.reason for f in of(cmds, Finish)] == ["TIMEOUT"]


def test_without_a_nav2_path_the_heading_ahead_is_watched_too():
    fsm = make()
    east = (0.35, 1.60, 0.0)
    go(fsm, pose=east, mode=MODE_NAV_GOAL)
    fsm.see(1.0, person(0.70, 1.60))  # 바라보는 쪽 0.35, 목표 곧은 줄 밖
    assert kinds(fsm.tick(1.0, east, DRIVING, clear)) == ["CancelNavGoal"]


def test_standing_for_a_person_keeps_the_fixed_path_block_timeout():
    fsm = make(fsm_params={"block_timeout_s": 5.0}, zones=())
    stopped_for(fsm)
    cmds = run(fsm, 1.05, 6.1, person())
    assert [f.reason for f in of(cmds, Finish)] == ["TIMEOUT"]


def test_a_detour_near_any_seen_object_is_refused():
    p = PersonParams(enabled=True)
    start, goal = DETOUR[0], DETOUR[-1]
    rects = parse_zones(ZONES)[0][1]
    assert detour_problem(DETOUR, start, goal, rects, [PERSON_AT], p, 0.15) == ""
    assert detour_problem(DETOUR, start, goal, rects, [PERSON_AT, (0.475, 1.80)], p,
                          0.15) == TOO_CLOSE


# ---- Codex 2차 검토 뒤 더한 경우 ----
def test_a_zone_gap_narrower_than_any_sample_step_is_refused():
    p = PersonParams(enabled=True, detour_max_m=5.0)
    rects = [(0.0, 0.0, 1.0, 0.5), (0.0, 0.505, 1.0, 1.0)]  # 5 mm 틈
    pts = [(0.5, 0.25), (0.5, 0.75)]
    assert detour_problem(pts, pts[0], pts[1], rects, [(5.0, 5.0)], p, 0.15) == LEAVES_ZONE
    touching = [(0.0, 0.0, 1.0, 0.5), (0.0, 0.5, 1.0, 1.0)]
    assert detour_problem(pts, pts[0], pts[1], touching, [(5.0, 5.0)], p, 0.15) == ""


def detouring(fsm):
    """사람 앞에서 서고, 기다리고, 우회 길을 받아 달리기 시작한 상태(시각 2.05)."""
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    return send.seq


def test_an_object_between_the_robot_off_the_path_and_the_path_keeps_it_standing():
    fsm = make(wait_s=1.0)
    seq = detouring(fsm)
    off = (0.58, 1.97, 1.0)  # 우회 길 위, 원래 길에서 0.23 m 옆
    cart = person(0.50, 1.97, kind="cart")  # 원래 길에서 0.15 m(길 밖), 돌아가는 길 위
    assert "CancelNav" in kinds(run(fsm, 2.1, 2.1, person() + cart, pose=off, speed=DRIVING))
    fsm.nav_result(seq, "canceled", 2.15, off, clear)
    cmds = run(fsm, 2.2, 4.0, cart, pose=off)  # 원래 사람은 비켰다
    assert of(cmds, SendPath) == [] and fsm.state() == BLOCKED


def test_vision_lost_during_the_detour_drives_on_with_lidar_watching_the_detour():
    fsm = make(wait_s=1.0)
    seq = detouring(fsm)
    assert run(fsm, 2.1, 2.7, ..., speed=DRIVING, obstacle=lidar_at()) == []
    fsm.take_person_logs()
    fsm.nav_result(seq, "succeeded", 3.0, (0.35, 2.30, NORTH), lidar_at())
    assert logged(fsm, "PERSON_REJOIN")


def test_without_vision_a_lidar_object_on_the_detour_stops_it():
    fsm = make(wait_s=1.0)
    detouring(fsm)
    on_detour = lidar_at(0.53, 1.89)  # 우회 길 위 0.34 m
    assert run(fsm, 2.1, 2.5, ..., speed=DRIVING, obstacle=on_detour) == [], "vision still fresh"
    assert "CancelNav" in kinds(run(fsm, 2.55, 2.55, ..., speed=DRIVING, obstacle=on_detour))


def test_after_a_failed_detour_nothing_is_sent_until_the_robot_stands():
    fsm = make(wait_s=1.0)
    seq = detouring(fsm)
    fsm.nav_result(seq, "aborted", 2.5, POSE, clear)
    cmds = run(fsm, 2.55, 4.0, person(), speed=DRIVING)
    assert of(cmds, PlanPath) == [] and of(cmds, SendPath) == []
    assert len(of(run(fsm, 4.05, 4.1, person()), PlanPath)) == 1


# ---- 사용자 12-10 결정 뒤 더한 경우 ----
def test_the_detour_is_driven_by_the_detour_controller_whose_collision_check_stays_on():
    fsm = make(wait_s=1.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    assert send.controller == "FollowPathGoal" and send.final_goal is False
    other = make(wait_s=1.0, detour_controller="FollowPathMPPI")
    stopped_for(other)
    [ask] = of(run(other, 1.05, 2.0, person()), PlanPath)
    assert other.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)[0].controller == "FollowPathMPPI"


def test_each_hand_over_to_lidar_is_counted_in_the_log():
    fsm = make()
    stopped_for(fsm)
    run(fsm, 1.05, 1.6, [], obstacle=blocked)
    assert "PERSON_FALLBACK why=lidar_only count=1" in fsm.take_person_logs()
    fsm.see(2.0, [])
    stopped_for(fsm, t=3.0)
    run(fsm, 3.05, 3.6, [], obstacle=blocked)
    assert "PERSON_FALLBACK why=lidar_only count=2" in fsm.take_person_logs()


# ---- 사용자 12-10 저녁 결정: 비전이 끊기면 라이다 장애물을 사람으로 ----
def test_without_vision_a_lidar_obstacle_on_the_path_is_taken_for_a_person():
    fsm = make()
    go(fsm)
    cmds = fsm.tick(1.0, POSE, DRIVING, lidar_at())
    assert kinds(cmds) == ["CancelNav"] and fsm.state() == BLOCKED
    [line] = fsm.take_person_logs()
    assert line.startswith("PERSON_STOP kind=person along=0.3") and line.endswith(" by=lidar")
    x, y, kind = fsm.person_obstacle()
    assert kind == "person" and (x, y) == pytest.approx(PERSON_AT, abs=0.02)


def test_without_vision_the_lidar_object_is_waited_for_then_detoured():
    fsm = make(wait_s=3.0)
    seq = old_seq(go(fsm))
    fsm.tick(1.0, POSE, DRIVING, lidar_at())
    assert cancelled(fsm, seq, 1.01) == []
    assert of(run(fsm, 1.05, 3.95, ..., obstacle=lidar_at()), PlanPath) == []
    [ask] = of(run(fsm, 4.0, 4.0, ..., obstacle=lidar_at()), PlanPath)
    [send] = fsm.plan_result(ask.seq, DETOUR, 4.05, POSE, lidar_at())
    assert send.controller == "FollowPathGoal"
    assert logged(fsm, "PERSON_DETOUR")


def test_a_stale_vision_message_counts_as_vision_lost():
    fsm = make(stale_s=0.5)
    go(fsm)
    fsm.see(0.2, [])
    assert kinds(fsm.tick(1.0, POSE, DRIVING, lidar_at())) == ["CancelNav"]


def test_with_vision_alive_an_unclassified_lidar_obstacle_starts_nothing():
    fsm = make()
    go(fsm)
    assert run(fsm, 0.0, 1.0, [], speed=DRIVING, obstacle=lidar_at()) == []
    assert fsm.person_obstacle() is None and not fsm.take_person_logs()


def test_switched_off_a_lidar_obstacle_without_vision_starts_no_person_stop():
    fsm = PodeFsm(FsmParams(local_yield=False, heartbeat_timeout_s=0.0))
    fsm.tick(0.0, POSE, STILL, clear)
    go(fsm)
    assert fsm.tick(1.0, POSE, DRIVING, lidar_at()) == []
    assert fsm.person_obstacle() is None and not fsm.take_person_logs()


def test_a_nav_goal_leg_without_vision_watches_only_the_nav2_path():
    fsm = make()
    go(fsm, mode=MODE_NAV_GOAL)
    # Nav2 길이 없으면 곧은 줄 · 바라보는 쪽 줄은 라이다로 보지 않는다(진열대를 지난다)
    assert fsm.tick(1.0, POSE, DRIVING, lidar_at()) == []
    fsm.nav_plan(1.05, [(0.35, 1.60), (0.35, 2.65)])
    assert kinds(fsm.tick(1.1, POSE, DRIVING, lidar_at())) == ["CancelNavGoal"]


def test_a_cart_hold_waits_the_person_wait_once_vision_is_lost():
    fsm = make(wait_s=3.0, cart_settle_s=1.2)
    stopped_for(fsm, items=person(kind="cart"))
    assert of(run(fsm, 1.05, 3.95, ..., obstacle=lidar_at()), PlanPath) == []
    assert fsm.person_obstacle()[2] == "person"
    assert len(of(run(fsm, 4.0, 4.0, ..., obstacle=lidar_at()), PlanPath)) == 1


# ---- Codex 비전 끊김 검토 뒤 더한 경우 ----
def test_a_cart_that_becomes_a_person_while_planning_waits_the_person_wait():
    fsm = make(wait_s=3.0, cart_settle_s=1.2)
    stopped_for(fsm, items=person(kind="cart"))
    [ask] = of(run(fsm, 1.05, 2.2, person(kind="cart")), PlanPath)
    run(fsm, 2.25, 2.8, ..., obstacle=lidar_at())  # 2.7 뒤 비전 끊김: 사람으로 본다
    assert fsm.plan_result(ask.seq, DETOUR, 2.85, POSE, lidar_at()) == []
    assert of(run(fsm, 2.9, 3.95, ..., obstacle=lidar_at()), PlanPath) == []
    assert len(of(run(fsm, 4.0, 4.0, ..., obstacle=lidar_at()), PlanPath)) == 1


def test_a_long_lidar_obstacle_is_placed_at_the_end_of_the_search_not_its_middle():
    fsm = make()
    go(fsm)
    wall = lambda pts: any(abs(x - 0.35) < 0.1 and y >= 1.80 for x, y in pts)  # noqa: E731
    assert kinds(fsm.tick(1.0, POSE, DRIVING, wall)) == ["CancelNav"]
    x, y, _ = fsm.person_obstacle()
    assert y >= 1.60 + 0.65 + 0.30 - 0.05, y  # 찾은 끝(stop_m + rejoin_m)까지 막혔다


# ---- 사용자 12-11 결정 1: 기다리는 동안 폭 corridor_m, 멀어지는 사람은 우회 물음을 미룸, 로그에 폭 ----
CURVE = [(0.35, 1.60), (0.35, 1.80), (0.70, 1.80), (0.70, 2.65), (0.35, 2.65)]


def walk(fsm, t0, t1, at, dt=0.05):
    """t0~t1을 돌며 시각마다 at(t)에 사람을 둔다. (명령, [(시각, 로그 줄)])."""
    cmds, logs, t = [], [], t0
    while t <= t1 + 1e-9:
        fsm.see(t, person(*at(t)))
        cmds += fsm.tick(t, POSE, STILL, clear)
        logs += [(t, line) for line in fsm.take_person_logs()]
        t = round(t + dt, 6)
    return cmds, logs


def test_waiting_after_a_stop_on_the_widened_nav2_path_uses_the_narrow_corridor():
    fsm = make()
    [goal] = of(go(fsm, mode=MODE_NAV_GOAL), SendNavGoal)
    fsm.nav_plan(0.9, CURVE)
    fsm.see(1.0, person(0.35, 1.95))  # Nav2 길에서 0.15 m: 넓힌 폭 0.27 안, corridor_m 0.12 밖
    assert kinds(fsm.tick(1.0, POSE, DRIVING, clear)) == ["CancelNavGoal"]
    [stop] = fsm.take_person_logs()
    assert stop.endswith(" width=0.27"), stop
    assert fsm.nav_goal_result(goal.seq, "canceled", 1.05, POSE) == []
    cmds, logs = walk(fsm, 1.1, 1.5, lambda t: (0.35, 1.95))
    assert len(of(cmds, SendNavGoal)) == 1 and not of(cmds, PlanPath)
    assert logs == [(1.5, "PERSON_RESUME kind=person after=0.5s width=0.12")]
    # 결정 1만으로는: 다시 간 뒤 주행 판단은 아직 새 Nav2 길에 넓힌 폭을 쓰므로 곧바로 다시 선다(12-10 판 0의 모양)
    cmds, logs = walk(fsm, 1.55, 1.55, lambda t: (0.35, 1.95))
    assert kinds(cmds) == ["CancelNavGoal"]
    assert logs == [(1.55, "PERSON_STOP kind=person along=0.20 at=(0.35,1.95) width=0.27")]


def test_the_stop_line_names_the_narrow_width_off_a_nav2_path():
    fsm = make()
    go(fsm)
    fsm.see(1.0, person())
    fsm.tick(1.0, POSE, DRIVING, clear)
    [stop] = fsm.take_person_logs()
    assert stop == "PERSON_STOP kind=person along=0.40 at=(0.35,2.00) width=0.12"


def test_a_person_who_stays_still_is_asked_around_after_the_wait_without_deferring():
    fsm = make(wait_s=3.0)
    stopped_for(fsm)
    jitter = lambda t: (0.35 + 0.01 * (round(t / 0.05) % 2), 2.00)  # noqa: E731  1 cm 흔들림
    cmds, _ = walk(fsm, 1.05, 3.95, jitter)
    assert not of(cmds, PlanPath)
    cmds, logs = walk(fsm, 4.0, 4.0, jitter)
    assert len(of(cmds, PlanPath)) == 1
    assert [line.split()[0] for _, line in logs] == ["PERSON_PLAN"]


def test_a_person_moving_away_who_leaves_the_corridor_after_the_wait_is_not_detoured():
    fsm = make(wait_s=3.0)
    stopped_for(fsm)
    away = lambda t: (0.35 + max(0.0, 0.15 * (t - 3.3)), 2.00)  # noqa: E731  약 4.1 s에 0.12 밖
    cmds, logs = walk(fsm, 1.05, 5.5, away)
    assert not of(cmds, PlanPath), logs
    assert len(of(cmds, SendPath)) == 1
    assert [line.split()[0] for _, line in logs] == ["PERSON_STOP", "PERSON_DEFER", "PERSON_RESUME"]
    assert logs[1] == (4.0, "PERSON_DEFER kind=person why=leaving max=2.0s")


def test_a_person_moving_away_who_stops_inside_the_corridor_is_detoured_after_the_cap():
    fsm = make(wait_s=3.0, leave_defer_s=2.0)
    stopped_for(fsm)
    away = lambda t: (0.35 + min(0.09, max(0.0, 0.06 * (t - 2.0))), 2.00)  # noqa: E731  0.09에서 섬
    cmds, _ = walk(fsm, 1.05, 5.95, away)
    assert not of(cmds, PlanPath)
    cmds, _ = walk(fsm, 6.0, 6.0, away)
    assert len(of(cmds, PlanPath)) == 1


# ---- 12-11 Codex 검토 뒤 ----
def test_after_a_failed_detour_the_retry_is_not_deferred_again():
    fsm = make(wait_s=3.0, leave_defer_s=2.0)
    stopped_for(fsm)
    away = lambda t: (0.35 + min(0.09, max(0.0, 0.06 * (t - 2.0))), 2.00)  # noqa: E731
    [ask] = of(walk(fsm, 1.05, 6.0, away)[0], PlanPath)
    assert fsm.plan_result(ask.seq, [], 6.05, POSE, clear) == []  # 길 없음: 우회 실패
    cmds, _ = walk(fsm, 6.1, 7.0, away)
    assert not of(cmds, PlanPath)
    cmds, _ = walk(fsm, 7.05, 7.1, away)  # retry_s 1.0 뒤 다시 묻는다(상한 2.0 s를 또 더하지 않음)
    assert len(of(cmds, PlanPath)) == 1


def test_the_leaving_cap_counts_from_the_wait_end_even_when_the_first_ask_was_not_deferred():
    fsm = make(wait_s=3.0, leave_defer_s=2.0)
    stopped_for(fsm)
    aside = (0.44, 2.00)  # 2.0~3.5 s에 0.09 m까지 멀어지고 선다
    away = lambda t: (0.35 + min(0.09, max(0.0, 0.06 * (t - 2.0))), 2.00)  # noqa: E731
    walk(fsm, 1.05, 3.75, away)
    wall = lidar_at(*aside, r=0.12)
    fsm.see(3.8, [], lost=True)
    [ask] = of(run(fsm, 3.8, 4.0, ..., obstacle=wall), PlanPath)  # 비전 끊김: 미루지 않고 묻는다
    assert fsm.plan_result(ask.seq, [], 4.05, POSE, wall) == []
    cmds = run(fsm, 4.1, 6.0, [Seen("person", *aside)], obstacle=wall)
    [again] = of(cmds, PlanPath)  # 선 때 + wait_s + 상한 = 6.0 안에 다시 묻는다(7.05까지 늘지 않음)
    assert again.seq > ask.seq


def test_moving_away_is_not_measured_across_a_failed_detour():
    fsm = make(wait_s=1.0, leave_defer_s=5.0)
    stopped_for(fsm)
    [ask] = of(run(fsm, 1.05, 2.0, person()), PlanPath)  # 길 가운데(옆 0)에서 본 뒤 우회
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.05, POSE, clear)
    fsm.nav_result(send.seq, "aborted", 2.5, POSE, clear)
    beside = person(0.46, 2.00)  # 우회 뒤 다시 보니 옆 0.11 m에 서 있다: 멀어지는 것을 본 적은 없다
    cmds = run(fsm, 2.55, 3.6, beside)
    assert len(of(cmds, PlanPath)) == 1
    assert not logged(fsm, "PERSON_DEFER")


def test_a_cart_left_on_the_path_after_the_person_walked_off_is_not_deferred():
    fsm = make(wait_s=3.0)
    stopped_for(fsm)
    away = lambda t: (0.35 + min(0.09, max(0.0, 0.06 * (t - 2.0))), 2.00)  # noqa: E731
    walk(fsm, 1.05, 3.55, away)
    cart = person(kind="cart")
    assert of(run(fsm, 3.6, 3.95, cart), PlanPath) == []
    assert len(of(run(fsm, 4.0, 4.0, cart), PlanPath)) == 1


def test_a_cart_hold_on_a_widened_nav2_path_still_turns_into_a_person_wait():
    # 카트가 Nav2 길 위, 사람은 그 길에서 0.15 m(넓힌 폭 0.27 안): 전처럼 사람 기다림을 지킨다
    fsm = make(wait_s=3.0)
    [goal] = of(go(fsm, mode=MODE_NAV_GOAL), SendNavGoal)
    fsm.nav_plan(0.9, CURVE)
    cart, man = Seen("cart", 0.60, 1.82), Seen("person", 0.50, 1.95)
    fsm.see(1.0, [cart])
    assert kinds(fsm.tick(1.0, POSE, DRIVING, clear)) == ["CancelNavGoal"]
    assert fsm.nav_goal_result(goal.seq, "canceled", 1.05, POSE) == []
    assert of(run(fsm, 1.1, 3.95, [cart, man]), PlanPath) == []
    assert len(of(run(fsm, 4.0, 4.0, [cart, man]), PlanPath)) == 1


def test_a_cart_seen_moving_aside_is_not_deferred():
    fsm = make(cart_settle_s=1.2)
    stopped_for(fsm, items=person(kind="cart"))
    t, cmds = 1.05, []
    while t <= 2.2 + 1e-9:
        fsm.see(t, person(0.35 + min(0.09, 0.08 * (t - 1.0)), 2.00, kind="cart"))
        cmds += fsm.tick(t, POSE, STILL, clear)
        t = round(t + 0.05, 6)
    assert len(of(cmds, PlanPath)) == 1
    assert not logged(fsm, "PERSON_DEFER")


def test_vision_coming_back_beside_a_lidar_stop_is_not_taken_for_leaving():
    # 라이다로 선 자리는 길 위(옆 0), 돌아온 비전은 같은 사람을 길 옆 0.10 m로 본다: 움직임이 아니다
    fsm = make(wait_s=3.0)
    seq = old_seq(go(fsm))
    assert kinds(fsm.tick(1.0, POSE, DRIVING, lidar_at())) == ["CancelNav"]
    assert cancelled(fsm, seq, 1.01) == []
    [stop] = fsm.take_person_logs()
    assert stop.endswith(" by=lidar") and "width=" not in stop
    run(fsm, 1.05, 1.45, ..., obstacle=lidar_at())
    assert of(run(fsm, 1.5, 3.95, person(0.45, 2.00)), PlanPath) == []
    assert len(of(run(fsm, 4.0, 4.0, person(0.45, 2.00)), PlanPath)) == 1
    assert not logged(fsm, "PERSON_DEFER")


# ---- 사용자 12-11 22:00 결정: 서 있는 동안 다시 갈지는 선 때 자리 → 선 때 목표 곧은 줄에서 ----
BESIDE = (0.35, 1.95)  # CURVE(Nav2 길)에서 0.15 m: 넓힌 폭 0.27 안 · corridor_m 0.12 밖, 곧은 줄 위


def curve_stop(fsm, at=BESIDE):
    """nav_goal 다리에서 CURVE Nav2 길을 달리다 at의 사람 앞에서 선 상태(시각 1.0, 취소 답 1.05)."""
    [goal] = of(go(fsm, mode=MODE_NAV_GOAL), SendNavGoal)
    fsm.nav_plan(0.9, CURVE)
    fsm.see(1.0, person(*at))
    assert kinds(fsm.tick(1.0, POSE, DRIVING, clear)) == ["CancelNavGoal"]
    [stop] = fsm.take_person_logs()
    assert stop.endswith(" width=0.27"), stop
    assert fsm.nav_goal_result(goal.seq, "canceled", 1.05, POSE) == []


def fields(line):
    return dict(w.split("=", 1) for w in line.split()[1:] if "=" in w)


def test_the_new_person_switches_default_to_todays_behaviour():
    p = PersonParams()
    assert p.resume_straight is False and p.cut_lidar_resume is True


def test_resume_straight_keeps_standing_for_a_person_beside_a_bent_nav2_path():
    fsm = make(wait_s=3.0, resume_straight=True)
    curve_stop(fsm)
    cmds, logs = walk(fsm, 1.1, 3.95, lambda t: BESIDE)
    assert not of(cmds, SendNavGoal) and not of(cmds, PlanPath), logs
    assert not any(line.startswith("PERSON_RESUME") for _, line in logs)
    cmds, _ = walk(fsm, 4.0, 4.0, lambda t: BESIDE)
    assert len(of(cmds, PlanPath)) == 1  # wait_s 뒤 우회를 묻는다(다시 가다 서지 않음)


def test_resume_straight_goes_on_once_the_person_is_off_the_straight_line_and_names_it():
    fsm = make(resume_straight=True)
    curve_stop(fsm)
    aside = (0.50, 1.95)  # 곧은 줄(x 0.35)에서 0.15 m, CURVE에서도 0.15 m
    cmds, logs = walk(fsm, 1.1, 1.5, lambda t: aside)
    assert len(of(cmds, SendNavGoal)) == 1
    assert logs == [(1.5, "PERSON_RESUME kind=person after=0.5s width=0.12 line=straight")]


def test_resume_straight_does_not_change_a_fixed_route_leg():
    on, off = make(resume_straight=True), make()
    for fsm in (on, off):
        stopped_for(fsm)
    a, b = run(on, 1.05, 4.0, person()), run(off, 1.05, 4.0, person())
    assert kinds(a) == kinds(b) and len(of(a, PlanPath)) == 1


def test_without_resume_straight_a_lidar_check_on_the_bent_path_misses_the_person():
    # 12-11 20:08 v_cut 모양: 비전이 끊긴 뒤 라이다는 사람을 비켜 그린 Nav2 길만 보아 트였다고 한다
    fsm = make(wait_s=3.0)
    curve_stop(fsm)
    walk(fsm, 1.1, 1.3, lambda t: BESIDE)
    fsm.see(1.35, [], lost=True)
    body = lidar_at(*BESIDE, r=0.12)
    cmds = run(fsm, 1.4, 2.5, ..., obstacle=body)
    assert len(of(cmds, SendNavGoal)) == 1
    logs = fsm.take_person_logs()
    assert any(line.startswith("PERSON_RESUME") and line.endswith(" by=lidar") for line in logs)
    lidar = [fields(line) for line in logs if line.startswith("PERSON_LIDAR ")]
    assert lidar and lidar[0]["result"] == "clear" and lidar[0]["line"] == "path"
    assert float(lidar[0]["min_to_person"]) == pytest.approx(0.15, abs=0.01)
    assert lidar[0]["near_r"] == "0.15" and lidar[0]["near_blocked"] == "0"


def test_resume_straight_keeps_standing_when_lidar_sees_the_person_on_the_straight_line():
    fsm = make(wait_s=3.0, resume_straight=True)
    curve_stop(fsm)
    walk(fsm, 1.1, 1.3, lambda t: BESIDE)
    fsm.see(1.35, [], lost=True)
    body = lidar_at(*BESIDE, r=0.12)
    cmds = run(fsm, 1.4, 3.95, ..., obstacle=body)
    assert not of(cmds, SendNavGoal) and not of(cmds, PlanPath)
    logs = fsm.take_person_logs()
    assert not any(line.startswith("PERSON_RESUME") for line in logs)
    lidar = [fields(line) for line in logs if line.startswith("PERSON_LIDAR ")]
    assert lidar[0]["result"] == "blocked" and lidar[0]["line"] == "straight"
    assert int(lidar[0]["near"]) > 0 and int(lidar[0]["near_blocked"]) > 0
    assert lidar[0]["reach"] == "0.65" and lidar[0]["width"] == "cell"
    assert len(of(run(fsm, 4.0, 4.0, ..., obstacle=body), PlanPath)) == 1


def test_the_lidar_evidence_line_is_written_at_most_every_half_second():
    fsm = make(wait_s=10.0)
    stopped_for(fsm)
    fsm.see(1.05, [], lost=True)
    t, times = 1.1, []
    while t <= 3.0 + 1e-9:
        fsm.tick(t, POSE, STILL, lidar_at())
        times += [t for line in fsm.take_person_logs() if line.startswith("PERSON_LIDAR ")]
        t = round(t + 0.05, 6)
    assert len(times) >= 3
    assert all(b - a >= 0.5 - 1e-9 for a, b in zip(times, times[1:], strict=False))


def test_cut_lidar_resume_false_keeps_standing_for_a_person_after_a_vision_cut():
    fsm = make(wait_s=3.0, cut_lidar_resume=False)
    stopped_for(fsm)
    run(fsm, 1.05, 1.3, person())
    fsm.see(1.35, [], lost=True)
    cmds = run(fsm, 1.4, 3.95, ..., obstacle=clear)
    assert not of(cmds, SendPath) and not of(cmds, PlanPath)
    logs = fsm.take_person_logs()
    assert not any(line.startswith("PERSON_RESUME") for line in logs)
    lidar = [line for line in logs if line.startswith("PERSON_LIDAR ")]
    assert lidar and all(fields(line)["result"] == "clear" and line.endswith(" held=person")
                         for line in lidar)
    assert len(of(run(fsm, 4.0, 4.0, ..., obstacle=clear), PlanPath)) == 1


def test_by_default_a_vision_cut_while_standing_still_resumes_on_a_clear_lidar():
    fsm = make(wait_s=3.0)
    stopped_for(fsm)
    run(fsm, 1.05, 1.3, person())
    fsm.see(1.35, [], lost=True)
    cmds = run(fsm, 1.4, 2.0, ..., obstacle=clear)
    assert len(of(cmds, SendPath)) == 1
    assert any(line.startswith("PERSON_RESUME") and line.endswith(" by=lidar")
               for line in fsm.take_person_logs())


def test_cut_lidar_resume_false_still_resumes_a_stop_vision_never_saw():
    fsm = make(wait_s=3.0, cut_lidar_resume=False)
    seq = old_seq(go(fsm))
    assert kinds(fsm.tick(1.0, POSE, DRIVING, lidar_at())) == ["CancelNav"]
    assert cancelled(fsm, seq, 1.01) == []
    run(fsm, 1.05, 1.3, ..., obstacle=lidar_at())
    cmds = run(fsm, 1.35, 2.0, ..., obstacle=clear)
    assert len(of(cmds, SendPath)) == 1


# ---- Codex 검토(12-11): 우회 중 처음 본 사람, 두 줄 라이다 검사, 비전 자리 기록 ----
ON_DETOUR = (0.50, 1.84)  # DETOUR 첫 선분 위, 원래 길(x 0.35)에서 0.15 m


def test_cut_lidar_resume_false_holds_a_person_first_seen_during_a_detour():
    fsm = make(wait_s=3.0, cart_settle_s=1.2, cut_lidar_resume=False)
    cart = person(kind="cart")
    stopped_for(fsm, items=cart)
    [ask] = of(run(fsm, 1.05, 2.2, cart), PlanPath)
    [send] = fsm.plan_result(ask.seq, DETOUR, 2.25, POSE, clear)
    fsm.see(2.3, person(*ON_DETOUR))
    assert kinds(fsm.tick(2.3, POSE, STILL, clear)) == ["CancelNav"]
    fsm.nav_result(send.seq, "canceled", 2.32, POSE, clear)
    fsm.see(2.35, [], lost=True)
    cmds = run(fsm, 2.35, 3.25, ..., obstacle=clear)
    logs = fsm.take_person_logs()
    assert not of(cmds, SendPath), logs
    assert not any(line.startswith("PERSON_RESUME") for line in logs)
    assert len(of(cmds + run(fsm, 3.3, 5.3, ..., obstacle=clear), PlanPath)) == 1


def test_resume_straight_with_vision_still_hands_a_blocked_nav2_path_to_lidar():
    # 사람은 비켰고(비전), 곧은 줄은 트였지만 코스트맵이 Nav2 길(CURVE 동쪽 줄)을 막는다: 오늘처럼 라이다 흐름
    shelf = lidar_at(0.60, 1.80, r=0.05)
    for on in (False, True):
        fsm = make(resume_straight=on)
        curve_stop(fsm)
        walk(fsm, 1.1, 1.1, lambda t: BESIDE)
        cmds = run(fsm, 1.15, 1.8, person(0.50, 2.20), obstacle=shelf)
        logs = fsm.take_person_logs()
        assert any(line.startswith("PERSON_FALLBACK why=lidar_only") for line in logs), (on, logs)
        assert not any(line.startswith("PERSON_RESUME") for line in logs)


def test_resume_straight_after_a_cut_also_stays_for_a_blocked_nav2_path():
    fsm = make(wait_s=10.0, resume_straight=True)
    curve_stop(fsm)
    walk(fsm, 1.1, 1.3, lambda t: BESIDE)
    fsm.see(1.35, [], lost=True)
    shelf = lidar_at(0.60, 1.80, r=0.05)
    cmds = run(fsm, 1.4, 3.0, ..., obstacle=shelf)
    assert not of(cmds, SendNavGoal)
    lidar = [fields(line) for line in fsm.take_person_logs() if line.startswith("PERSON_LIDAR ")]
    assert lidar and all(f["result"] == "blocked" and f["blocked_on"] == "path" for f in lidar)


def test_the_lidar_evidence_keeps_the_last_vision_position():
    fsm = make(wait_s=10.0)
    stopped_for(fsm, items=person(0.35, 1.95))
    run(fsm, 1.05, 1.3, person(0.35, 1.95))
    fsm.see(1.35, [], lost=True)
    run(fsm, 1.4, 2.6, ..., obstacle=lidar_at(0.35, 2.05, r=0.06))
    lidar = [fields(line) for line in fsm.take_person_logs() if line.startswith("PERSON_LIDAR ")]
    assert len(lidar) >= 2
    assert all(f["person"] == "(0.35,1.95)" for f in lidar), lidar
    assert lidar[-1]["estimate"] != "(0.35,1.95)"  # 코스트맵 추정은 따로 남긴다


def test_the_lidar_evidence_uses_the_person_seen_when_a_cart_hold_turned_into_a_person_wait():
    # 카트로 선 뒤 넓힌 폭 안에서 사람을 보아 사람 기다림으로 올렸으면, 비전이 끊긴 뒤 PERSON_LIDAR의 person은
    # 그 사람 자리다(카트 자리가 아님, Codex 12-11 22:16)
    fsm = make(wait_s=10.0)
    [goal] = of(go(fsm, mode=MODE_NAV_GOAL), SendNavGoal)
    fsm.nav_plan(0.9, CURVE)
    cart, man = Seen("cart", 0.60, 1.82), Seen("person", 0.50, 1.95)
    fsm.see(1.0, [cart])
    assert kinds(fsm.tick(1.0, POSE, DRIVING, clear)) == ["CancelNavGoal"]
    assert fsm.nav_goal_result(goal.seq, "canceled", 1.05, POSE) == []
    run(fsm, 1.1, 1.5, [cart, man])
    fsm.see(1.55, [], lost=True)
    run(fsm, 1.6, 2.8, ..., obstacle=lidar_at(0.60, 1.82, r=0.06))
    lidar = [fields(line) for line in fsm.take_person_logs() if line.startswith("PERSON_LIDAR ")]
    assert lidar and all(f["person"] == "(0.50,1.95)" for f in lidar), lidar
