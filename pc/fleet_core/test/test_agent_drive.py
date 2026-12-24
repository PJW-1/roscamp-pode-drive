"""에이전트가 직접 짜는 움직임(drive): 글 풀기 · 지나는 자리 · 관제 검사 · 단계별 실행(사용자 지시 12-23)."""
import json
import math
from dataclasses import replace

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import drive
from fleet_core.agent_recovery.memory import action_of, method_of
from fleet_core.agent_recovery.prompts import SYSTEM_PROMPT
from fleet_core.agent_recovery.view import FrozenGateway, can_turn, inside_held, refusal, snapshot
from fleet_core.common.commands import CancelCmd, MoveCmd, RetreatCmd
from fleet_core.common.params import load_params
from fleet_core.common.validate import RUN_MODES
from fleet_core.traffic.zone.agent_watch import GO_ON_S, GO_ON_WAIT_S, Episode
from test_agent_local_map import BOX_R, FRONT_M, box_behind, disc, frame
from test_agent_watch import ROBOT_R, give, on, start

WIDE = (1.0, 0.24, 0.0)  # 넓은 구역(HALL)에서 +x를 봄


def box_ahead(pose, gap, r=BOX_R):
    d = FRONT_M + gap + r
    return disc(pose[0] + d * math.cos(pose[2]), pose[1] + d * math.sin(pose[2]), r)


def hall(*boxes, pose=WIDE, **kw):
    return frame(pose, ("HALL",), boxes, **kw)


# ---- 글 ----
@pytest.mark.parametrize("text, clean", [
    ("back 0.08", "back 0.08"), ("Back 0.10 m LEFT 30 deg", "back 0.10 left 30"),
    ("back .08 left 25;back 0.08 right 25;", "back 0.08 left 25; back 0.08 right 25"),
    ("back 0.06; turn left 90; forward 0.25", "back 0.06; turn left 90; forward 0.25"),
    ("forward 0.2 right 2", "forward 0.20"),  # 5도보다 작은 휨은 곧게
])
def test_steps_are_read_and_written_back(text, clean):
    legs = drive.parse(text)
    assert drive.write(legs) == clean and drive.write(drive.parse(clean)) == clean


@pytest.mark.parametrize("text, why", [
    ("", "steps"), ("slide left 0.1", "cannot read"), ("back 0.30", "0.15"), ("back 0.01", "0.03"),
    ("forward 0.60", "0.45"), ("back 0.08 left 60", "at most 30"), ("turn left 15; forward 0.2", "bend"),
    ("forward 0.05", "0.1"),  # 로봇은 5 cm 안이면 다 온 것으로 본다
    ("back 0.07 left 26.7", "at most 26"),  # 27도로 적히면 한계를 넘는다
    ("turn left 90", "forward step"), ("turn left 90; back 0.08", "bend while backing"),
    ("forward 0.45; forward 0.45", "0.8"), ("back 0.03; back 0.03; back 0.03; back 0.03; back 0.03", "1 to 4"),
    ("turn left 90; turn left 90; forward 0.2", "two turns"), ("back nan", "cannot read"),
])
def test_what_the_robot_cannot_do_comes_back_with_the_reason(text, why):
    result = FrozenGateway(hall()).drive("pode1", text)
    assert result.status == C.REJECTED and why in result.detail


def test_what_is_accepted_can_always_be_checked_again():
    """받은 글은 고쳐 적혀 다시 검사된다(움직이기 직전, 기억에서 꺼낼 때). 그때 못 푸는 글이 되면 안 된다."""
    f = hall()
    for way, m in (("back", 0.05), ("back", 0.07), ("back", 0.1), ("forward", 0.13), ("forward", 0.25)):
        for tenth in range(40, 1000, 7):
            gate = FrozenGateway(f)
            if gate.drive("pode1", f"{way} {m} left {tenth / 10}").ok:
                assert refusal(f, gate.chosen) == "", gate.chosen
    assert refusal(f, C.Action(C.DRIVE, {"steps": "back 0.07 left 27"}))  # 옛 기억의 어긋난 글도 예외가 아니라 거절


# ---- 지나는 자리 ----
def test_a_bend_forward_also_covers_the_turn_the_robot_starts_with():
    """로봇의 AGENT 전진(FollowPathGuarded)은 0.15 rad만 어긋나도 제자리에서 앞보기 점(10 cm)을 보고 떠난다."""
    leg, = drive.parse("forward 0.20 left 60")
    start = [q[2] for q in drive.shape(leg) if math.hypot(*q[:2]) < 1e-9]
    assert max(start) == pytest.approx(math.radians(60) * 0.05 / 0.20)
    assert max(q[2] for q in drive.shape(leg)) == pytest.approx(math.radians(60))
    assert drive.shape(leg)[-1] == drive.road(leg)[-1]
    back, = drive.parse("back 0.10 left 30")
    assert drive.shape(back) == drive.road(back)  # 후진은 돌지 않고 떠난다


def test_the_watch_still_sees_the_first_turn_of_a_bend_forward():
    """떠나는 자세가 차례의 맨 앞이어야, 가는 동안의 감시(지금 자세부터 뒤로)가 첫 회전을 빼먹지 않는다."""
    leg, = drive.parse("forward 0.20 left 60")
    shape = drive.shape(leg)
    assert shape[0] == (0.0, 0.0, 0.0) and max(q[2] for q in shape[1:5]) == pytest.approx(math.radians(15))


def test_a_turn_may_not_be_finished_when_the_robot_starts_forward():
    """제어기는 0.15 rad 안으로 들어오면 앞으로 가면서 마저 돈다."""
    for side, sign in (("left", 1), ("right", -1)):
        leg, = drive.parse(f"turn {side} 90; forward 0.25")
        lag = [math.degrees(math.pi / 2 - sign * q[2]) for q in drive.shape(leg) if 0.005 < math.hypot(*q[:2]) < 0.015]
        assert 7.0 < max(lag) < 8.6 and min(lag) == pytest.approx(0.0, abs=1e-9)
        assert drive.shape(leg)[-1] == drive.road(leg)[-1]


def test_a_half_turn_is_checked_on_both_sides():
    """거의 반대쪽이면 로봇이 어느 쪽으로 돌지 모른다."""
    leg, = drive.parse("turn left 180; forward 0.2")
    turned = [q[2] for q in drive.shape(leg) if math.hypot(*q[:2]) < 1e-9]
    assert min(turned) < -math.radians(170) and max(turned) > math.radians(170)
    leg, = drive.parse("turn left 90; forward 0.2")
    assert min(q[2] for q in drive.shape(leg)) == 0.0


def test_left_means_the_nose_so_the_tail_goes_right_when_backing():
    leg, = drive.parse("back 0.10 left 30")
    x, y, yaw = drive.road(leg)[-1]
    assert x < -0.09 and y < -0.02 and yaw == pytest.approx(math.radians(30))
    leg, = drive.parse("forward 0.10 left 30")
    assert drive.road(leg)[-1][1] > 0.02


def test_two_opposite_bends_shift_the_track_and_keep_the_heading():
    at = WIDE
    for leg in drive.parse("back 0.08 left 25; back 0.08 right 25"):
        at = drive.place(at, drive.road(leg)[-1])
    assert at[2] == pytest.approx(0.0, abs=1e-9) and at[1] < WIDE[1] - 0.03 and at[0] < WIDE[0] - 0.14


# ---- 관제 검사 ----
def test_a_bend_backward_passes_where_straight_back_does_not():
    """뒤 오른쪽에 상자가 걸친 자리: 곧은 후진은 닿고, 꼬리를 왼쪽으로 빼는 휘는 후진은 된다."""
    corner = disc(WIDE[0] - 0.076 - 0.06 - 0.03, WIDE[1] - 0.09, 0.03)
    f = hall(box_ahead(WIDE, 0.005), corner)
    assert FrozenGateway(f).drive("pode1", "back 0.12").status == C.REJECTED
    assert FrozenGateway(f).drive("pode1", "back 0.12 right 40").ok
    assert FrozenGateway(f).drive("pode1", "back 0.12 left 40").status == C.REJECTED


def test_the_answer_names_the_step_that_does_not_fit():
    f = hall(box_ahead(WIDE, 0.005))
    result = FrozenGateway(f).drive("pode1", "back 0.03; turn left 90; forward 0.25")
    assert result.status == C.REJECTED and "'turn left 90; forward 0.25'" in result.detail
    assert FrozenGateway(f).drive("pode1", "back 0.07; turn left 90; forward 0.25").ok


def test_without_a_map_nothing_is_driven():
    f = hall(known=False)
    assert FrozenGateway(f).drive("pode1", "back 0.05").status == C.REJECTED and snapshot(f)["moves"] == []


def test_the_held_zone_and_the_walls_bound_every_step():
    low = hall(pose=(1.0, 0.12, 0.0), with_site=True)
    assert FrozenGateway(low).drive("pode1", "back 0.15 left 50; back 0.15 left 50").status == C.REJECTED
    aisle = frame((1.0, 0.89, 0.0), ("EXPRESS",), with_site=True)
    out = FrozenGateway(aisle).drive("pode1", "turn right 90; forward 0.45")
    assert out.status == C.REJECTED


def test_every_suggested_move_is_accepted_and_ends_where_it_says():
    f = hall(box_ahead(WIDE, 0.005), with_site=True)
    snap = snapshot(f)
    assert snap["turn_in_place"]["now"] is False and 0.04 <= snap["turn_in_place"]["back_up_m"] <= 0.08
    kinds = [m["steps"] for m in snap["moves"]]
    assert any(" left" in k and k.startswith("back") for k in kinds) and any("turn" in k for k in kinds)
    for move in snap["moves"]:
        gate = FrozenGateway(f)
        assert gate.drive("pode1", move["steps"]).ok, move
        assert drive.check(f, drive.parse(gate.chosen.args["steps"]), inside_held) == ""
    json.dumps(snap["moves"])
    turned = next(m for m in snap["moves"] if "turn" in m["steps"])
    assert can_turn(drive.standing(f, (turned["end"]["x"], turned["end"]["y"], 0.0))) == turned["can_turn_after"]


def test_ways_forward_are_among_the_ready_examples_when_the_front_is_free():
    ahead = [m for m in snapshot(hall(with_site=True))["moves"] if m["steps"].startswith("forward")]
    assert len(ahead) == 3 and [("left" in m["steps"], "right" in m["steps"]) for m in ahead] == [(False, False), (True, False), (False, True)]
    boxed = snapshot(hall(box_ahead(WIDE, 0.005), with_site=True))["moves"]
    assert boxed and not [m for m in boxed if m["steps"].startswith("forward")]


def test_an_example_that_ends_forward_must_have_room_to_turn_5_cm_short_too():
    """로봇은 5 cm 안이면 다 온 것으로 보고 선다: 끝에서만 돌 수 있는 보기를 돌 수 있다고 적지 않는다."""
    f = hall(with_site=True)
    moves = drive.suggest(f, inside_held, lambda g: g.pose[0] >= f.pose[0] + 0.24)
    assert not any(m["can_turn_after"] for m in moves if m["steps"].startswith("forward 0.25"))
    assert not any(m["can_turn_after"] for m in drive.suggest(f, inside_held, lambda g: g.pose[0] < f.pose[0]) if m["steps"].startswith("forward"))


def test_the_prompt_says_what_the_code_allows():
    for part in ('"back 0.10 left 30"', '"back 0.08 left 25; back 0.08 right 25"', '"back 0.06; turn left 90; forward 0.25"',
                 '"forward 0.20 right 40"'):
        assert part in SYSTEM_PROMPT and drive.parse(part.strip('"'))
    assert math.degrees(0.01 / drive.BEND_R_M) == pytest.approx(3.8, abs=0.05)


def test_a_driven_method_is_remembered_as_it_is():
    action = C.Action(C.DRIVE, {"steps": "back 0.08 left 25; back 0.08 right 25"})
    assert action_of(method_of(action, WIDE), (0.3, 0.9, 2.0), {}) == action


# ---- 관제 안에서: 단계마다 goal 하나 ----
def driving(steps, box=True, **kw):
    """pode1을 넓은 구역의 상자 바로 앞에 세우고 drive를 시작한다."""
    world, _ = start(on(**kw))
    give(world, [(C.WAIT, {"seconds": 2.0})] * 3)
    traffic = world.traffic
    if box:
        world.obstacles.append((WIDE[0] + FRONT_M + 0.005 + BOX_R, WIDE[1], BOX_R + ROBOT_R))
    traffic.grants.held_by = lambda name: ("HALL",)
    stand(world, WIDE)
    m = traffic._robots["pode1"]
    ep = Episode("pode1", C.STILL, "", world.now, (m.x, m.y, m.yaw), 0)
    traffic._agent_book().eps["pode1"] = ep
    ep.gate = FrozenGateway(traffic._agent_frame(m, ep, world.now))
    assert ep.gate.drive("pode1", steps).ok
    traffic._agent_apply(m, ep, ep.gate.chosen, C.FROM_FAKE, world.now)
    return world, traffic, m, ep


def stand(world, pose):
    bot = world.bots["pode1"]
    bot.x, bot.y, bot.yaw = pose
    bot.cmd = bot.run = None
    world.report()
    world.feed_local()


def sent(traffic, kind):
    return [c for c in traffic._out if isinstance(c, kind) and getattr(c, "target_id", "AGENT") == "AGENT"]


def finish_leg(world, traffic, ep):
    end = ep.road[-1]
    stand(world, end)
    assert traffic._agent_result("pode1", ep.goal_id, True, "")
    return end


def test_back_turn_and_go_are_two_goals_of_one_try():
    world, traffic, m, ep = driving("back 0.07; turn left 90; forward 0.25")
    back, = sent(traffic, RetreatCmd)
    assert (back.path, back.distance_m) == ((), 0.07) and not sent(traffic, MoveCmd)
    at = finish_leg(world, traffic, ep)
    traffic._agent_acting(m, ep, world.now + GO_ON_S / 2)
    assert not sent(traffic, MoveCmd) and ep.phase == "acting"  # 새 자세를 기다린다
    traffic._agent_acting(m, ep, world.now + GO_ON_S)
    move, = sent(traffic, MoveCmd)
    assert (move.x, move.y) == pytest.approx((at[0], at[1] + 0.25)) and move.mode == "follow_path"
    assert [p[2] for p in move.path] == pytest.approx([math.pi / 2] * 2)
    finish_leg(world, traffic, ep)
    assert ep.phase == "verifying" and ep.tries == 0


def test_a_bend_backward_is_a_retreat_along_a_path():
    world, traffic, m, ep = driving("back 0.12 left 40")
    back, = sent(traffic, RetreatCmd)
    assert back.distance_m == 0.12 and len(back.path) > 4 and back.path[0][:2] == pytest.approx(WIDE[:2])
    x, y, yaw = back.path[-1]
    assert x < WIDE[0] - 0.1 and y < WIDE[1] - 0.03 and yaw == pytest.approx(math.radians(40))
    finish_leg(world, traffic, ep)
    assert ep.phase == "verifying"


# ---- agent_touch: 에이전트의 후진만 로봇의 다른 검사로 보낸다(기본 끔) ----
def test_with_agent_touch_the_agents_backs_ask_for_the_robots_own_check():
    world, traffic, m, ep = driving("back 0.07; back 0.12 left 40", agent_touch=True)
    straight, = [c for c in traffic._out if isinstance(c, MoveCmd)]
    assert straight.target_id == "AGENT_BACK" and straight.mode == "follow_path" and len(straight.path) == 2
    assert straight.path[0] == pytest.approx(WIDE)
    assert (straight.x, straight.y, straight.yaw) == straight.path[-1] == pytest.approx((WIDE[0] - 0.07, *WIDE[1:]))
    finish_leg(world, traffic, ep)
    traffic._agent_acting(m, ep, world.now + GO_ON_S)
    curved = [c for c in traffic._out if isinstance(c, MoveCmd)][-1]
    assert curved.target_id == "AGENT_BACK" and len(curved.path) > 4 and curved.path[-1][2] == pytest.approx(math.radians(40))
    assert not [c for c in traffic._out if isinstance(c, RetreatCmd)]
    finish_leg(world, traffic, ep)
    assert ep.phase == "verifying" and ep.tries == 0


def test_a_back_the_robot_refuses_is_a_failed_try():
    world, traffic, m, ep = driving("back 0.07; back 0.12 left 40", agent_touch=True)
    assert traffic._agent_result("pode1", ep.goal_id, False, "OBSTACLE_BEHIND")
    assert ep.tries == 1 and "OBSTACLE_BEHIND" in str(ep.tried[-1])


@pytest.mark.parametrize("more", [{"agent_recovery": False}, {"agent_by_rule": True},
                                  {"agent_rl_only": True, "agent_rl_policy": "store_arena_escape_E1"}])
def test_agent_touch_is_only_for_the_agents_own_moves(more):
    with pytest.raises(ValueError, match="agent_touch"):
        replace(load_params(), **{"agent_recovery": True, "agent_touch": True, **more})
    assert load_params().agent_touch is False


def old_map(traffic, at):
    book = traffic._agent_book()
    was = book.local["pode1"]
    book.local["pode1"] = replace(was, lmap=replace(was.lmap, at=at))
    return was


def test_the_next_step_waits_for_a_map_made_after_the_last_one():
    world, traffic, m, ep = driving("back 0.07; turn left 90; forward 0.25")
    finish_leg(world, traffic, ep)
    old_map(traffic, world.now - 0.1)  # 앞 단계가 끝나기 전에 만든 지도
    traffic._agent_acting(m, ep, world.now + GO_ON_S)
    assert not sent(traffic, MoveCmd) and ep.phase == "acting"
    old_map(traffic, world.now + GO_ON_S)
    traffic._agent_acting(m, ep, world.now + GO_ON_S + 0.1)
    assert len(sent(traffic, MoveCmd)) == 1


@pytest.mark.parametrize("mapped", [True, False])
def test_a_pause_between_two_steps_checks_the_pose_before_letting_go(mapped):
    """움직인 뒤의 자세를 보고 놓는다. 못 보면 룰 복구가 원래 길을 보내지 않게 세운다."""
    world, traffic, m, ep = driving("back 0.07; turn left 90; forward 0.25")
    finish_leg(world, traffic, ep)
    m.manual_hold = True
    old_map(traffic, world.now - 0.1)
    traffic._agent_tick(world.now + 0.1)
    assert traffic._agent_holds(m) and ep.phase == "placing"
    if mapped:
        old_map(traffic, world.now + 0.2)
    traffic._agent_tick(world.now + 0.3)
    traffic._agent_tick(world.now + 4.0)
    assert not traffic._agent_holds(m) and not sent(traffic, MoveCmd)
    assert bool(m.health.fault) is not mapped


def test_no_new_map_ends_the_try():
    world, traffic, m, ep = driving("back 0.07; turn left 90; forward 0.25")
    finish_leg(world, traffic, ep)
    old_map(traffic, world.now - 0.1)
    traffic._agent_acting(m, ep, world.now + GO_ON_WAIT_S)
    assert not sent(traffic, MoveCmd) and ep.tries == 1 and "no new map" in ep.tried[0]["result"]


def test_a_box_that_came_meanwhile_stops_the_next_step():
    world, traffic, m, ep = driving("back 0.07; turn left 90; forward 0.25")
    world.obstacles.append((WIDE[0] - 0.07, WIDE[1] + 0.25, BOX_R + ROBOT_R))
    finish_leg(world, traffic, ep)
    traffic._agent_acting(m, ep, world.now + GO_ON_S)
    assert not sent(traffic, MoveCmd) and ep.tries == 1 and "stopped before" in ep.tried[0]["result"]


@pytest.mark.parametrize("touch", [False, True])
def test_a_box_put_behind_on_the_way_stops_a_bend_backward(touch):
    world, traffic, m, ep = driving("back 0.15 left 40", agent_touch=touch)
    half = ep.road[len(ep.road) // 2]
    stand(world, half)
    traffic._agent_acting(m, ep, world.now)
    assert ep.tries == 0 and not [c for c in traffic._out if isinstance(c, CancelCmd)]  # 비어 있으면 그대로 간다
    box = box_behind(half, 0.02)
    world.obstacles.append((float(box[:, 0].mean()), float(box[:, 1].mean()), BOX_R + ROBOT_R))
    stand(world, half)
    traffic._agent_acting(m, ep, world.now)
    assert ep.tries == 1 and "stopped on the way" in ep.tried[0]["result"]
    assert [c for c in traffic._out if isinstance(c, CancelCmd)]


def map_with(local, points):
    """같은 지도에 map 좌표 점의 칸을 더한다."""
    lmap, (tx, ty, th) = local.lmap, local.tf
    c, s = math.cos(th), math.sin(th)
    odom = [((x - tx) * c + (y - ty) * s, -(x - tx) * s + (y - ty) * c) for x, y in points]
    cells = {int((y - lmap.oy) / lmap.res) * lmap.width + int((x - lmap.ox) / lmap.res) for x, y in odom}
    return replace(local, lmap=replace(lmap, cells=frozenset(lmap.cells | cells)))


@pytest.mark.parametrize("touch", [False, True])
def test_something_that_comes_into_a_turn_stops_it(touch):
    """지금 각도와 다 돈 각도에서는 비어 있고 그 사이에서만 닿는 자리."""
    world, traffic, m, ep = driving("turn left 90; forward 0.25", box=False, agent_touch=touch)
    traffic._agent_acting(m, ep, world.now)
    assert ep.tries == 0
    r, a = 0.093, math.radians(180 - 36.4 + 45)  # 뒤 왼쪽 모서리가 45도 돌았을 때의 자리
    near = [(WIDE[0] + r * math.cos(a), WIDE[1] + r * math.sin(a))]
    book = traffic._agent_book()
    book.local["pode1"] = map_with(book.local["pode1"], near)
    view = traffic._agent_near(m, world.now)
    turned = [(0.0, 0.0, math.radians(d)) for d in range(0, 91, 3)]
    assert view.sweep([turned[0]], 0.01) == "" and view.sweep([turned[0], turned[-1]], 0.01) == ""
    assert view.sweep(turned, 0.01)
    traffic._agent_acting(m, ep, world.now)
    assert ep.tries == 1 and "stopped on the way" in ep.tried[0]["result"]


# ---- 관제가 새 goal을 내지 않는 동안에는 에이전트도 내지 않는다 ----
def stop(traffic, m):
    traffic.on_run_mode(RUN_MODES[2])


def pause(traffic, m):
    traffic.on_run_mode(RUN_MODES[1])


def manual_hold(traffic, m):
    traffic.set_manual_hold("pode1", True)


def mode_wait(traffic, m):
    traffic.set_mode_wait("pode1", True)


BARS = [stop, pause, manual_hold, mode_wait]


def plan_back(traffic):
    traffic._agent_book().runner._get().plan[:] = [(C.BACK_UP, {"distance_m": 0.05})] * 3


def goals(traffic):
    return [c for c in traffic._out if isinstance(c, (MoveCmd, RetreatCmd))]


@pytest.mark.parametrize("bar", BARS)
def test_no_next_step_while_the_fleet_sends_nothing(bar):
    world, traffic, m, ep = driving("back 0.07; turn left 90; forward 0.25")
    finish_leg(world, traffic, ep)
    before = len(goals(traffic))
    bar(traffic, m)
    for k in range(60):
        traffic._agent_tick(world.now + GO_ON_S + 0.1 * k)
    assert len(goals(traffic)) == before and "pode1" not in traffic._agent_book().eps


@pytest.mark.parametrize("bar", BARS)
def test_an_answer_that_comes_while_the_fleet_sends_nothing_is_not_followed(bar):
    world, traffic, m, ep = driving("back 0.07")
    plan_back(traffic)
    traffic._agent_result("pode1", ep.goal_id, False, "NAV_ABORTED")  # 다시 묻고, 0.5초 뒤 답이 온다
    before = len(goals(traffic))
    bar(traffic, m)
    for k in range(60):
        traffic._agent_tick(world.now + 0.1 * k)
    assert len(goals(traffic)) == before and "pode1" not in traffic._agent_book().eps


def test_stop_ends_a_running_step_and_nothing_follows():
    world, traffic, m, ep = driving("back 0.07")
    plan_back(traffic)
    stop(traffic, m)
    before = len(goals(traffic))
    assert [c for c in traffic._out if isinstance(c, CancelCmd)]
    traffic._agent_result("pode1", ep.goal_id, False, "CANCELED")
    for k in range(300):
        traffic._agent_tick(world.now + 0.1 * k)
    assert len(goals(traffic)) == before and "pode1" not in traffic._agent_book().eps
