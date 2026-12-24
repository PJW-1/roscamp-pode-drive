"""RL 탈출 도구(rl_escape): 언제 쓰나 · 따라갈 길 · 몇 초만 맡기고 되찾기(사용자 지시 12-23). 정책 자체는 시험하지 않는다."""
import math
from dataclasses import replace
from itertools import pairwise

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import escape
from fleet_core.agent_recovery.local_map import SteadyView
from fleet_core.agent_recovery.view import ESCAPE_FACTS, FrozenGateway, Other, refusal, snapshot
from fleet_core.common.commands import CancelCmd, MoveCmd
from fleet_core.fleet_map.keepout import in_keepout
from fleet_core.traffic.zone.agent_watch import Episode
from test_agent_drive import WIDE, box_ahead, hall, stand
from test_agent_local_map import BOX_R, FRONT_M
from test_agent_watch import ROBOT_R, give, on, person, start, tracks

POLICY = "store_arena_escape_E1"
AHEAD = ((1.63, 0.24),)


SHIPPED_KINDS = escape.KINDS


@pytest.fixture(autouse=True)
def _every_kind(monkeypatch):
    """길 · 검사 · 실행의 시험은 막힘 종류와 상관없다. 상자 앞 장면을 그대로 쓰려고 세 종류를 모두 연다."""
    monkeypatch.setattr(escape, "KINDS", ("shelf", "box", "keepout"))


def tight(gap=0.015, **kw):
    """앞에 상자를 두고 끼어 선 로봇. 목표는 상자 너머에 있다."""
    base = dict(rl_policy=POLICY, sees_people=True, ahead=AHEAD)
    base.update(kw)
    return replace(hall(box_ahead(WIDE, gap), with_site=True), **base)


def asked(f):
    return FrozenGateway(f).rl_escape("pode1")


# ---- 언제 쓰나 ----
def test_off_by_default_and_the_snapshot_does_not_change():
    f = tight(rl_policy="")
    assert asked(f).status == C.UNAVAILABLE and "rl_escape" not in snapshot(f)
    assert on().agent_rl_policy == ""


def test_a_robot_in_a_tight_spot_gets_it():
    f = tight()
    gate = FrozenGateway(f)
    assert gate.rl_escape("pode1").ok and refusal(f, gate.chosen) == ""
    assert snapshot(f)["rl_escape"] == {"fits_now": True, "why_not": None, "facts": ESCAPE_FACTS}
    assert FrozenGateway(f).rl_escape("pode2").status == C.REJECTED


def near_robot(dx):
    return Other("pode2", WIDE[0] + dx, WIDE[1], "IDLE", "IDLE", "", "", False)


@pytest.mark.parametrize("change, why", [
    ({"sees_people": False}, "camera"),
    ({"people": (dict(person(1.3, 0.5), valid=True),)}, "person"),
    ({"people": (dict(person(1.9, 0.24, vx=-0.4), valid=True),)}, "person"),  # 2 s 뒤에 곁에 온다
    ({"people": (dict(person(1.1, 0.4, valid=False), age_s=0.2),)}, "person"),  # 막 발견해 아직 확정되지 않은 추적
    ({"others": (near_robot(-0.4),)}, "pode2"),
    ({"near": None}, "unknown"),
    ({"lost": True}, "pose"),
    ({"held": ()}, "no free way"),
    ({"ahead": ()}, "no free way"),
    ({"ahead": ((1.2, 0.24),)}, "no free way"),  # 남은 길이 배운 것보다 짧다
])
def test_the_rules_refuse_it(change, why):
    result = asked(tight(**change))
    assert result.status == C.REJECTED and why in result.detail
    assert snapshot(tight(**change))["rl_escape"]["fits_now"] is False


def test_a_far_person_or_an_old_track_does_not_stop_it():
    assert asked(tight(people=(person(1.8, 0.24), dict(person(1.1, 0.4, valid=False), age_s=9.0)))).ok


def test_it_must_fit_on_every_map_taken_while_the_robot_stood():
    """물을 때의 둘레는 지도 여러 장이다. 가장 새 장에서만 되는 것은 내주지 않는다."""
    f = tight()
    others = [replace(f, near=hall(with_site=True).near), replace(f, near=tight(gap=0.2).near)]
    for other in others:
        assert escape.check(other)[0]
        assert escape.check(replace(f, near=SteadyView([f.near, other.near])))[0]
    assert escape.check(replace(f, near=SteadyView([f.near, f.near]))) == escape.check(f)


def test_a_robot_with_room_around_it_does_not_need_it():
    result = asked(replace(hall(with_site=True), rl_policy=POLICY, sees_people=True, ahead=AHEAD))
    assert result.status == C.REJECTED and "tight" in result.detail


# ---- 길 ----
def test_the_way_goes_around_the_box_like_the_training_paths():
    f = tight()
    points = escape.way(f)
    assert math.dist(points[0], f.pose[:2]) <= escape.ATTACH_M and math.dist(points[-1], AHEAD[0]) < 0.03
    assert sum(math.dist(a, b) for a, b in pairwise(points)) >= escape.MIN_WAY_M
    assert max(math.dist(a, b) for a, b in pairwise(points)) < 0.036  # 2.5 cm 칸
    box = (WIDE[0] + FRONT_M + 0.015 + BOX_R, WIDE[1])
    assert min(math.dist(p, box) for p in points) > BOX_R + 0.06
    assert not any(in_keepout(f.site, *p) for p in points)


def test_a_goal_that_is_blocked_is_skipped_for_the_next_one():
    box = (WIDE[0] + FRONT_M + 0.015 + BOX_R, WIDE[1])
    points = escape.way(tight(ahead=(box, AHEAD[0])))
    assert math.dist(points[-1], AHEAD[0]) < 0.03


def test_the_way_never_starts_behind_a_shelf():
    f = tight()
    x0, y0, x1, y1 = f.site.shelves[0]
    pose = ((x0 + x1) / 2, y0 - 0.06, 0.0)  # 진열대 바로 남쪽
    g = replace(hall(pose=pose, with_site=True), rl_policy=POLICY, sees_people=True,
                ahead=(((x0 + x1) / 2 + 0.6, y0 - 0.2),))
    points = escape.way(g)
    assert points and all(p[1] < y0 for p in points[:3])


def test_the_way_from_the_robot_to_the_start_stays_in_held_zones_and_out_of_keepouts():
    f = tight()
    near, far = (WIDE[0], WIDE[1] + 0.05), (WIDE[0], WIDE[1] + 0.12)
    assert escape.open_line(f, near) and escape.open_line(f, far)
    x0, y0, x1, y1 = f.site.zones["EXPRESS"].rects[0]
    lane = ((x0 + x1) / 2 + 0.5, y0 - 0.02)  # 급행 금지 구역 가장자리 안
    out = replace(f, pose=(lane[0], y0 - 0.10, 0.0), scene=f.scene)
    assert in_keepout(f.site, *lane) and not in_keepout(f.site, *out.pose[:2])
    assert not escape.open_line(out, lane)  # 밖에 있으면 들어가지 않는다
    assert not escape.open_line(replace(f, held=("EXPRESS",)), near)


def test_the_way_starts_where_the_robot_will_join_it(monkeypatch):
    """로봇은 받은 길에서 가장 가까운 점부터 따라간다. 길이 되돌아와 곁을 지나면 앞부분은 없는 것과 같다."""
    f = tight()
    x, y = f.pose[:2]
    loop = [(x, y + 0.20), (x - 0.1, y + 0.1), (x - 0.05, y), (x - 0.2, y), (x - 0.75, y)]
    axes = escape._axes(f.site)
    monkeypatch.setattr(escape, "_search", lambda *_: [escape._cell(p, *axes) for p in loop])
    points = escape.way(f)
    assert len(points) == 3 and math.dist(points[0], (x - 0.05, y)) < 0.03
    monkeypatch.setattr(escape, "open_line", lambda f, b, seen=None: math.dist(b, points[0]) > 1e-9)
    assert escape.way(f) == ()  # 그 점까지 곧게 갈 수 없다


def test_every_closed_mask_cell_is_closed_to_the_way():
    f = tight(held=tuple(hall(with_site=True).site.zones))
    xs, ys, cost = escape._grid(f)
    shut = [(i, j) for i, x in enumerate(xs) for j, y in enumerate(ys) if in_keepout(f.site, float(x), float(y))]
    assert shut and all(cost[c] == escape.CLOSED for c in shut)


# ---- 무엇에 끼었나: Gazebo에서 되는 것으로 확인한 종류만 내준다 ----
def beside_a_shelf():
    x0, y0, x1, _ = tight().site.shelves[0]
    return ((x0 + x1) / 2, y0 - 0.07, 0.0)


def test_it_tells_a_box_from_a_shelf_and_a_keepout():
    assert escape.tight_against(tight()) == "box"
    x0, y0, x1, y1 = tight().site.shelves[0]
    near = hall(pose=beside_a_shelf(), with_site=True)
    assert escape.tight_against(near) == "shelf"
    ex0, ey0, ex1, _ = near.site.zones["EXPRESS"].rects[0]
    lane = ((ex0 + ex1) / 2, ey0 - 0.02, 0.0)
    assert escape.tight_against(hall(pose=lane, with_site=True)) == "keepout"


def test_a_wall_is_not_a_shelf():
    """학습도 Gazebo 판도 진열대 옆 자세만 뽑았다. 벽에 붙은 자리에서 된다는 근거는 없다."""
    f = tight()
    _, y0, _, _ = f.site.bounds()
    near = hall(pose=(1.0, y0 + 0.07, 0.0), with_site=True)
    assert escape.tight_against(near) == "wall" and "wall" not in SHIPPED_KINDS


def test_only_the_kinds_that_passed_in_gazebo_are_offered(monkeypatch):
    """12-23 Gazebo 60자세: 금지 구역 17/20은 되고 상자 13/20은 안 됐다(results/2026-12-23/rl_escape_gz 6절). 진열대는 거기서는
    17/20이었지만 12-24 막힌 자리 판에서 진열대에 닿아 뺐다(사용자 지시)."""
    assert SHIPPED_KINDS == ("keepout",)
    monkeypatch.setattr(escape, "KINDS", SHIPPED_KINDS)
    result = asked(tight())
    assert result.status == C.REJECTED and "box" in result.detail


def test_in_a_keepout_it_is_not_offered_beside_a_shelf(monkeypatch):
    """금지 구역 안이면서 진열대에 붙은 자리도 진열대에 붙은 자리다."""
    monkeypatch.setattr(escape, "KINDS", SHIPPED_KINDS)
    monkeypatch.setattr(escape, "tight_against", lambda f: "keepout")
    monkeypatch.setattr(escape, "free", lambda *a: False)
    x, y, yaw = beside_a_shelf()
    beside, off = (replace(tight(), pose=(x, y - d, yaw), site=hall(with_site=True).site) for d in (0.0, 0.05))
    assert escape.against_shelf(beside) and "shelf" in escape.check(beside)[0]
    assert not escape.against_shelf(off) and "shelf" not in escape.check(off)[0]


# ---- 관제 안에서 ----
def escaping(**kw):
    world, _ = start(on(agent_rl_policy=POLICY, **kw))
    give(world, [(C.WAIT, {"seconds": 2.0})] * 3)
    traffic = world.traffic
    world.obstacles.append((WIDE[0] + FRONT_M + 0.015 + BOX_R, WIDE[1], BOX_R + ROBOT_R))
    traffic.grants.held_by = lambda name: ("HALL",)
    traffic._agent_ahead = lambda m: AHEAD
    stand(world, WIDE)
    m = traffic._robots["pode1"]
    look(world)
    ep = Episode("pode1", C.STILL, "", world.now, (m.x, m.y, m.yaw), 0)
    traffic._agent_book().eps["pode1"] = ep
    ep.gate = FrozenGateway(traffic._agent_frame(m, ep, world.now))
    assert ep.gate.rl_escape("pode1").ok
    traffic._agent_apply(m, ep, ep.gate.chosen, C.FROM_FAKE, world.now)
    return world, traffic, m, ep


def look(world, *people):
    world.traffic.agent_tracks("pode1", tracks(*people), world.now)


def canceled(traffic, ep_goal):
    return [c for c in traffic._out if isinstance(c, CancelCmd) and c.goal_id == ep_goal]


def test_it_sends_one_short_goal_for_the_robots_escape_controller():
    world, traffic, m, ep = escaping()
    move, = [c for c in traffic._out if isinstance(c, MoveCmd) and c.target_id == "AGENT_ESCAPE"]
    assert move.mode == "follow_path" and len(move.path) > 15 and (move.x, move.y) == move.path[-1][:2]
    assert ep.phase == "acting" and ep.until == pytest.approx(world.now + escape.LIMIT_S) and ep.moved
    traffic._agent_acting(m, ep, world.now)
    assert ep.phase == "acting" and not canceled(traffic, move.goal_id)  # 아직 끼어 있고 시간도 남았다


def test_once_free_the_goal_is_canceled_and_the_fleet_checks_its_own_route():
    world, traffic, m, ep = escaping()
    goal = ep.goal_id
    stand(world, (WIDE[0] - 0.12, WIDE[1], 0.0))
    look(world)
    traffic._agent_acting(m, ep, world.now)
    assert canceled(traffic, goal) and ep.phase in ("placing", "verifying") and ep.tries == 0


def test_a_person_who_comes_as_it_gets_free_still_ends_in_the_rules():
    world, traffic, m, ep = escaping()
    stand(world, (WIDE[0] - 0.12, WIDE[1], 0.0))
    look(world, person(1.1, 0.5))
    traffic._agent_acting(m, ep, world.now)
    assert "person" in ep.tried[0]["result"] and ep.tries >= traffic.params.agent_max_tries


@pytest.mark.parametrize("free", [True, False])
def test_the_end_of_the_path_counts_only_if_the_robot_is_free(free):
    world, traffic, m, ep = escaping()
    if free:
        stand(world, (WIDE[0] - 0.12, WIDE[1], 0.0))
        look(world)
    assert traffic._agent_result("pode1", ep.goal_id, True, "")
    assert (ep.tries == 0) is free and (free or "still tight" in ep.tried[0]["result"])


@pytest.mark.parametrize("what, why", [("late", "still tight"), ("person", "person"), ("blind", "camera"),
                                       ("no map", "costmap"), ("left", "zones it holds"), ("aborted", "NAV_ABORTED")])
def test_when_it_does_not_work_the_rules_take_over_at_once(what, why):
    world, traffic, m, ep = escaping()
    goal, now = ep.goal_id, world.now
    if what == "late":
        near = traffic._agent_near(m, now)  # 둘레는 그대로 보이고 시간만 지났다
        now += escape.LIMIT_S
        traffic.agent_tracks("pode1", tracks(), now)
        traffic._agent_near = lambda m, now, steady=False: near
    elif what == "person":
        look(world, person(1.2, 0.5))
    elif what == "blind":
        traffic._agent_book().tracks.clear()
    elif what == "no map":
        traffic._agent_book().local.clear()
    elif what == "left":
        traffic.grants.held_by = lambda name: ("EXPRESS",)
    if what == "aborted":
        assert traffic._agent_result("pode1", goal, False, "NAV_ABORTED")
    else:
        traffic._agent_acting(m, ep, now)
        assert canceled(traffic, goal)
    assert why in ep.tried[0]["result"] and ep.tried[0]["solved"] is False
    assert ep.tries >= traffic.params.agent_max_tries  # 다시 묻지 않는다
    for k in range(1, 60):  # 자세를 본 뒤 놓는다
        traffic._agent_tick(now + 0.1 * k)
    assert not traffic._agent_holds(m)
