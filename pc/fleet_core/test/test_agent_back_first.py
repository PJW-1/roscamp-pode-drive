"""막힘 복구의 차례(사용자 지시 12-23): 10 cm 후진 먼저 → 안 되면 에이전트가 고름 → 답이 없으면 탈출 RL(합격한 자리만) 또는 룰."""
from dataclasses import replace

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import escape
from fleet_core.agent_recovery.memory import Memory
from fleet_core.agent_recovery.view import FrozenGateway
from fleet_core.common.commands import MoveCmd, RetreatCmd
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.agent_watch import STEADY_S, Episode
from test_agent_drive import WIDE, stand
from test_agent_escape import AHEAD, POLICY, look
from test_agent_local_map import BOX_R, FRONT_M
from test_agent_watch import ROBOT_R, Facing, codes, give, on, start

NAME = "pode1"


# ---- 후진 먼저 ----
def driving(plan, **kw):
    """pode1이 넓은 구역에서 길을 찾아 달리는 중."""
    world = Facing(starts={NAME: "P-1", "pode2": "P-2", "pode3": "P-3"}, params=on(agent_pose_fit=0.0, **kw))
    advisor = give(world, plan)
    world.report()
    world.call("WORK", NAME)
    m = world.traffic._robots[NAME]
    assert world.run_until(lambda: m.goal is not None and world.traffic._mode(m) == "nav_goal" and world.now > 1.0, 20.0)
    world.traffic.grants.held_by = lambda name: tuple(world.site.zones)
    return world, m, advisor


def plan_fails(world, m, reason="NAV_ABORTED"):
    world.traffic.on_move_result(NAME, m.goal.id, False, reason)
    return world.traffic._agent_book().eps.get(NAME)


def test_both_switches_are_off_in_the_shipped_file():
    p = load_params()
    assert p.agent_back_first_m == 0 and p.agent_rl_only is False


def test_off_the_agent_is_asked_at_once():
    world, m, advisor = driving([(C.WAIT, {"seconds": 1.0})])
    plan_fails(world, m)
    assert len(advisor.asked) == 1 and advisor.asked[0]["tried"] == []


def test_a_plan_failure_backs_straight_before_anyone_is_asked():
    world, m, advisor = driving([], agent_back_first_m=0.10)
    ep = plan_fails(world, m)
    back = world.traffic.take_output()
    back, = [c for c in back if isinstance(c, RetreatCmd)]
    # plan_backup.py와 같은 후진: 길 없이 거리만
    assert (back.distance_m, back.speed_mps, back.path) == (0.10, world.params.retreat_speed_mps, ())
    assert ep.phase == "acting" and ep.source == C.FROM_RULE and not advisor.asked


@pytest.mark.parametrize("gap, backs", [(0.02, False), (0.04, True)])
def test_beside_a_shelf_it_is_not_backed_first(gap, backs):
    """진열대에 붙어 있으면 로봇의 보통 검사가 그 후진을 거절한다(12-24 여섯 판에서 12번 모두): 바로 묻는다(사용자 지시 12-24)."""
    world, m, advisor = driving([(C.WAIT, {"seconds": 1.0})], agent_back_first_m=0.10)
    x0, y0, x1, _ = world.site.shelves[0]
    m.x, m.y, m.yaw = (x0 + x1) / 2, y0 - 0.056 - gap, 0.0
    plan_fails(world, m)
    out = world.traffic.take_output()
    assert bool([c for c in out if isinstance(c, RetreatCmd)]) is backs and len(advisor.asked) == (0 if backs else 1)
    assert backs or any("against a shelf" in text for text in said(out, C.EV_ACT))


def test_the_back_before_asking_keeps_the_robots_strict_check():
    """agent_touch는 에이전트가 시킨 움직임에만 쓴다. 묻기 전의 후진은 규칙의 것이다."""
    world, m, _ = driving([], agent_back_first_m=0.10, agent_touch=True)
    plan_fails(world, m)
    out = world.traffic.take_output()
    assert len([c for c in out if isinstance(c, RetreatCmd)]) == 1
    assert not [c for c in out if isinstance(c, MoveCmd) and c.target_id == "AGENT_BACK"]


def test_a_back_up_that_works_never_asks_and_is_not_a_memory_of_the_model():
    world, m, advisor = driving([], agent_back_first_m=0.10)
    ep = plan_fails(world, m)
    world.traffic._agent_book().memory = Memory(None)
    world.traffic._agent_result(NAME, ep.goal_id, True, "")
    ep.phase, ep.done_at = "verifying", -1  # 다음 점을 지났다
    world.traffic._agent_verifying(m, ep, world.now)
    assert "AGENT_SOLVED" in codes(world) or any(getattr(c, "code", "") == "AGENT_SOLVED" for c in world.traffic._out)
    assert not advisor.asked and not world.traffic._agent_book().memory.trusted(ep.situation, skip=[])
    assert not getattr(world.traffic._agent_book().memory, "records", [])


@pytest.mark.parametrize("why", ["REJECTED", "BACKUP_FAILED"])
def test_when_it_does_not_help_the_agent_is_asked_with_what_was_tried(why):
    world, m, advisor = driving([(C.WAIT, {"seconds": 1.0})] * 5, agent_back_first_m=0.10)
    ep = plan_fails(world, m)
    world.traffic._agent_result(NAME, ep.goal_id, False, why)
    assert world.run_until(lambda: advisor.asked, STEADY_S + 0.5) and ep.tries == 0  # 시도 수에는 세지 않는다. 선 자리의 지도가 모이면 묻는다
    tried, = advisor.asked[0]["tried"]
    assert tried["tool"] == C.BACK_UP and tried["args"] == {"distance_m": 0.10} and tried["solved"] is False
    assert why in tried["result"]


def test_only_a_failed_plan_on_a_planned_leg_backs_first(monkeypatch):
    world, m, advisor = driving([(C.WAIT, {"seconds": 1.0})], agent_back_first_m=0.10)
    ep = Episode(NAME, C.STILL, "", world.now, (m.x, m.y, m.yaw), 0)
    assert world.traffic._agent_back_first(m, ep, world.now) is False
    ep.trigger = C.PLAN_FAIL
    edge = m.route.edges[m.route.done]
    monkeypatch.setattr(m.route, "edges", [replace(edge, mode="follow_path")] * len(m.route.edges))
    assert world.traffic._agent_back_first(m, ep, world.now) is False


def test_it_does_not_back_out_of_the_zones_it_holds():
    world, m, advisor = driving([(C.WAIT, {"seconds": 1.0})], agent_back_first_m=0.10)
    world.traffic.grants.held_by = lambda name: ()
    plan_fails(world, m)
    assert not [c for c in world.traffic.take_output() if isinstance(c, RetreatCmd)] and len(advisor.asked) == 1


@pytest.mark.parametrize("back", [0.0, 0.10])
def test_nothing_is_taken_over_from_a_pose_that_is_no_longer_reported(back):
    world, m, advisor = driving([(C.WAIT, {"seconds": 1.0})], agent_back_first_m=back)
    m.report.last_seen = world.now - world.params.comm_timeout_s - 0.1
    assert plan_fails(world, m) is None and not advisor.asked and m.attempts == 1  # 룰이 센다
    assert not [c for c in world.traffic.take_output() if isinstance(c, RetreatCmd)]


# ---- 답이 없을 때 ----
def silent(monkeypatch, kinds, decision=None, **kw):
    """상자 앞에 끼어 있고, 물었는데 답이 없다. kinds = 탈출 RL이 합격한 종류."""
    monkeypatch.setattr(escape, "KINDS", kinds)
    world, _ = start(on(agent_rl_policy=POLICY, **kw))
    advisor = give(world, [])
    traffic = world.traffic
    world.obstacles.append((WIDE[0] + FRONT_M + 0.015 + BOX_R, WIDE[1], BOX_R + ROBOT_R))
    traffic.grants.held_by = lambda name: ("HALL",)
    traffic._agent_ahead = lambda m: AHEAD
    stand(world, WIDE)
    m = traffic._robots[NAME]
    look(world)
    ep = Episode(NAME, C.STILL, "", world.now, (m.x, m.y, m.yaw), 0)
    traffic._agent_book().eps[NAME] = ep
    ep.gate = FrozenGateway(traffic._agent_frame(m, ep, world.now))
    traffic.take_output()
    if decision is None:
        traffic._agent_ask(m, ep, world.now)
    else:
        traffic._agent_decided(m, ep, decision, world.now)
    return world, ep, advisor, traffic.take_output()


def escapes(out):
    return [c for c in out if isinstance(c, MoveCmd) and c.target_id == "AGENT_ESCAPE"]


def said(out, code):
    return [c.detail for c in out if getattr(c, "code", "") == code]


@pytest.mark.parametrize("why", [C.TIMEOUT, C.ERROR, C.BUDGET])
def test_no_answer_in_a_spot_of_a_passed_kind_runs_the_escape_at_once(monkeypatch, why):
    world, ep, _, out = silent(monkeypatch, ("box",), C.Decision("", handoff=why, note="no answer"))
    assert len(escapes(out)) == 1 and ep.phase == "acting" and ep.source == C.FROM_RULE
    assert not said(out, C.EV_HANDOFF) and why in said(out, C.EV_DECISION)[-1]


@pytest.mark.parametrize("why", [C.TIMEOUT, C.ERROR, C.BUDGET])
def test_no_answer_elsewhere_goes_to_the_rules(monkeypatch, why):
    world, ep, _, out = silent(monkeypatch, ("shelf", "keepout"), C.Decision("", handoff=why, note="no answer"))
    assert not escapes(out) and said(out, C.EV_HANDOFF)[0].startswith(why)
    assert "not for a robot against a box" in said(out, C.EV_HANDOFF)[0]
    assert NAME not in world.traffic._agent_book().eps


def test_an_answer_that_chooses_nothing_is_an_answer(monkeypatch):
    _, _, _, out = silent(monkeypatch, ("box",), C.Decision(C.FROM_FAKE, handoff=C.NO_ACTION, note="nothing helps"))
    assert not escapes(out) and said(out, C.EV_HANDOFF)[0].startswith(C.NO_ACTION)


def test_without_the_policy_no_answer_is_what_it_was(monkeypatch):
    _, _, _, out = silent(monkeypatch, ("box",), C.Decision("", handoff=C.TIMEOUT, note="no answer"), agent_max_tries=3)
    assert escapes(out)
    world, _ = start(on())
    give(world, [("never", {})])
    m = world.traffic._robots[NAME]
    ep = Episode(NAME, C.STILL, "", world.now, (m.x, m.y, m.yaw), 0)
    world.traffic._agent_book().eps[NAME] = ep
    world.traffic._agent_no_answer(m, ep, world.now, C.TIMEOUT, "no answer from the advisor")
    assert said(world.traffic._out, C.EV_HANDOFF) == ["timeout: no answer from the advisor"]


# ---- 탈출 RL만(비교용) ----
@pytest.mark.parametrize("kinds, runs", [(("box",), True), (("shelf", "keepout"), False)])
def test_rl_only_never_asks(monkeypatch, kinds, runs):
    world, ep, advisor, out = silent(monkeypatch, kinds, agent_rl_only=True)
    assert bool(escapes(out)) is runs and bool(said(out, C.EV_HANDOFF)) is not runs and not advisor.asked


@pytest.mark.parametrize("bad", [dict(agent_recovery=False), dict(agent_rl_policy=""), dict(agent_by_rule=True)])
def test_rl_only_needs_the_recovery_and_the_policy(bad):
    good = dict(agent_recovery=True, agent_rl_policy=POLICY, agent_rl_only=True)
    replace(load_params(), **good)
    with pytest.raises(ValueError, match="agent_rl_only"):
        replace(load_params(), **{**good, **bad})


@pytest.mark.parametrize("bad", [0.02, 0.16, -0.1, True, float("nan")])
def test_the_first_back_up_is_checked(bad):
    with pytest.raises(ValueError, match="agent_back_first_m"):
        replace(load_params(), agent_back_first_m=bad)
