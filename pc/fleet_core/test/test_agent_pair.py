"""두 로봇을 답 한 번에 함께 움직이기(make_way의 steps · stuck_steps, 스위치 agent_pair 기본 끔. 사용자 지시 12-26).
다른 로봇의 단계는 그 로봇의 둘레로, 막힌 로봇의 단계는 다른 로봇이 끝 자리에 선 둘레로 검사한다. 다른 로봇이 먼저 떠나고, 사이가 벌어지면
막힌 로봇도 떠나 같이 움직인다. 가는 동안 둘 다 지켜보고 하나라도 서야 하면 둘 다 세운다."""
import json
import math
from dataclasses import replace

import agent_scenes as S
import numpy as np
import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import drive, pair
from fleet_core.agent_recovery.memory import action_of, method_of
from fleet_core.agent_recovery.prompts import PAIR_PROMPT, SYSTEM_PROMPT, system_prompt
from fleet_core.agent_recovery.runner import Runner
from fleet_core.agent_recovery.view import (
    FrozenGateway,
    can_turn,
    inside_held,
    refusal,
    snapshot,
    turn_room,
)
from fleet_core.common.commands import CancelCmd, MoveCmd
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.agent_pair import OPEN_M
from fleet_core.traffic.zone.agent_watch import GO_ON_S
from test_agent_aside import BOXES, one
from test_agent_watch import codes, give, on

A, B = (1.130, 0.709, 0.0), (0.810, 0.580, 0.0)  # 막힌 로봇과, 몸 사이 20 cm 뒤의 로봇
AWAY = "back 0.12 left 40; back 0.12 right 40"  # 검사를 통과하는 단계의 하나일 뿐이다: 모델에 알리지 않는다
OUT = "back 0.15; back 0.15; back 0.15; back 0.15"
STOPPED = pair.STOP_APART_M
# 관제의 충돌 검사는 통과하지만 다 움직여도 막힌 로봇이 돌 자리가 안 나는 답들(steps, stuck_steps, 모자란 cm)
SHORT = (("back 0.10 left 10; back 0.10 left 10", "back 0.15; back 0.10", 5.2), ("back 0.10 left 10; back 0.10 left 10", "back 0.15; back 0.10 left 20", 3.4),
         ("back 0.15; back 0.15", "back 0.15; back 0.15", 5.2))


def scene(a=A, b=B, on_=True, **kw):
    f = one("pode1", a, [("pode2", b)], BOXES, asides={"pode2": one("pode2", b, [("pode1", a)], BOXES)}, pair=on_)
    return replace(f, **kw)


def ask(f, to=C.STEPS, steps="", stuck_steps="", robot="pode2"):
    gate = FrozenGateway(f)
    return gate.make_way("pode1", robot, to, steps, stuck_steps), gate


# ---- 답할 때의 검사 ----
def test_both_robots_steps_are_taken_in_one_answer():
    got, gate = ask(scene(), steps="Back 0.12 left 40 deg; back 0.12 right 40;", stuck_steps=OUT)
    assert got.ok, got.detail
    assert "pode2" in got.detail and "pode1" in got.detail and "(0.59, 0.50)" in got.detail
    assert gate.chosen == C.Action(C.MAKE_WAY, {"other_robot": "pode2", "to": C.STEPS, "steps": AWAY, "stuck_steps": OUT})
    assert not FrozenGateway(scene()).drive("pode1", OUT).ok  # 다른 로봇이 그대로 있으면 안 된다


def test_the_stuck_robots_steps_are_optional():
    got, gate = ask(scene(), steps=AWAY)
    assert got.ok and gate.chosen.args == {"other_robot": "pode2", "to": C.STEPS, "steps": AWAY}


@pytest.mark.parametrize("steps, stuck_steps, robot, why", [
    ("back 0.12 left 40", "", "pode2", ""),
    ("forward 0.30", "", "pode2", "touch"),  # 앞의 막힌 로봇에 닿는다
    ("back 0.12 right 40; back 0.12 right 40", "", "pode2", "touch"),  # 진열대 쪽
    (AWAY, "forward 0.20", "pode1", "touch"),  # 막힌 로봇 앞의 상자
    ("back 0.05", OUT, "pode1", "touch"),  # 다른 로봇이 아직 길에 선다
])
def test_each_robot_gets_the_check_of_drive_in_its_own_surroundings(steps, stuck_steps, robot, why):
    got, _ = ask(scene(), steps=steps, stuck_steps=stuck_steps)
    assert got.ok is (why == "")
    assert why == "" or (got.detail.startswith(f"{robot} '") and why in got.detail), got.detail


def test_an_answer_that_leaves_no_room_to_turn_moves_nothing_and_says_how_much_is_missing():
    """다 움직인 뒤 막힌 로봇이 제자리에서 돌 자리가 모자라면 되돌린다(사용자 지시 12-28). 충돌 검사는 그대로다."""
    f, gate = scene(), None
    gate = FrozenGateway(f)
    for steps, stuck, cm in SHORT:
        assert pair.trouble(f, "pode2", drive.parse(steps), drive.parse(stuck), inside_held) == ""
        got = gate.make_way("pode1", "pode2", C.STEPS, steps, stuck)
        assert got.status == C.REJECTED and f"{cm:.1f} cm short" in got.detail and "room to turn" in got.detail, got.detail
    assert gate.chosen is None
    assert gate.least_short() == (pytest.approx(SHORT[1][2] / 100, abs=0.001), C.Action(C.MAKE_WAY, {"other_robot": "pode2", "to": C.STEPS, "steps": SHORT[1][0], "stuck_steps": SHORT[1][1]}))


def test_the_least_short_answer_is_one_that_passed_the_check_and_only_while_nothing_was_taken():
    gate = FrozenGateway(scene())
    assert not gate.make_way("pode1", "pode2", C.STEPS, "back 0.05", OUT).ok  # 닿는 답은 돌 자리가 나도 후보가 아니다
    assert gate.least_short() is None
    assert not gate.make_way("pode1", "pode2", C.STEPS, *SHORT[0][:2]).ok and gate.least_short() is not None
    assert gate.make_way("pode1", "pode2", C.STEPS, AWAY, OUT).ok and gate.least_short() is None
    late = FrozenGateway(scene())
    late.close()
    assert not late.make_way("pode1", "pode2", C.STEPS, *SHORT[0][:2]).ok and late.least_short() is None  # 닫힌 뒤에 온 답은 쓰지 않는다


def test_the_room_is_the_one_the_fleet_looks_for_before_it_sends_the_route():
    """다 움직인 자리의 둘레에서 _agent_cannot_turn과 같은 셈(turn_room, TURN_ROOM_M)이다. 앞으로 끝나면 덜 가서 서는 자리도 본다."""
    f = scene()
    legs, mine = drive.parse(AWAY), drive.parse(OUT)
    there = drive.standing(pair.stands_at(f, "pode2", pair.end(B, legs)), pair.end(A, mine))
    assert pair.room_after(f, "pode2", legs, mine, turn_room) == pytest.approx(turn_room(f.site, there.near)) and can_turn(there)
    ahead = (*mine, *drive.parse("back 0.10; forward 0.10"))
    stops = drive.stops(A, ahead)
    assert len(stops) == 2 and stops[0][0] - stops[1][0] == pytest.approx(drive.SHORT_M) and len(drive.stops(A, mine)) == 1
    around = pair.stands_at(f, "pode2", pair.end(B, legs))
    assert pair.room_after(f, "pode2", legs, ahead, turn_room) == pytest.approx(min(turn_room(f.site, drive.standing(around, q).near) for q in stops))


def test_a_move_of_the_other_robot_alone_and_a_drive_are_taken_as_before():
    """돌 자리를 미리 보는 것은 두 로봇이 함께 움직이는 답뿐이다. 다른 로봇만 움직이면 다 선 뒤에 새 지도로 다시 묻는다."""
    assert ask(scene(), steps=SHORT[0][0])[0].ok
    assert FrozenGateway(scene()).drive("pode1", "back 0.15").ok
    f = scene()
    assert refusal(f, C.Action(C.MAKE_WAY, {"other_robot": "pode2", "to": C.STEPS, "steps": SHORT[0][0], "stuck_steps": SHORT[0][1]})) == ""  # 떠나기 직전의 검사는 충돌만 본다


def test_the_check_of_the_other_robot_is_the_one_of_drive():
    """막힌 로봇의 자리에서 drive로 물으면 듣는 까닭과 같은 까닭이다."""
    f = scene()
    for text in ("back 0.15 right 50", "forward 0.30", "back 0.12 left 40", AWAY, "turn left 90; forward 0.20"):
        got, _ = ask(f, steps=text)
        why = drive.check(f.asides["pode2"], drive.parse(text), inside_held)
        assert got.ok is (why == "") and (why in got.detail), text


@pytest.mark.parametrize("kw, why", [
    (dict(steps=""), "steps"), (dict(steps="slide left 0.1"), "steps for pode2: cannot read"), (dict(steps=AWAY, stuck_steps="back 9"), "steps for pode1: one back step"),
    (dict(to=C.LEFT, steps=AWAY), "only with"), (dict(to=C.PARKING, stuck_steps=OUT), "only with"), (dict(to="up"), "parking, left, right or steps"),
])
def test_a_request_that_makes_no_sense_comes_back_with_the_reason(kw, why):
    got, gate = ask(scene(), **kw)
    assert got.status == C.REJECTED and why in got.detail and gate.chosen is None, got.detail


def test_the_same_bars_as_for_the_other_kinds_of_make_way():
    f = scene()
    assert "enough" in ask(replace(f, asides_left=0), steps=AWAY)[0].detail
    assert "no moves now" in ask(replace(f, asides={}), steps=AWAY)[0].detail
    o = f.asides["pode2"]
    assert "unknown" in ask(replace(f, asides={"pode2": replace(o, near=None)}), steps=AWAY)[0].detail
    assert "does not fit the map" in ask(replace(f, asides={"pode2": replace(o, lost=True)}), steps=AWAY)[0].detail
    lost = replace(f, lost=True)  # 막힌 로봇의 자리가 틀리면 두 로봇 사이를 모른다
    assert "does not fit the map" in ask(lost, steps=AWAY, stuck_steps=OUT)[0].detail and ask(lost, steps=AWAY)[0].ok
    for to in (C.PARKING, C.RIGHT):  # 있던 것은 그대로다
        assert ask(scene(b=(0.600, 0.600, 0.0)), to)[0].ok


# ---- 다른 로봇이 끝 자리에 선 둘레 ----
def test_the_map_is_read_as_if_the_other_robot_had_moved():
    f = scene()
    there = pair.stands_at(f, "pode2", (0.589, 0.500, 0.0))
    assert there.scene.discs == ((0.589, 0.500, 0.085),) and there.others[0].x == 0.589
    was, now = (np.hypot(*(f.near._solid - drive.body_frame(A, p)[:2]).T) < 0.07 for p in (B, (0.589, 0.500)+(0.0,)))
    assert was.any() and not now.any()
    was, now = (np.hypot(*(there.near._solid - drive.body_frame(A, p)[:2]).T) < 0.07 for p in (B, (0.589, 0.500)+(0.0,)))
    assert not was.any() and now.any()
    # 상자 · 진열대 · 벽은 그대로다
    keep = np.hypot(*(f.near._solid - drive.body_frame(A, B)[:2]).T) > 0.14
    kept = {tuple(p) for p in np.round(there.near._solid, 6)}
    assert all(tuple(p) in kept for p in np.round(f.near._solid[keep], 6))
    assert np.array_equal(np.unique(there.near._thing), np.unique(f.near._thing))
    again = there.near.at((1.0, 0.709, 0.0))  # 다른 자세에서 보아도 이어진다
    assert len(again._solid) == len(there.near._solid)


def test_something_else_where_the_other_robot_goes_is_not_forgotten():
    box = (0.84, 0.66, 0.90, 0.72)  # 막힌 로봇이 물러날 길 위, 다른 로봇의 몸에서 4 cm 밖
    f = one("pode1", A, [("pode2", B)], (*BOXES, box), asides={"pode2": one("pode2", B, [("pode1", A)], (*BOXES, box))}, pair=True)
    got, _ = ask(f, steps="back 0.12", stuck_steps=OUT)
    assert not got.ok and got.detail.startswith("pode1 '")


# ---- 모델이 보는 것 ----
def test_the_other_robots_ready_moves_come_like_the_stuck_robots():
    f = scene()
    told, = snapshot(f)["others"]
    assert told["moves"] == drive.suggest(f.asides["pode2"], inside_held, can_turn) != []
    assert all(ask(f, steps=t["steps"])[0].ok for t in told["moves"])
    assert snapshot(replace(f, asides={}))["others"][0]["moves"] == []  # 지금 움직이면 안 되는 로봇


def test_switched_off_everything_the_model_reads_is_as_before():
    off = scene(on_=False)
    snap = snapshot(off)
    assert "moves" not in snap["others"][0] and system_prompt(False) == SYSTEM_PROMPT
    assert snap == {**snapshot(scene()), "others": snap["others"]}
    got, _ = ask(off, steps=AWAY)
    assert got.status == C.REJECTED and got.detail == "to must be parking, left or right"


def test_what_is_added_for_the_model_says_how_it_works_and_not_which_way_to_go():
    """풀이를 지시문 · 도구 설명 · 보기 설명에 적지 않는다(사용자 지시 12-26)."""
    pytest.importorskip("mcp")
    import asyncio

    from fleet_core.agent_recovery.mcp_tools import build_server
    more = system_prompt(True)
    assert more.startswith(SYSTEM_PROMPT)
    tool, = [t for t in asyncio.run(build_server(None, lambda: "pode1", pair=True).list_tools()) if t.name == C.MAKE_WAY]
    before, = [t for t in asyncio.run(build_server(None, lambda: "pode1").list_tools()) if t.name == C.MAKE_WAY]
    added = (more[len(SYSTEM_PROMPT):] + tool.description.split("to='steps'", 1)[1]).lower()
    for word in ("right", "left", "behind", "tail", "swing", "bend", "backward", "back "):
        assert word not in added, word
    assert "stuck_steps" in str(tool.model_dump()) and "steps" not in str(before.model_dump())


def test_the_principles_for_choosing_are_there_without_a_single_length_or_angle():
    """사용자 지시 12-28: 판단 원칙은 적되 어느 쪽으로 · 몇 cm · 몇 도는 적지 않는다."""
    import re
    said = " ".join(PAIR_PROMPT.split())
    order = [said.index(w) for w in ("what blocks", "the stuck robot alone", "together with", "parking' or detour")]
    assert order == sorted(order)
    for part in ("room to turn on the spot", "one answer", "way out of the stuck robot", "two or three", "cm short"):
        assert part in said, part
    assert not re.search(r"\d", PAIR_PROMPT)


def test_the_steps_reach_the_fleet_and_are_told_apart():
    pytest.importorskip("mcp")
    import asyncio

    from fleet_core.agent_recovery.advisor import action_key
    from fleet_core.agent_recovery.mcp_tools import build_server
    seen = []

    class Gate:
        def make_way(self, *args):
            seen.append(args)
            return C.ActionResult(C.ACCEPTED, "ok")
    server = build_server(Gate(), lambda: "pode1", pair=True)
    asyncio.run(server.call_tool(C.MAKE_WAY, {"other_robot": "pode2", "to": "steps", "steps": AWAY, "stuck_steps": OUT}))
    asyncio.run(server.call_tool(C.MAKE_WAY, {"other_robot": "pode2", "to": "right"}))
    assert seen == [("pode1", "pode2", "steps", AWAY, OUT), ("pode1", "pode2", "right")]
    base = {"other_robot": "pode2", "to": "steps", "steps": AWAY}
    assert action_key(C.MAKE_WAY, base) == action_key(C.MAKE_WAY, {**base, "stuck_steps": ""}) != action_key(C.MAKE_WAY, {**base, "stuck_steps": OUT})
    assert action_key(C.MAKE_WAY, {"other_robot": "pode2", "to": "left", "steps": "x"}) == action_key(C.MAKE_WAY, {"other_robot": "pode2", "to": "left"})


def test_an_advisor_with_the_switch_takes_the_new_tool(monkeypatch):
    pytest.importorskip("strands")
    from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig, FakeModel
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    want = {"other_robot": "pode2", "to": "steps", "steps": AWAY, "stuck_steps": OUT}
    heard = []

    class Both(FakeModel):
        async def stream(self, messages, tool_specs=None, system_prompt=None, **kwargs):
            heard.append(system_prompt)
            yield {"messageStart": {"role": "assistant"}}
            yield {"contentBlockStart": {"start": {"toolUse": {"name": C.MAKE_WAY, "toolUseId": "t1"}}}}
            yield {"contentBlockDelta": {"delta": {"toolUse": {"input": json.dumps(want)}}}}
            yield {"contentBlockStop": {}}
            yield {"messageStop": {"stopReason": "tool_use"}}
            yield {"metadata": {"usage": {"inputTokens": 0, "outputTokens": 0, "totalTokens": 0}, "metrics": {"latencyMs": 0}}}
    f = scene()
    gate = FrozenGateway(f)
    adv = Advisor(AdvisorConfig(pair=True), gate, None, model=Both())
    try:
        d = adv.decide(snapshot(f))
    finally:
        adv.close()
    assert d.handoff == "" and d.action.args == want and gate.chosen.args == want, d
    assert heard == [system_prompt(True)]


def test_the_steps_are_part_of_the_remembered_method():
    snap = {"blockers": [{"robot": "pode2"}]}
    for more in ({"steps": AWAY}, {"steps": AWAY, "stuck_steps": OUT}):
        action = C.Action(C.MAKE_WAY, {"other_robot": "pode2", "to": C.STEPS, **more})
        assert action_of(method_of(action, A), A, snap) == action


def test_every_time_the_model_chooses_again_it_gets_more_time():
    """첫 답의 시한은 timeout_s, 거절되어 다시 고를 때마다 more_s를 더 준다(사용자 지시 12-28)."""
    pytest.importorskip("strands")
    import asyncio
    import time

    from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig, FakeModel
    answers = [SHORT[0][:2], SHORT[1][:2], (AWAY, OUT)]

    class Slow(FakeModel):
        def __init__(self, waits):
            super().__init__()
            self.waits = list(waits)

        async def stream(self, messages, tool_specs=None, system_prompt=None, **kwargs):
            n = sum(m["role"] == "assistant" for m in messages)
            await asyncio.sleep(self.waits[n])
            steps, stuck = answers[n]
            yield {"messageStart": {"role": "assistant"}}
            yield {"contentBlockStart": {"start": {"toolUse": {"name": C.MAKE_WAY, "toolUseId": f"t{n}"}}}}
            yield {"contentBlockDelta": {"delta": {"toolUse": {"input": json.dumps({"other_robot": "pode2", "to": "steps", "steps": steps, "stuck_steps": stuck})}}}}
            yield {"contentBlockStop": {}}
            yield {"messageStop": {"stopReason": "tool_use"}}
            yield {"metadata": {"usage": {"inputTokens": 0, "outputTokens": 0, "totalTokens": 0}, "metrics": {"latencyMs": 0}}}

    def decide(waits, **kw):
        f = scene()
        gate = FrozenGateway(f)
        adv = Advisor(AdvisorConfig(pair=True, **kw), gate, None, model=Slow(waits))
        try:
            t0 = time.monotonic()
            return adv.decide({"robot": "pode1"}), gate, time.monotonic() - t0
        finally:
            adv.close()
    d, gate, _ = decide((0.6, 0.9, 0.9), timeout_s=1.5, more_s=1.5)  # 다 합쳐 2.4 s: 첫 시한은 넘지만 더 받은 시한 안이다
    assert d.action is not None and gate.chosen.args["stuck_steps"] == OUT and d.calls == 3, d
    d, gate, took = decide((0.6, 9.0, 0.0), timeout_s=1.5, more_s=1.0)
    assert d.handoff == C.TIMEOUT and 2.4 <= took < 4.5 and "2.5 s" in d.note and gate.least_short() is not None, (d, took)
    d, gate, took = decide((9.0, 0.0, 0.0), timeout_s=1.0, more_s=5.0)  # 첫 답에는 더 주지 않는다
    assert d.handoff == C.TIMEOUT and took < 2.5 and gate.least_short() is None, (d, took)
    d, gate, took = decide((0.6, 9.0, 0.0), timeout_s=1.5)  # 기본은 더 주지 않는다
    assert d.handoff == C.TIMEOUT and took < 3.0 and "1.5 s" in d.note, (d, took)


# ---- 스위치 ----
@pytest.mark.parametrize("more", [{"agent_recovery": False}, {"agent_by_rule": True}, {"agent_on_robot": "pode1"},
                                  {"agent_rl_only": True, "agent_rl_policy": "store_arena_escape_E1"}])
def test_the_switch_is_off_and_only_for_the_model_on_the_fleet_pc(more):
    with pytest.raises(ValueError, match="agent_pair"):
        replace(load_params(), **{"agent_recovery": True, "agent_pair": True, **more})
    assert load_params().agent_pair is False


@pytest.mark.parametrize("bad", [{"agent_more_s": -1.0}, {"agent_more_s": math.nan}, {"agent_more_s": True}, {"agent_more_s": 15.0, "agent_on_robot": "pode1"}])
def test_the_extra_time_is_none_by_default_and_a_number_of_seconds(bad):
    assert load_params().agent_more_s == 0.0
    assert replace(load_params(), agent_recovery=True, agent_more_s=15.0).agent_more_s == 15.0
    with pytest.raises(ValueError, match="agent_more_s"):
        replace(load_params(), **{"agent_recovery": True, **bad})


# ---- 관제 안에서 ----
class World(S.SceneWorld):
    """길을 따라가며 길의 방향을 보고(하네스는 끝에서만 방향을 바꾼다), 로봇끼리도 서로의 lidar에 보인다."""

    def _move(self, bot):
        cmd = bot.cmd
        super()._move(bot)
        if isinstance(cmd, MoveCmd) and cmd.target_id.startswith("AGENT") and bot.cmd is cmd:
            bot.yaw = min(cmd.path, key=lambda p: math.dist(p[:2], (bot.x, bot.y)))[2]

    def local_bodies(self, bot):
        return [*super().local_bodies(bot), *((o.x, o.y, 0.05) for o in self.bots.values() if o is not bot)]


def world_of(plan, many=None, **kw):
    world = World(starts={"pode1": "P-3", "pode2": "P-2"}, params=on(agent_pair=True, agent_touch=True, **kw), layout="v7", poses={"pode1": A, "pode2": B},
                  things=[S.Thing(1.075, 0.509, 0.05), S.Thing(1.280, 0.649, 0.055)])
    advisor = give(world, plan) if many is None else Several(world, many)
    world.traffic.set_basket_check("pode2", True)  # 사람의 확인을 기다리며 서 있는 로봇
    world.report()
    world.call("WORK", "pode1")
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 30.0)
    return world, advisor, world.traffic._agent_book()


def both(steps=AWAY, stuck_steps=OUT):
    return C.MAKE_WAY, {"other_robot": "pode2", "to": C.STEPS, "steps": steps, **({"stuck_steps": stuck_steps} if stuck_steps else {})}


def backs(world, robot):
    return [c for c in world.sent(MoveCmd, robot) if c.target_id == "AGENT_BACK"]


def apart(world):
    a, b = world.bots["pode1"], world.bots["pode2"]
    return math.dist((a.x, a.y), (b.x, b.y))


def test_the_other_robot_leaves_first_and_both_move_at_the_same_time():
    world, advisor, book = world_of([both()], agent_max_tries=1)
    assert world.run_until(lambda: backs(world, "pode2"), 10.0)
    start, ep, seen, least = apart(world), book.eps["pode1"], [], math.inf
    assert not backs(world, "pode1") and world.traffic._agent_holds(world.traffic._robots["pode2"])

    def note():
        nonlocal least
        moving = [world.bots[r].cmd is not None for r in ("pode1", "pode2")]
        if moving[0] and not seen:
            assert apart(world) >= start + OPEN_M - 0.02 and moving[1]  # 사이가 벌어진 뒤에, 다른 로봇이 아직 가는 동안 떠난다
        seen.append(tuple(moving)) if moving[0] else None
        least = min(least, apart(world))
        return "AGENT_SOLVED" in codes(world)
    assert world.run_until(note, 90.0), world.log[-20:]
    assert (True, True) in seen and least >= STOPPED
    assert len(backs(world, "pode2")) == 2 and len(backs(world, "pode1")) == 4 and len(advisor.asked) == 1 and ep.tries == 0
    assert (world.bots["pode2"].x, world.bots["pode2"].y) == pytest.approx((0.589, 0.500), abs=0.02) and world.bots["pode1"].x < 0.60
    m = world.traffic._robots["pode2"]
    assert world.traffic._agent_holds(m)  # 지나갈 때까지는 그대로 둔다
    world.things.clear()  # 시험 세계의 계획기는 상자를 돌아가지 못한다
    assert world.run_until(lambda: not world.traffic._agent_holds(m), 40.0)


class Several:
    """물음마다 답을 여러 번 고르는 가짜 advisor: 받아들여질 때까지 차례로 부른다. 끝(handoff)은 물음마다 정한다."""

    def __init__(self, world, plan):
        self.plan, self.asked = list(plan), []
        book = world.traffic._agent_book()
        book.runner = Runner(self.start, sync=True)
        book.runner._get()

    def start(self, dispatch):
        self.dispatch = dispatch
        return self

    def decide(self, snapshot):
        self.asked.append(snapshot)
        answers, handoff = self.plan.pop(0) if self.plan else ((), C.NO_ACTION)
        for steps, stuck, *_ in answers:
            got = self.dispatch.make_way("pode1", "pode2", C.STEPS, steps, stuck)
            if got.ok:
                return C.Decision(C.FROM_LLM, C.Action(*both(steps, stuck)), got, calls=1, latency_s=0.5)
        return C.Decision(C.FROM_LLM, handoff=handoff, calls=len(answers), latency_s=0.5)


@pytest.mark.parametrize("answers, handoff", [(SHORT, C.NO_ACTION), (SHORT[:2], C.TIMEOUT), ((("back 0.05", OUT), *SHORT[1:]), C.NO_ACTION)])
def test_when_no_answer_gives_the_room_the_least_short_one_is_run(answers, handoff, tmp_path):
    """세 번 모두 모자라면(다시 고르다 시한이 끝나도) 충돌 검사를 통과한 답 가운데 가장 덜 모자란 것을 실행한다(사용자 지시 12-28)."""
    path = tmp_path / "log.jsonl"
    world, _, book = world_of([], agent_max_tries=2, agent_log_path=str(path), many=[(answers, handoff), ((), C.NO_ACTION)])
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world), 60.0), codes(world)
    said = [e.detail for e in world.events if e.code == "AGENT_ACT" and e.robot == "pode1"]
    assert len(said) == 1 and SHORT[1][0] in said[0] and SHORT[1][1] in said[0]
    assert len(backs(world, "pode2")) == 2 and len(backs(world, "pode1")) == 2
    decision = next(r for r in map(json.loads, path.read_text(encoding="utf-8").splitlines()) if r["what"] == "decision")
    assert decision["chosen"]["args"]["stuck_steps"] == SHORT[1][1] and decision["short_m"] == pytest.approx(0.034, abs=0.001) and decision["handoff"] == handoff
    tried = book.eps["pode1"].tried
    assert [t["args"].get("stuck_steps") for t in tried].count(SHORT[1][1]) == 1  # 실행한 것을 거절된 것으로 또 적지 않는다
    assert all("cm short" in t["result"] for t in tried if (t["args"].get("steps"), t["args"].get("stuck_steps")) == SHORT[2][:2])


def test_with_nothing_that_passed_the_check_the_rules_take_over():
    world, _, _ = world_of([], many=[((("back 0.05", OUT),) * 3, C.NO_ACTION)])
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 30.0) and not backs(world, "pode2") and not backs(world, "pode1")


def test_the_fleet_waits_for_the_extra_time_too():
    """일꾼이 돌아오지 않을 때의 상한: 첫 시한에 두 번 다시 고를 시간을 더한 만큼 기다린다."""
    from concurrent.futures import Future
    world, _, book = world_of([(None, {})], agent_timeout_s=25.0, agent_more_s=15.0, agent_rest_s=0.0)
    t = world.traffic
    m = t._robots["pode1"]
    from fleet_core.traffic.zone.agent_watch import Episode
    ep = book.eps["pode1"] = Episode("pode1", C.PLAN_FAIL, "", world.now, (m.x, m.y, m.yaw), 0)
    t._agent_ask(m, ep, world.now)
    ep = book.eps["pode1"] = Episode("pode1", C.PLAN_FAIL, "", world.now, (m.x, m.y, m.yaw), 0)
    ep.gate, ep.job, ep.asked_at = FrozenGateway(scene()), Future(), world.now
    t._agent_poll(m, ep, world.now + 55.9)
    assert "pode1" in book.eps
    t._agent_poll(m, ep, world.now + 56.1)
    assert "pode1" not in book.eps


def test_without_steps_for_the_stuck_robot_it_is_asked_again():
    world, advisor, book = world_of([both(stuck_steps=""), (C.DRIVE, {"steps": OUT})], agent_max_tries=1)
    assert world.run_until(lambda: len(advisor.asked) == 2, 40.0), codes(world)
    assert not backs(world, "pode1") and book.eps["pode1"].tries == 0
    told, = advisor.asked[1]["tried"]
    assert told["args"]["steps"] == AWAY and "now stands at" in told["result"] and "has not moved" in told["result"]
    assert world.run_until(lambda: "AGENT_SOLVED" in codes(world), 60.0), codes(world)


def test_the_stuck_robot_waits_while_the_other_is_still_in_its_way():
    """둘째 단계의 길이 다른 로봇이 앞으로 지날 자리와 겹치면, 다른 로봇이 다 설 때까지 떠나지 않는다."""
    world, advisor, book = world_of([both("back 0.05; back 0.12 left 40; back 0.12 right 40")])
    gone = []

    def note():
        if len(backs(world, "pode1")) >= 2 and not gone:
            side = book.eps["pode1"].side
            gone.append(side.done or pair.closest(world.traffic._agent_to_come(world.traffic._robots["pode1"], book.eps["pode1"], ()),
                                                  world.traffic._agent_to_come(world.traffic._robots["pode2"], side, side.legs)) >= pair.APART_M - 0.01)
        return "AGENT_SOLVED" in codes(world) or "AGENT_RETRY" in codes(world)
    assert world.run_until(note, 90.0) and gone == [True] and "AGENT_SOLVED" in codes(world), codes(world)


@pytest.mark.parametrize("what", ["box behind the other", "box behind the stuck", "result of the other", "result of the stuck", "fault", "stop"])
def test_when_one_must_stop_both_stop(what):
    world, advisor, book = world_of([both(), (None, {})])
    t = world.traffic
    m, o, ep = t._robots["pode1"], t._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: m.goal is not None and o.goal is not None and ep.side is not None and ep.goal_id, 20.0), codes(world)
    goals = {"pode1": ep.goal_id, "pode2": ep.side.goal_id}
    if what == "box behind the other":
        world.add(S.Thing(0.60, 0.50, 0.03))
    elif what == "box behind the stuck":
        world.add(S.Thing(world.bots["pode1"].x - 0.13, 0.709, 0.02))
    elif what.startswith("result"):
        who = "pode2" if what.endswith("other") else "pode1"
        t.on_move_result(who, goals[who], False, "OBSTACLE_BEHIND")
    elif what == "fault":
        o.health.fault = "MOTOR_FAULT"
    else:
        o.manual_hold = True
    assert world.run_until(lambda: m.goal is None and o.goal is None, 3.0)
    world.step()
    assert ep.tries == 1 and ep.side is None and "accepted, not solved" in ep.tried[0]["result"]
    ended = {who for who in goals if what == f"result of the {'other' if who == 'pode2' else 'stuck'}"}
    for who, goal in goals.items():
        assert who in ended or any(c.goal_id == goal for c in world.sent(CancelCmd, who)), who


def test_the_stuck_robot_leaves_only_on_a_map_and_a_pose_made_after_the_other_left():
    world, advisor, book = world_of([both()])
    t = world.traffic
    m, ep = t._robots["pode1"], book.eps["pode1"]
    assert world.run_until(lambda: ep.side is not None, 20.0)
    left, local = world.now, book.local["pode1"]
    assert ep.leg_done >= left - 0.11  # 다른 로봇이 떠난 틱
    for late in ("map", "pose"):
        ep.legs, ep.leg_done, ep.side.looked, ep.side.opened = drive.parse(OUT), left, -math.inf, left
        world.bots["pode2"].x -= 0.05
        t._robots["pode2"].x -= 0.05
        book.local["pode1"] = replace(local, lmap=replace(local.lmap, at=left - 0.1 if late == "map" else left + 0.1))
        m.health.pose_at = left - 0.1 if late == "pose" else left + 0.1
        assert t._agent_may_follow(m, ep, t._robots["pode2"], left + GO_ON_S + 0.2) == "" and ep.goal_id == 0 and ep.leg_done == left, late


def test_the_first_step_waits_for_a_map_made_after_the_gap_is_seen():
    """명령 뒤에 만들었어도 다른 로봇이 비키기 전의 지도에는 그 로봇에 가려졌던 것이 없다."""
    world, advisor, book = world_of([both()])
    t = world.traffic
    m, o, ep = t._robots["pode1"], t._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: ep.side is not None, 20.0)
    left, local = world.now, book.local["pode1"]
    seen = left + GO_ON_S + 0.2  # 벌어진 것을 처음 보는 틱
    world.bots["pode2"].x -= 0.05
    o.x -= 0.05
    for made, goes in ((left + 0.1, False), (seen + 0.1, True)):
        book.local["pode1"] = replace(local, lmap=replace(local.lmap, at=made))
        m.health.pose_at = seen + 0.1
        assert t._agent_may_follow(m, ep, o, seen if not goes else seen + 0.1) == "" and bool(ep.goal_id) is goes, made


@pytest.mark.parametrize("silent", ["pode1", "pode2"])
def test_a_robot_that_goes_silent_after_the_other_stands_stops_the_pair(silent):
    world, advisor, book = world_of([both(), (None, {})])
    t = world.traffic
    m, ep = t._robots["pode1"], book.eps["pode1"]
    assert world.run_until(lambda: ep.side is not None and ep.side.done and ep.goal_id, 40.0), codes(world)
    r = t._robots[silent].report
    r.last_seen = world.now - t.params.comm_timeout_s - 0.1
    t._agent_pair_acting(m, ep, world.now)
    assert ep.side is None and m.goal is None and "stopped coming" in ep.tried[0]["result"]


def test_the_next_step_of_the_other_robot_is_not_sent_when_the_two_would_come_close(monkeypatch):
    world, advisor, book = world_of([both(), (None, {})])
    t = world.traffic
    ep = book.eps["pode1"]
    assert world.run_until(lambda: ep.side is not None and ep.side.leg_done is not None, 20.0), codes(world)
    sent = len(backs(world, "pode2"))
    at = ep.side.leg_done + GO_ON_S  # 다음 단계를 보낼 수 있는 첫 틱부터 가까워지는 것으로 보인다
    monkeypatch.setattr(t, "_agent_apart", lambda *a: 0.1 if world.now >= at and t._agent_map_since(t._robots["pode2"], ep.side.leg_done or 0.0) else 1.0)
    assert world.run_until(lambda: ep.side is None, 5.0)
    world.step()
    assert len(backs(world, "pode2")) == sent and "would come within" in ep.tried[0]["result"]


@pytest.mark.parametrize("trouble", ["", "a box"])
def test_the_next_step_of_the_other_robot_is_not_sent_when_the_stuck_one_must_stop(trouble, monkeypatch):
    """다른 로봇이 다음 단계를 받을 수 있는 바로 그 틱에 막힌 로봇의 길이 막힌다."""
    world, advisor, book = world_of([both(), (None, {})])
    t, sent = world.traffic, []
    m, o, ep = t._robots["pode1"], t._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: ep.side is not None and ep.side.leg_done is not None and ep.goal_id, 30.0), codes(world)
    now, send = world.now, t._agent_next_leg
    ep.side.leg_done, o.health.pose_at = now - GO_ON_S - 0.01, now
    book.local["pode2"] = replace(book.local["pode2"], lmap=replace(book.local["pode2"].lmap, at=now))
    monkeypatch.setattr(t, "_agent_watch_road", lambda r, ride, at: trouble if r is m else "")
    monkeypatch.setattr(t, "_agent_next_leg", lambda r, ride, at: (sent.append(r.name), send(r, ride, at)))
    t._agent_pair_acting(m, ep, now)
    assert sent == ([] if trouble else ["pode2"]) and (ep.side is None) is bool(trouble)
    assert not trouble or "pode1: stopped on the way: a box" in ep.tried[0]["result"]


def test_when_the_fleet_pauses_nothing_goes_on_without_being_watched():
    world, advisor, book = world_of([both()])
    t = world.traffic
    m, o, ep = t._robots["pode1"], t._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: ep.side is not None and ep.moved and m.goal is None and o.goal is not None, 20.0), codes(world)  # 막힌 로봇은 단계 사이
    t.on_run_mode("PAUSE")
    assert world.run_until(lambda: o.goal is None, 1.0)
    assert world.run_until(lambda: "pode1" not in book.eps, 12.0)
    assert not t._agent_stands_aside(o)


def test_a_robot_that_broke_down_after_the_question_is_not_moved():
    world, advisor, book = world_of([(None, {})])
    t, now = world.traffic, world.now
    m, other = t._robots["pode1"], t._robots["pode2"]
    from fleet_core.traffic.zone.agent_watch import Episode
    ep = book.eps["pode1"] = Episode("pode1", C.PLAN_FAIL, "", now, (m.x, m.y, m.yaw), 0)
    other.report.last_seen = now - t.params.comm_timeout_s - 0.1
    t._agent_apply(m, ep, C.Action(*both()), C.FROM_LLM, now)
    assert other.goal is None and m.goal is None and "nothing moved" in ep.tried[-1]["result"]


def test_the_record_tells_the_steps_and_each_robots_part(tmp_path):
    path = tmp_path / "log.jsonl"
    world, _, _ = world_of([both()], agent_log_path=str(path))
    assert world.run_until(lambda: "AGENT_SOLVED" in codes(world), 90.0)
    first = json.loads(path.read_text(encoding="utf-8").splitlines()[0])
    assert first["chosen"]["args"]["stuck_steps"] == OUT and first["asides"]["pode2"]["near"]["cells"]
    said = [e.detail for e in world.events if e.code == "AGENT_MAKE_WAY" and e.robot == "pode2"]
    assert any(AWAY in s for s in said)
