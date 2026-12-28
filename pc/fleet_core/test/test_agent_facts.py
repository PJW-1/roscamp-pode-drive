"""모델에 지금 상황을 숫자로 알려 주고, 후보 움직임을 움직이지 않고 계산만 해 보게 한다(스위치 agent_facts 기본 끔. 사용자 지시 12-28).
알려 주는 것은 곁에 무엇이 얼마나 가까운가 · 검사가 얼마까지 봐주는가 · 왜 거절됐는가다. 어느 쪽으로 몇 cm 움직이라는 답은 없다. 검사는 그대로다."""
import json
import math
import re
from dataclasses import replace

import agent_scenes as S
import numpy as np
import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import drive, facts, local_map, pair, prompts, view
from fleet_core.agent_recovery.view import FrozenGateway, inside_held, snapshot
from fleet_core.common.params import load_params
from test_agent_pair import AWAY, OUT, SHORT, A, B, World, backs, codes, on, scene


def told(**kw):
    return scene(facts=True, **kw)


# ---- 끄면 전과 같다 ----
def test_switched_off_the_prompt_the_tools_and_the_snapshot_are_as_before():
    pytest.importorskip("mcp")
    import asyncio

    from fleet_core.agent_recovery.mcp_tools import build_server

    def tools(**kw):
        return [t.model_dump() for t in asyncio.run(build_server(None, lambda: "pode1", True, **kw).list_tools())]
    assert load_params().agent_facts is False
    assert prompts.system_prompt(True) == prompts.SYSTEM_PROMPT + prompts.PAIR_PROMPT and prompts.system_prompt() == prompts.SYSTEM_PROMPT
    assert tools() == tools(facts=False) == tools(facts=True)[:-1] and tools(facts=True)[-1]["name"] == C.TEST_MOVES not in C.TOOLS
    off, on_ = snapshot(scene()), snapshot(told())
    assert "near_things" not in json.dumps(off) and "what_happened" not in off and "short_m" not in off["turn_in_place"]
    for key in off:  # 켜면 더해질 뿐, 있던 것은 그대로다
        if key == "others":
            assert [{k: v for k, v in o.items() if k != "near_things"} for o in on_[key]] == off[key]
        elif isinstance(off[key], dict):
            assert {k: on_[key][k] for k in off[key]} == off[key]
        else:
            assert on_[key] == off[key]


def test_switched_off_a_rejection_says_what_it_said_before():
    for steps, stuck in ((SHORT[0][:2]), ("back 0.05", OUT)):
        plain, more = (FrozenGateway(f).make_way("pode1", "pode2", C.STEPS, steps, stuck) for f in (scene(), told()))
        assert plain.status == more.status == C.REJECTED and more.detail != plain.detail
        assert more.detail.startswith(plain.detail.split(" (with")[0]) and " cm" in more.detail[len(plain.detail.split(" (with")[0]):]


@pytest.mark.parametrize("bad", [{"agent_recovery": False}, {"agent_by_rule": True}, {"agent_rl_only": True}, {"agent_on_robot": True}])
def test_the_switch_is_only_for_the_model_on_the_fleet_pc(bad):
    p = load_params()
    replace(p, agent_recovery=True, agent_facts=True)
    with pytest.raises(ValueError, match="agent_facts"):
        replace(p, **{"agent_recovery": True, "agent_facts": True, "agent_rl_policy": "store_arena_escape_E1", **bad})


# ---- 알려 주는 것 ----
def test_the_things_around_the_body_are_told_with_their_distance_and_side():
    f = told()
    things = facts.near_things(f)
    assert [t["gap_m"] for t in things] == sorted(t["gap_m"] for t in things)
    shelf = next(t for t in things if t["what"] == facts.SHELF)
    assert "left" in shelf["side"] and 0.0 <= shelf["gap_m"] < shelf["centre_m"] < 0.2
    robot = next(t for t in things if t["what"] == "robot pode2")
    assert "back" in robot["side"] and math.dist(A[:2], B[:2]) - 2 * local_map.BODY_REACH_M <= robot["gap_m"] + 0.01 < 0.35
    for t in (t for t in things if t is not robot):  # 검사와 같은 문턱: 3 cm보다 먼 것은 3 cm까지, 가까운 것은 2 mm까지
        assert t["may_close_m"] == pytest.approx(max(local_map.NEARER_M, t["gap_m"] - local_map.TOUCH_M), abs=0.0011)
    snap = snapshot(f)
    assert snap["near_things"] == things and "near_things" in snap["others"][0]
    assert (snap["turn_in_place"]["short_m"] == 0.0) is view.can_turn(f)
    assert facts.near_things(replace(f, near=None)) is None  # 둘레를 모르면 모른다고 한다


@pytest.mark.parametrize("apart", [0.30, 0.20, 0.186, 0.17, 0.15])
def test_how_near_another_robot_may_come_is_never_more_than_the_check_of_the_circles_allows(apart):
    """로봇끼리는 몸 모양과 함께 중심 사이도 본다. 더 엄한 쪽을 알려 준다: 그만큼 다가가면 통과하고, 원 검사가 막는 것보다 후하지 않다."""
    f = told(b=(A[0] - apart, A[1], 0.0))
    t = next(t for t in facts.near_things(f) if t["what"] == "robot pode2")
    path = [(f.pose[0] - k * t["may_close_m"] / 5, f.pose[1]) for k in range(6)]
    assert f.scene._disc_gap(path[-1]) >= max(min(f.scene._disc_gap(path[0]), 0.02) - 0.005, min(f.scene._disc_gap(path[0]), 0.0)) - 1e-9


def test_a_rejection_because_of_a_person_says_so():
    f = scene(facts=True)
    f = replace(f, scene=type(f.scene)(f.site, f.scene.body_m, [(0.80, 0.709, 0.2)]), near=None)
    said = facts.explain(f, drive.road(drive.parse("back 0.15")[0]))
    assert "of the one of a person" in said and "cm needed" in said, said


def test_a_thing_that_is_only_seen_far_away_does_not_stop_the_question():
    """긴 면이 모두 END_M 밖이어도(큰 진열대) 상태를 만든다."""
    far = facts._told({"name": facts.SHELF, "key": 4, "cells": np.array([(0.2, 1.0), (0.2, -1.0)]), "gap": 0.1, "centre": 0.2, "at": np.array((0.2, 0.0))})
    assert far["centre_m"] == 0.2 and len(far["from"]) == 2


def test_where_the_goal_lies_is_told_from_the_robot():
    assert facts.from_body((1.0, 1.0, math.pi / 2), 1.0, 1.5) == {"ahead_m": 0.5, "left_m": 0.0}
    assert facts.from_body((1.0, 1.0, math.pi / 2), 0.5, 1.0) == {"ahead_m": 0.0, "left_m": 0.5}


def test_a_rejection_for_touching_always_says_what_where_and_by_how_much():
    """까닭은 검사와 같은 자세 · 같은 문턱에서 나온다: 검사가 물체 때문에 거절하면 늘 있고, 통과하면 없다."""
    rng, f, touched, passed = np.random.default_rng(4), told(), 0, 0
    for _ in range(150):
        way = rng.choice(("forward", "back"))
        m = round(float(rng.uniform(0.05, 0.15)) + (0.05 if way == "forward" else 0.0), 2)
        text = f"{way} {m:.2f} {rng.choice(('left', 'right'))} {rng.integers(5, max(6, int(math.degrees(m / drive.BEND_R_M))))}"
        rel = drive.road(drive.parse(text)[0])
        why = drive.check(f, drive.parse(text), inside_held)
        if why == "":
            passed += 1
            assert facts.explain(f, rel) == ""
        elif "the body" in why:
            touched += 1
            assert re.search(r"; (at the start of|\d+ cm into) this step .*(\d cm of |cm closer to )", why), why
            assert drive.check(scene(), drive.parse(text), inside_held) == why.split("; ")[0]
    assert touched > 20 and passed > 5


# ---- 후보를 계산만 해 본다 ----
def test_testing_a_move_gives_the_answer_of_the_real_tools_and_chooses_nothing():
    f = told()
    gate = FrozenGateway(f)
    asked = [{"stuck_steps": OUT, "other_robot": "pode2", "steps": AWAY}, {"stuck_steps": OUT},
             {"stuck_steps": SHORT[0][1], "other_robot": "pode2", "steps": SHORT[0][0]}, {"stuck_steps": "jump"}]
    said = gate.test_moves("pode1", asked).split("\n")
    assert [s[:3] for s in said] == ["1. ", "2. ", "3. ", "4. "]
    room = pair.room_after(f, "pode2", drive.parse(AWAY), drive.parse(OUT), view.turn_room) - view.TURN_ROOM_M
    assert said[0].startswith("1. passes; on the way ") and f"; at the end {math.floor(room * 1000) / 10:.1f} cm to spare" in said[0]
    assert said[1] == f"2. fails: {FrozenGateway(f).drive('pode1', OUT).detail}"
    assert said[2].startswith("3. passes the checks on the way, but") and f"{SHORT[0][2]:.1f} cm short" in said[2]
    assert said[3].startswith("4. fails: cannot read 'jump'")
    assert gate.chosen is None and gate.calls == [] and gate.least_short() is None
    assert gate.make_way("pode1", "pode2", C.STEPS, AWAY, OUT).ok  # 계산해 본 뒤에 고른다


def least(said: str) -> float:
    """계산 도구가 말한 길의 여유(cm)."""
    got = re.search(r"on the way pode1 keeps (\d+\.\d) cm more than needed \(least \d+ cm into step \d", said)
    return float(got[1]) if got else math.nan


def test_a_passing_test_says_how_near_the_way_comes_to_being_stopped():
    """적은 만큼은 길 어디서나 정말 더 남는다: 검사와 같은 자세 · 칸으로 다시 잰다."""
    seen, rng = set(), np.random.default_rng(7)
    for at in (A, (1.110, 0.690, 0.10), (1.140, 0.695, -0.10), (1.120, 0.680, 0.0)):
        f = told(a=at)
        there = pair.stands_at(f, "pode2", pair.end(B, drive.parse(AWAY)))
        for n in (1, 2, 2, 3) * 4:
            text = "; ".join(f"back {rng.uniform(0.05, 0.15):.2f} {rng.choice(('left', 'right'))} {rng.integers(5, 15)}" for _ in range(n))
            said = FrozenGateway(f).test_moves("pode1", [{"stuck_steps": text, "other_robot": "pode2", "steps": AWAY}])
            if "passes" not in said:
                continue
            way, pose = [], (0.0, 0.0, 0.0)
            for leg in drive.parse(text):
                way += [drive.place(pose, q) for q in drive.shape(leg)]
                pose = way[-1]
            spare = least(said) / 100
            for v in facts.views(there.near):
                now = local_map._per_thing(local_map._signed_gap(v._solid, local_map.BODY), v._thing)
                least_gap = np.min([local_map._signed_gap(local_map._turned(v._solid - (x, y), -a), local_map.BODY) for x, y, a in way], axis=0)
                counted = (now >= local_map.TOUCH_M + v.cell_m + local_map.NEARER_M) & (least_gap < now - facts.COMES_M)  # 멀리 있다가 다가오는 것
                gaps = float(least_gap[counted].min(initial=9.0)) - v.cell_m - local_map.TOUCH_M
                assert gaps >= spare - 1e-9, (text, said, gaps)
                seen.add(round(spare, 3)) if gaps < spare + 0.001 else None  # 버림한 값이 이 지도에서 나온 것
    assert len(seen) > 5, seen


def by_the_wall():
    """남쪽 벽과 나란히, 중심이 벽에서 13 cm(원으로는 4.5 cm) 떨어져 선 로봇 하나."""
    f = replace(told(), others=(), near=None, asides={})
    return replace(f, scene=type(f.scene)(f.site, f.scene.body_m, ()), pose=(1.10, f.site.bounds()[1] + 0.13, 0.0))


def spare_of(f, text: str) -> tuple:
    return facts.tightest(drive.stages(f, drive.parse(text)))


def test_the_room_on_the_way_counts_the_check_that_sees_the_body_as_a_circle():
    """검사는 진열대 · 벽을 몸 모양으로도, 원으로도 본다. 더 엄한 쪽을 알려 준다."""
    f = by_the_wall()
    text = "back 0.10 left 20"  # 뒤로 왼쪽으로 휘면 중심이 오른쪽(벽)으로 간다
    path = [drive.place(f.pose, q)[:2] for q in drive.shape(drive.parse(text)[0])]
    least_gap = min(map(f.scene._fixed_gap, path))
    room, said = spare_of(f, text)
    assert least_gap < f.scene._fixed_gap(f.pose[:2]) - 0.001 and room <= least_gap - 0.015 + 1e-9, (room, least_gap, said)
    assert "wall" not in (spare_of(f, "back 0.05") or (0, ""))[1]  # 나란히 가면 벽에는 다가가지 않는다


def test_what_the_robot_leaves_behind_is_not_called_tight():
    """3 cm를 막 벗어난 진열대에서 멀어지는 단계에서는 그 진열대에 걸릴 수 없다."""
    f = told()
    near = [t for t in facts.near_things(f) if t["what"] == facts.SHELF]
    assert near and near[0]["gap_m"] < 0.03
    text = "back 0.15; back 0.10 left 10; back 0.12 left 20; back 0.12"
    for s in drive.stages(f, drive.parse(text)):
        got = facts.tightest([s])
        assert got is None or not got[1].startswith("least 0 cm"), got


def test_a_thing_that_was_near_counts_again_when_the_robot_comes_back_to_it():
    """단계마다 문턱을 다시 잰다: 처음에 3 cm 안이던 것도 멀어졌다가 다시 다가가면 센다."""
    f = told()
    legs = drive.parse("back 0.15 left 25; back 0.15 right 25; back 0.10")
    stages = drive.stages(f, legs)
    assert [n for n, *_ in stages] == [1, 2, 3] and stages[1][1].pose == pytest.approx(pair.end(f.pose, legs[:1]))
    alone = [facts.tightest([s]) for s in stages]
    assert any(a is not None for a in alone)
    assert facts.tightest(stages)[0] == min(a[0] for a in alone if a is not None)


def test_no_robot_and_no_person_is_named_when_there_is_none():
    f = replace(told(), others=(), near=None, asides={})
    f = replace(f, scene=type(f.scene)(f.site, f.scene.body_m, ()))
    got = spare_of(f, "back 0.05")
    assert got is None or "robot or a person" not in got[1]


def test_how_near_a_shelf_or_a_wall_may_come_counts_the_circle_too():
    f = by_the_wall()
    f = replace(f, near=told().near.at(f.pose))
    wall = min((t for t in facts.near_things(f) if t["what"] == facts.WALL), key=lambda t: t["gap_m"])
    path = [(f.pose[0], f.pose[1] - k * wall["may_close_m"] / 5) for k in range(6)]
    assert 0.0 < wall["may_close_m"] < wall["gap_m"] - local_map.TOUCH_M and f.scene.path_ok(path, nearer=local_map.NEARER_M), wall
    assert not f.scene.path_ok([*path, (path[-1][0], path[-1][1] - 0.002)], nearer=local_map.NEARER_M)


def test_the_way_of_the_other_robot_is_told_only_when_it_is_tight():
    f = told()
    said = FrozenGateway(f).test_moves("pode1", [{"other_robot": "pode2", "steps": "back 0.10", "stuck_steps": ""}, {"stuck_steps": "back 0.04"}])
    for line in said.split("\n"):
        for spare in re.findall(r"pode2 keeps (\d+\.\d) cm", line):
            assert float(spare) < 100 * view.LITTLE_M
    assert "pode1 keeps" not in said.split("\n")[0]


def test_a_candidate_may_leave_the_stuck_robot_where_it_is():
    """make_way가 받는 것은 계산도 받는다: 다른 로봇만 움직이는 답."""
    f = told()
    for steps in (AWAY, "back 0.12 right 40; back 0.12 right 40"):
        got = FrozenGateway(f).make_way("pode1", "pode2", C.STEPS, steps)
        for one in ({"other_robot": "pode2", "steps": steps}, {"other_robot": "pode2", "steps": steps, "stuck_steps": ""}):
            said = FrozenGateway(f).test_moves("pode1", [one])
            assert said.startswith("1. passes") is got.ok and (got.ok or got.detail in said), said
    assert "fails: give 1 to" in FrozenGateway(f).test_moves("pode1", [{}])


def test_testing_is_only_for_the_stuck_robot_of_an_open_question():
    gate = FrozenGateway(told())
    one = {"stuck_steps": OUT}
    assert "1 to 4 candidates" in gate.test_moves("pode2", [one]) and "1 to 4 candidates" in gate.test_moves("pode1", [one] * 5) == gate.test_moves("pode1", [])
    gate.close()
    assert gate.test_moves("pode1", [one]) == "this decision is closed"
    assert "only the stuck robot" in FrozenGateway(told(on_=False)).test_moves("pode1", [{"stuck_steps": OUT, "other_robot": "pode2", "steps": AWAY}])


def advised(plan, monkeypatch, **cfg):
    """plan의 (도구, 인자)를 차례로 부르는 모델로 판단 하나."""
    pytest.importorskip("strands")
    from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig, FakeModel
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    left, limits = list(plan), []

    class Planned(FakeModel):
        async def stream(self, messages, tool_specs=None, system_prompt=None, **kwargs):
            limits.append(round(adv._slot.deadline - start, 1))
            tool, args = left.pop(0)
            yield {"messageStart": {"role": "assistant"}}
            yield {"contentBlockStart": {"start": {"toolUse": {"name": tool, "toolUseId": f"t{len(left)}"}}}}
            yield {"contentBlockDelta": {"delta": {"toolUse": {"input": json.dumps(args)}}}}
            yield {"contentBlockStop": {}}
            yield {"messageStop": {"stopReason": "tool_use"}}
            yield {"metadata": {"usage": {"inputTokens": 0, "outputTokens": 0, "totalTokens": 0}, "metrics": {"latencyMs": 0}}}
    import time
    f = told()
    gate = FrozenGateway(f)
    adv = Advisor(AdvisorConfig(pair=True, facts=True, timeout_s=25.0, more_s=15.0, **cfg), gate, None, model=Planned())
    try:
        start = time.monotonic()
        return adv.decide(snapshot(f)), gate, limits
    finally:
        adv.close()


TEST = (C.TEST_MOVES, {"candidates": [{"stuck_steps": OUT, "other_robot": "pode2", "steps": AWAY}]})
BAD, GOOD = ((C.MAKE_WAY, {"other_robot": "pode2", "to": "steps", "steps": s, "stuck_steps": OUT}) for s in ("back 0.05", AWAY))


def test_a_test_does_not_use_up_the_tool_calls_and_the_longest_wait_stays_the_same(monkeypatch):
    d, gate, limits = advised([TEST, TEST, BAD, TEST, BAD, GOOD], monkeypatch)
    assert d.handoff == "" and gate.chosen.args == GOOD[1]
    assert [c[0] for c in gate.calls] == [C.MAKE_WAY] * 3
    # 시한은 전과 같이 두 번까지만 늘어난다: 관제가 기다리는 상한(agent_timeout_s + agent_more_s × 2)을 넘지 않는다
    assert [t - limits[0] for t in limits] == pytest.approx([0.0, 15.0, 30.0, 30.0, 30.0, 30.0], abs=0.2) and limits[0] < 30.0


def test_the_number_of_tests_is_bounded(monkeypatch):
    d, gate, _ = advised([TEST] * (C.TESTS_MAX + 1) + [GOOD], monkeypatch)
    heard = [t["text"] for t in d.talk if t["by"] == "tool"]
    assert d.handoff == "" and ["passes" in t for t in heard[:C.TESTS_MAX + 1]] == [True] * C.TESTS_MAX + [False]
    assert "choose a tool now" in heard[C.TESTS_MAX]


def test_the_fleet_the_model_and_the_test_tool_are_really_connected(monkeypatch):
    """관제 → 일꾼 → advisor → MCP 도구 → 관제 창구까지 진짜 배선으로: 계산해 보고, 통과한 것을 골라, 두 로봇이 움직인다."""
    pytest.importorskip("strands")
    from fleet_core.agent_recovery import advisor
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    left, heard, sent = [TEST, GOOD], [], []

    class Planned(advisor.FakeModel):
        async def stream(self, messages, tool_specs=None, system_prompt=None, **kwargs):
            sent.append((system_prompt, [s["name"] for s in tool_specs], messages[0]["content"]))
            heard.extend(b["toolResult"]["content"][0]["text"] for b in messages[-1]["content"] if "toolResult" in b)
            tool, args = left.pop(0)
            yield {"messageStart": {"role": "assistant"}}
            yield {"contentBlockStart": {"start": {"toolUse": {"name": tool, "toolUseId": f"t{len(left)}"}}}}
            yield {"contentBlockDelta": {"delta": {"toolUse": {"input": json.dumps(args)}}}}
            yield {"contentBlockStop": {}}
            yield {"messageStop": {"stopReason": "tool_use"}}
            yield {"metadata": {"usage": {"inputTokens": 0, "outputTokens": 0, "totalTokens": 0}, "metrics": {"latencyMs": 0}}}
    monkeypatch.setattr(advisor, "FakeModel", Planned)
    world = World(starts={"pode1": "P-3", "pode2": "P-2"}, layout="v7", poses={"pode1": A, "pode2": B}, things=[S.Thing(1.075, 0.509, 0.05), S.Thing(1.280, 0.649, 0.055)],
                  params=on(agent_pair=True, agent_touch=True, agent_facts=True, agent_fake=True, agent_sync=True, agent_max_tries=1, agent_timeout_s=25.0))
    world.traffic.set_basket_check("pode2", True)
    world.report()
    world.call("WORK", "pode1")
    try:
        assert world.run_until(lambda: backs(world, "pode2") and backs(world, "pode1"), 60.0), (heard, world.log[-20:])
    finally:
        world.traffic._agent_book().runner.close()
    assert len(heard) == 1 and heard[0].startswith("1. passes; on the way pode1 keeps "), heard
    prompt, tools, first = sent[0]
    assert prompt == prompts.system_prompt(True, True) and C.TEST_MOVES in tools and "near_things" in json.dumps(first)
    assert codes(world).count(C.EV_DECISION) == 1 and C.EV_REFUSED not in codes(world)


# ---- 답을 알려 주지 않는다 · 적은 숫자가 검사와 같다 ----
def test_what_is_told_is_the_situation_and_the_rules_and_not_which_way_to_go():
    """사용자 지시 12-26 · 12-28: 상황과 검사의 규칙은 적되, 어느 쪽으로 · 몇 cm · 몇 도 움직이면 풀리는지는 적지 않는다."""
    said = prompts.FACTS_PROMPT.lower()
    for steps in (r"(back|forward) 0\.\d", r"(back|forward|turn) (left|right)", r"\d+ deg", r"first (back|go|drive|move)", r"(should|must|better) (back|turn|bend|go)"):
        assert not re.search(steps, said), steps
    more = {k: v for k, v in snapshot(told()).items() if k in ("what_happened", "near_things")}
    assert not re.search(r"(back|forward) 0\.\d|(turn|bend|back|go) (left|right)", json.dumps(more))


def test_the_numbers_in_the_text_are_the_ones_of_the_checks():
    said = " ".join(prompts.FACTS_PROMPT.split())
    turn = 100 * (local_map.BODY_REACH_M + view.TURN_ROOM_M)
    f = told()
    apart = 100 * (f.scene.body_m + f.others[0].body_m + facts.CIRCLE_KEEP_M)
    for text in (f"farther than {100 * local_map.TOUCH_M:.0f} cm", f"at most {100 * local_map.NEARER_M:.1f} cm closer", f"stay {apart:.1f} cm apart",
                 f"within {turn:.1f} cm of the turning centre", f"at least {turn / 100:.2f} there", f"at most {C.TESTS_MAX} tests", f"your {C.MAX_TOOL_CALLS} tool calls"):
        assert text in said, text
