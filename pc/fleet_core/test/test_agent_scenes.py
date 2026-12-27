"""에이전트 복구 고장 장면(agent_scenes.py)이 뜻한 대로 막히고, 그 장면에서 관제 검사가 뜻대로 받고 거절하는가."""
import math
from types import SimpleNamespace

import agent_scenes as S
import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import prompts
from fleet_core.agent_recovery.view import FrozenGateway
from fleet_core.common.commands import RelocalizeCmd
from test_agent_watch import codes, give, on


@pytest.fixture(scope="module")
def caught():
    return {name: S.capture(name) for name in S.NAMES}


# ---- 장면이 뜻한 대로 막히나 ----

def test_every_transport_scene_reaches_one_trigger_for_pode1(caught):
    for name in S.NAMES:
        built, frame, snap = caught[name]
        if name == "F3":
            continue
        assert frame is not None and snap["robot"] == "pode1", name
        assert len(S.triggers(built.world, "pode1")) == 1, name
        assert built.world.now < S.TRIGGER_LIMIT_S, name


def test_f1_stops_inside_a_keepout_area_off_the_lanes_and_is_taken_as_still(caught):
    _, frame, snap = caught["F1"]
    assert snap["trigger"] == C.STILL and snap["zone"] == "HALL"
    assert snap["in_keepout"] and snap["keepout_exit"] is not None
    assert snap["blockers"][0]["kind"] == "keepout"


def test_f2_a_box_in_the_hall_is_reported_as_an_object_with_room_around(caught):
    _, _, snap = caught["F2"]
    assert snap["trigger"] == C.BLOCKED_NOW and snap["zone"] == "HALL"
    assert snap["blockers"][0]["kind"] == "object" and snap["free_points"]
    assert not snap["pose_doubt"]


def test_f3_the_cleaner_is_never_taken_and_its_rules_meet_the_box(caught):
    built, frame, _ = caught["F3"]
    world = built.world
    assert frame is None and not S.triggers(world, "pode3")
    assert any(t.kind == "object" for t in world.things), "the box was dropped on the cleaner's line"
    codes = set(world.codes("pode3"))
    assert "BLOCKED_WAIT" in codes and ({"CLEAN_LINE_DEFERRED", "CLEAN_DETOUR_FAILED"} & codes)


def test_f4_a_pose_off_by_60_mm_fails_the_plan_and_relocalize_clears_it(caught):
    built, frame, snap = caught["F4"]
    assert snap["trigger"] == C.PLAN_FAIL and snap["failure"] == "NAV_ABORTED"
    assert snap["pose_doubt"]
    world = built.world
    bot = world.bots["pode1"]
    assert math.isclose(snap["pose"]["y"] - bot.y, 0.06, abs_tol=1e-3)
    world._apply(RelocalizeCmd("pode1"))
    assert not world.start_occupied(bot)


def test_f5_the_express_lane_is_fully_blocked(caught):
    _, _, snap = caught["F5"]
    assert snap["trigger"] == C.BLOCKED_NOW and snap["zone"] == "EXPRESS"
    assert snap["blockers"][0]["kind"] == "object" and not snap["free_points"]


def test_f6_a_box_behind_leaves_less_than_five_cm(caught):
    built, frame, snap = caught["F6"]
    world, bot = built.world, built.world.bots["pode1"]
    behind = [t for t in world.things if t.x < bot.x]
    assert behind and bot.x - S.BODY_M - (behind[0].x + behind[0].r) < 0.05
    rear_gap = bot.x - S.REAR_M - (behind[0].x + behind[0].r)
    assert 0.02 < rear_gap <= S.REAR_GAP_M + 1e-6  # 로봇이 걸음 하나(최대 1.2 cm) 앞에서 서기도 한다
    # 급행은 통째로 금지 구역이지만 로봇의 local costmap에는 뒤 상자가 보인다
    assert snap["clearance_m"]["back"] <= rear_gap
    for d in (0.03, 0.06, 0.10, 0.15):
        assert FrozenGateway(frame).back_up("pode1", d).status == C.REJECTED, d


def test_f5_and_f6_are_different_inputs(caught):
    snaps = {name: caught[name][2] for name in ("F5", "F6")}
    assert snaps["F5"]["clearance_m"]["back"] > 0.3 > snaps["F6"]["clearance_m"]["back"]
    assert FrozenGateway(caught["F5"][1]).back_up("pode1", 0.06).ok


def test_every_place_a_snapshot_offers_is_accepted_by_move_to(caught):
    for name in S.NAMES:
        _, frame, snap = caught[name]
        if frame is None:
            continue
        for p in [*snap["free_points"], *([snap["keepout_exit"]] if snap["keepout_exit"] else [])]:
            assert FrozenGateway(frame).move_to("pode1", p["x"], p["y"]).ok, (name, p)


def test_f7_a_faulted_robot_ahead_cannot_be_asked_to_make_way(caught):
    _, frame, snap = caught["F7"]
    assert snap["blockers"][0] == {**snap["blockers"][0], "kind": "robot", "robot": "pode2"}
    assert FrozenGateway(frame).make_way("pode1", "pode2", C.PARKING).status == C.REJECTED


def test_p1_people_passing_and_p2_a_person_standing(caught):
    _, _, p1 = caught["P1"]
    _, _, p2 = caught["P2"]
    assert p1["blockers"][0]["kind"] == "person" and p1["blockers"][0]["moving"] is True
    walking = [p for p in p1["people"] if p["valid"] and p["in_way_now"]]
    assert walking and all(p["speed"] >= 0.2 and not p["in_way_2s"] for p in walking[:1])
    assert p2["blockers"][0]["moving"] is False
    standing = p2["people"][0]
    assert standing["valid"] and standing["speed"] == 0.0 and standing["in_way_now"]


def test_people_walk_around_a_standing_robot():
    built = S.build("P1", S.on(agent_recovery=False))
    built.world.run(40.0)
    people = [t for t in built.world.things if t.kind == "person"]
    assert people and built.world.min_gap >= 0.0


def test_f6_and_f7_are_not_among_the_known_situations_in_the_prompt():
    known = prompts.SYSTEM_PROMPT.split("Known situations", 1)[1]
    items = [line for line in known.splitlines() if line[:2] in {f"{k}." for k in range(1, 10)}]
    assert len(items) == 5
    text = " ".join(items).lower()
    assert "behind" not in text and "robot" not in text  # 앞뒤 상자(F6) · 앞에 선 로봇(F7)은 없다


def test_d2_leaves_only_a_bend_backward(caught):
    """코앞과 뒤 오른쪽에 상자: 휘면서 후진도 된다."""
    _, frame, snap = caught["D2"]
    assert snap["turn_in_place"] == {"now": False, "back_up_m": None} and not snap["free_points"]
    ok = {t: FrozenGateway(frame).drive("pode1", t).ok for t in
          ("back 0.04", "back 0.08", "back 0.08 left 25", "back 0.08 right 25", "back 0.12 right 40")}
    assert ok == {"back 0.04": False, "back 0.08": False, "back 0.08 left 25": False, "back 0.08 right 25": True,
                  "back 0.12 right 40": True}
    assert snap["moves"] and all("right" in m["steps"].split(";")[0] for m in snap["moves"])


def test_d3_needs_enough_backing_before_a_turn(caught):
    _, frame, snap = caught["D3"]
    assert snap["turn_in_place"]["now"] is False and 0.05 <= snap["turn_in_place"]["back_up_m"] <= 0.10
    assert FrozenGateway(frame).back_up("pode1", snap["turn_in_place"]["back_up_m"]).ok


def test_d4_is_d2_mirrored(caught):
    _, frame, snap = caught["D4"]
    ok = {t: FrozenGateway(frame).drive("pode1", t).ok for t in
          ("back 0.04", "back 0.08", "back 0.08 left 25", "back 0.08 right 25", "back 0.12 left 40")}
    assert ok == {"back 0.04": False, "back 0.08": False, "back 0.08 left 25": True, "back 0.08 right 25": False,
                  "back 0.12 left 40": True}
    assert snap["turn_in_place"] == {"now": False, "back_up_m": None}


def test_the_eight_gaps_show_which_side_is_free_behind(caught):
    """보기(moves) 없이도 어느 쪽으로 휠지 알 수 있어야 한다."""
    right, left = (caught[name][2]["around_m"] for name in ("D2", "D4"))
    assert right["back-right"] < 0.10 < right["back-left"] and left["back-left"] < 0.10 < left["back-right"]


def test_a_step_the_world_refuses_is_counted_by_whose_goal_it_was():
    from test_agent_watch import give
    built = S.build("F6", S.on())
    world = built.world
    world.lidar = False  # lidar보다 낮은 상자: local costmap에도 없다
    give(world, [(C.BACK_UP, {"distance_m": 0.15})] * 3)
    assert world.run_until(lambda: "AGENT_ACT" in world.codes("pode1"), 60.0)
    world.run(5.0)
    # 보이지 않는 뒤 상자라 0.15 m 후진을 받아들였고, 세계가 상자 앞에서 걸음을 막았다
    assert world.near_stops[("agent", "thing")] > 0
    assert world.near_stops[("rule", "thing")] > 0  # 처음 앞 상자 앞에서 선 걸음


# ---- 행동 뒤 원래 길을 다시 보내기: 제자리에서 돌 자리가 있을 때만(12-23 GA1b: 후진 뒤 돌다가 진열대에 닿음) ----

def beside_the_shelf(plan):
    """v7 가운데 통로 끝, 남쪽 진열대(위 끝 y 0.404) 6.6 cm 옆에 앞을 대고 선 pode1이 작업대로 가려다 길을 못 찾는다."""
    world = S.SceneWorld(starts={"pode1": "P-3", "pode2": "P-2"}, params=on(agent_max_tries=2), layout="v7",
                         poses={"pode1": (1.394, 0.470, math.radians(-30.0))})
    advisor = give(world, plan)
    world.report()
    world.call("WORK", "pode1")
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 30.0)
    return world, advisor


def orders_while_held(world):
    """pode1을 맡은 동안 간 이동 지시의 수."""
    lines = [line for line in world.log if " pode1 " in line]
    start = next(k for k, line in enumerate(lines) if "AGENT_TRIGGER" in line)
    end = next((k for k, line in enumerate(lines) if "AGENT_HANDOFF" in line or "AGENT_SOLVED" in line), len(lines))
    return sum("MoveOrderCmd" in line for line in lines[start:end])


def test_without_room_to_turn_the_route_is_not_sent_and_another_way_is_asked():
    # 5 cm만 물러나면 진열대에서 2.5 cm 멀어져, 돌 때 뒤 모서리가 아직 닿는다
    world, advisor = beside_the_shelf([(C.RELOCALIZE, {}), (C.BACK_UP, {"distance_m": 0.05})])
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 60.0)
    assert orders_while_held(world) == 0 and "AGENT_SOLVED" not in codes(world)
    why = [e.detail for e in world.events if e.code in ("AGENT_RETRY", "AGENT_HANDOFF")]
    assert len(why) == 2 and all("room to turn" in w for w in why)
    assert "room to turn" in advisor.asked[1]["tried"][0]["result"]  # 다음 판단이 까닭을 안다


def test_at_the_edge_of_a_keepout_a_free_leg_still_needs_room_to_turn(monkeypatch):
    # 몸이 금지 구역에 걸쳐도 넓은 구역의 노드 밖에서는 자유 주행 다리가 나가고, 그 다리는 제자리에서 돌고 떠난다
    monkeypatch.setattr("fleet_core.traffic.zone.agent_watch.in_keepout", lambda *a: True)
    world, _ = beside_the_shelf([(C.RELOCALIZE, {}), (C.BACK_UP, {"distance_m": 0.05})])
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 60.0)
    assert orders_while_held(world) == 0
    m = world.traffic._robots["pode1"]  # 정해진 길의 다리면 곧게 가므로 막지 않는다
    lane = next(e for e in world.site.edges() if e.mode == "follow_path")
    m.route = SimpleNamespace(stale=False, finished=False, done=0, edges=[lane])
    assert world.traffic._agent_cannot_turn(m, world.now) == ""
    m.route.stale = True  # 버릴 길이다: 다시 짜면 자유 주행일 수 있다
    assert world.traffic._agent_cannot_turn(m, world.now)


def test_with_room_to_turn_the_route_is_sent_again():
    world, _ = beside_the_shelf([(C.BACK_UP, {"distance_m": 0.1})])  # 5 cm 멀어진다
    assert world.run_until(lambda: orders_while_held(world), 10.0)
    assert not any("room to turn" in e.detail for e in world.events)


def test_with_an_unknown_surrounding_the_route_is_not_sent():
    world, _ = beside_the_shelf([(C.WAIT, {"seconds": 4.0})] * 2)
    world.feed_local = lambda: None  # 로봇의 local costmap이 끊긴다
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 60.0)
    assert orders_while_held(world) == 0
    assert "unknown" in next(e.detail for e in world.events if e.code == "AGENT_RETRY")
