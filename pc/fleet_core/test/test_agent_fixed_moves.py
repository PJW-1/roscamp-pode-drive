"""정해 둔 움직임을 하나씩 검사해 고르는 규칙(agent_by_rule): 에이전트와 같은 길을 쓰고 모델에는 묻지 않는다."""
import math
from dataclasses import replace

import numpy as np
import pytest
from agent_local import disc, fixed_points, local_costmap
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import drive, fixed_moves
from fleet_core.agent_recovery.geometry import Scene
from fleet_core.agent_recovery.local_map import LocalMap, NearView
from fleet_core.agent_recovery.view import TURN_ROOM_M, Frame, FrozenGateway, inside_held
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from test_agent_watch import EXPRESS_BOX, Quiet, codes, on, start

SITE = load_fleet_map("v7")
AT = (1.139, 0.579, 0.0)  # 가운데 통로


def frame(pose=AT, things=()):
    points = np.vstack([fixed_points(SITE), *(disc(*t) for t in things)])
    near = NearView(LocalMap(local_costmap(pose[:2], points), (0.0, 0.0, 0.0)), pose)
    return Frame("pode1", "transport", pose, "HALL", ("HALL",), SITE, Scene(SITE, 0.085), (), C.PLAN_FAIL, near=near)


def test_every_listed_move_is_one_the_robot_can_do():
    written = [drive.write(drive.parse(text)) for text in fixed_moves.MOVES]
    assert len(written) == len(set(written)) >= 60


def test_it_takes_the_first_move_that_passes_and_leaves_room_to_turn():
    assert fixed_moves.pick(frame()) == "back 0.04"
    assert fixed_moves.pick(frame(), {"back 0.04", "back 0.06"}) == "back 0.08"


def test_a_thing_right_behind_makes_it_pick_another_way():
    f = frame(things=[(AT[0] - 0.076 - 0.03 - 0.03, AT[1], 0.03)])
    text = fixed_moves.pick(f)
    assert text and not text.startswith("back")
    legs = drive.parse(text)
    assert not drive.check(f, legs, inside_held)
    end = f.pose
    for leg in legs:
        end = drive.place(end, drive.road(leg)[-1])
    assert drive.standing(f, end).near.turn_room() >= TURN_ROOM_M


def test_no_map_or_no_move_picks_nothing():
    assert fixed_moves.pick(replace(frame(), near=None)) == ""
    ring = [(AT[0] + 0.115 * math.cos(a), AT[1] + 0.115 * math.sin(a), 0.02) for a in np.arange(0, math.tau, 0.3)]
    gate = FrozenGateway(frame(things=ring))
    d = fixed_moves.decide("pode1", gate)
    assert d.handoff == C.NO_ACTION and gate.chosen is None


def test_the_switch_is_off_and_needs_the_recovery_it_changes():
    assert load_params().agent_by_rule is False
    with pytest.raises(ValueError, match="agent_by_rule"):
        replace(load_params(), agent_by_rule=True)


def test_it_runs_through_the_same_steps_without_asking_a_model():
    world, _ = start(on(agent_by_rule=True), Quiet)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 60.0)
    said = next(e.detail for e in world.events if e.code == "AGENT_DECISION")
    assert said.startswith("rule drive ") and "calls 0" in said
    assert world.traffic._agent_book().runner is None or world.traffic._agent_book().runner._advisor is None
    assert not [c for c in codes(world) if c == "AGENT_USAGE"]
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world) or "AGENT_SOLVED" in codes(world), 60.0)


def test_it_does_not_read_or_write_the_memory_of_the_model(tmp_path):
    path = tmp_path / "memory.jsonl"
    world, _ = start(on(agent_by_rule=True, agent_memory_path=str(path)), Quiet)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world) or "AGENT_SOLVED" in codes(world), 200.0)
    assert not path.exists()


def test_a_move_is_not_tried_twice_in_one_episode():
    world, _ = start(on(agent_by_rule=True), Quiet)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 200.0)
    first = codes(world).index("AGENT_HANDOFF")
    acts = [e.detail for e in world.events if e.robot == "pode1"][:first]
    acts = [d for d in acts if d.startswith("rule drive {")]
    assert len(acts) == len(set(acts)) >= 1
