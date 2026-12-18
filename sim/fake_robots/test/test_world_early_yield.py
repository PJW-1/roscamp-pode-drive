"""닿기 전 양보(early_yield) 흉내: 켜면 앞길 가까이에서 다가오는 상대에게 낮은 쪽(청소 로봇은 늘 낮음)이
닿기 전에 서고(관제에는 wait), 상대가 앞길을 벗어나면(clear) 또는 early_yield_wait_s가 지나면(limit) 다시 간다.
끄면(기본) 사다리는 지금과 같다."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "pode" / "pode_fsm"))

from fleet_core.common.commands import MoveCmd  # noqa: E402
from pode_fsm.params import FsmParams  # noqa: E402
from world_helpers import place, quiet_world  # noqa: E402

ON = FsmParams(early_yield=True)
LANE_Y = 0.89  # d2 급행 X_W(0.35) - X_E(1.63)


def east(robot, goal_id, x0, x1):
    return MoveCmd(robot, goal_id, "", x1, LANE_Y, 0.0,
                   path=((x0, LANE_Y, 0.0), (x1, LANE_Y, 0.0)))


def west(robot, goal_id, x0, x1):
    return MoveCmd(robot, goal_id, "", x1, LANE_Y, math.pi,
                   path=((x0, LANE_Y, math.pi), (x1, LANE_Y, math.pi)))


def pair(params=ON, a=0.35, b=1.15):
    world = quiet_world(robots={"pode1": "X_W", "pode2": "X_E"}, local_yield=True,
                        fsm_params=params)
    place(world, "pode1", a, LANE_Y, 0.0)
    place(world, "pode2", b, LANE_Y, math.pi)
    return world


def log(world, robot=None, why=None):
    return [e for e in world.ladder.early_log
            if (robot is None or e[1] == robot) and (why is None or e[3] == why)]


def wait_reports(world, robot):
    return [t for t, args in world.manager.of("on_robot_state", robot)
            if len(args) > 10 and args[4] == "RECOVERING" and args[10] == "wait"]


def gap(world):
    return math.dist(world.robots["pode1"].pose, world.robots["pode2"].pose)


def face_to_face(world):
    world.send(east("pode1", 1, 0.35, 1.63))
    world.send(west("pode2", 2, 1.15, 0.35))


def test_face_to_face_only_the_lower_stops_before_touching():
    world = pair()
    face_to_face(world)
    touch = 2 * world.radius
    gaps = []
    while not log(world, "pode1", "stop") and world.t < 5.0:
        world.step()
        gaps.append(gap(world))
    stop = log(world, "pode1", "stop")
    assert stop and stop[0][2] == "pode2"
    assert min(gaps) > touch + 0.05  # 닿기 전에 선다
    world.run(3.0)
    assert not log(world, "pode2", "stop")
    assert wait_reports(world, "pode1")  # 관제에는 RECOVERING · wait


def test_priority_decides_who_stops():
    world = pair()
    world.traffic.views = {"pode1": {"priority": 5}, "pode2": {"priority": 1}}
    face_to_face(world)
    world.run(3.0)
    assert log(world, "pode2", "stop") and not log(world, "pode1", "stop")


def test_the_cleaner_stops_even_when_names_or_priorities_say_otherwise():
    for views in ({}, {"pode1": {"priority": 3}, "pode2": {"priority": 3}},
                  {"pode1": {"priority": 1}, "pode2": {"priority": 5}}):
        world = pair()
        world.cleaners = frozenset({"pode2"})
        world.traffic.views = views
        face_to_face(world)
        world.run(3.0)
        assert log(world, "pode2", "stop"), views
        assert not log(world, "pode1", "stop"), views


def test_no_stop_for_a_standing_peer():
    world = pair()
    world.send(east("pode1", 1, 0.35, 1.63))  # pode2는 서 있다
    world.run(8.0)
    assert not world.ladder.early_log
    assert world.ladder.early_stood_s == {}


def test_no_stop_for_a_peer_coming_from_behind():
    world = pair(a=0.75, b=0.35)
    world.robots["pode2"].yaw = 0.0
    world.send(east("pode1", 1, 0.75, 1.63))
    world.send(east("pode2", 2, 0.35, 1.63))
    world.robots["pode1"].run.speed *= 0.4  # 앞의 낮은 pode1이 느려 뒤의 pode2가 따라붙는다
    start = gap(world)
    world.run(4.0)
    assert gap(world) < start - 0.1  # 실제로 다가왔다
    assert not log(world, "pode1", "stop")


def test_goes_again_when_the_peer_leaves_the_way():
    world = pair()
    face_to_face(world)
    assert world.run_until(lambda: log(world, "pode1", "stop"), timeout_s=5)
    world.robots["pode2"].removed = True
    stopped_x = world.robots["pode1"].x
    world.run(ON.early_yield_clear_s + 1.0)
    clear = log(world, "pode1", "clear")
    assert clear
    assert clear[0][0] - log(world, "pode1", "stop")[0][0] < ON.early_yield_clear_s + 0.25
    assert world.robots["pode1"].x > stopped_x + 0.05


def test_goes_again_after_the_limit_and_skips_that_peer():
    world = pair(a=0.35, b=0.95)
    world.send(east("pode1", 1, 0.35, 1.63))
    world.send(west("pode2", 2, 0.95, 0.35))
    assert world.run_until(lambda: log(world, "pode1", "stop"), timeout_s=5)
    world.robots["pode2"].run = None  # 상대가 앞길에 선 채 남는다
    world.run(ON.early_yield_wait_s + 0.5)
    limit = log(world, "pode1", "limit")
    assert limit
    assert limit[0][0] - log(world, "pode1", "stop")[0][0] < ON.early_yield_wait_s + 0.15
    world.run(5.0)
    assert len(log(world, "pode1", "stop")) == 1  # 그 상대로는 다시 서지 않는다
    stood = world.ladder.early_stood_s["pode1"]
    assert abs(stood - ON.early_yield_wait_s) < 0.25


def test_going_again_resets_the_stall_clock():
    world = pair(a=0.35, b=0.95)
    world.send(east("pode1", 1, 0.35, 1.63))
    world.send(west("pode2", 2, 0.95, 0.35))
    assert world.run_until(lambda: log(world, "pode1", "limit"), timeout_s=10)
    leaf = world.robots["pode1"].run
    assert leaf.stood <= world.dt + 1e-9 and not leaf.blocked  # 선 5 s가 정체로 셈되지 않는다
    limit_t = log(world, "pode1", "limit")[0][0]
    assert world.run_until(lambda: world.ladder.step_of(world.robots["pode1"]) == "wait",
                           timeout_s=5)
    assert world.t - limit_t >= 1.0 - 1e-9  # 정체 양보는 다시 1 s 서야 시작한다


def test_off_keeps_the_old_ladder_step_for_step():
    def trace(params):
        world = pair(params=params)
        face_to_face(world)
        out = []
        for _ in range(150):
            world.step()
            out.append(tuple((round(r.x, 9), round(r.y, 9)) for r in world.robots.values()))
        reps = [(t, args) for t, args in world.manager.of("on_robot_state")]
        return out, reps, world
    off, off_reps, w_off = trace(FsmParams())
    base, base_reps, _ = trace(None)
    assert off == base and off_reps == base_reps
    assert w_off.ladder.early_log == []
