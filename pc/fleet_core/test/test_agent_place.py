"""에이전트 복구의 위치 확인(agent_place, pose_fit): 보고 자세가 지도와 안 맞으면 고친 뒤에만 원래 길을 보낸다.

LLM은 부르지 않는다(test_agent_watch의 Scripted). 녹화된 local costmap으로 잰 문턱과 검증은
results/2026-12-23/agent_pose_check/README.md에 있고, 여기서는 관제가 그 답을 어떻게 쓰는지를 본다.
"""
import math
import threading

import pytest
from agent_local import disc, fixed_points, local_costmap
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import pose_fit
from fleet_core.agent_recovery.local_map import LocalMap, NearView
from fleet_core.common.commands import MoveCmd, MoveOrderCmd, RobotIsolated, SetPoseCmd
from fleet_core.fleet_map import load_fleet_map
from fleet_core.traffic.mission import POSE_LOST
from test_agent_watch import EXPRESS_BOX, ROBOT_R, Facing, codes, give, on, start

ROUTE = (MoveCmd, MoveOrderCmd)
# 급행 동쪽 끝(J_E)의 상자: 모퉁이가 보여 자세를 확실히 다시 찾는다. 급행 가운데(EXPRESS_BOX)에서는 앞뒤로 비슷한
# 자세가 많아(확실함 0.04) 틀린 것은 알아도 고치지 못한다
CORNER_BOX = (1.7, 0.89, 0.15)
DOCK_EXIT_BOX = (0.45, 0.89, 0.15)  # W 도크에서 뒤로 나오는 구간
BACK = (C.BACK_UP, {"distance_m": 0.08})
STAY = (C.WAIT, {"seconds": 1.0})  # 모퉁이가 보이는 자리에 그대로 선다(후진하면 확실함이 0.10으로 떨어진다)


def chain(a, b) -> tuple:
    """자세 a의 틀에서 본 자세 b를 바깥 틀로."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + b[0] * c - b[1] * s, a[1] + b[0] * s + b[1] * c, math.remainder(a[2] + b[2], math.tau)


def back(a) -> tuple:
    c, s = math.cos(a[2]), math.sin(a[2])
    return -a[0] * c - a[1] * s, a[0] * s - a[1] * c, -a[2]


def apart(a, b) -> tuple:
    return math.dist(a[:2], b[:2]), abs(math.degrees(math.remainder(a[2] - b[2], math.tau)))


class Lost(Facing):
    """로봇은 참 자세가 아니라 off로 옮긴 자세를 보고한다(AMCL이 틀림). SetPoseCmd를 받으면 그 자세가 된다."""
    takes = True

    def __init__(self, **kw):
        self.off = {}  # 이름 -> 참 틀에서 보고 틀로(= map에서 본 odom 자세)
        self.slip_when_stuck = None  # pode1이 막혀 선 순간의 첫 보고부터 이만큼 틀린다
        super().__init__(**kw)

    def true(self, bot) -> tuple:
        return bot.x, bot.y, bot.yaw

    def told(self, bot) -> tuple:
        return chain(self.off.get(bot.name, (0.0, 0.0, 0.0)), self.true(bot))

    def slip(self, name, dx, dy, turn_deg) -> None:
        """보고 자세를 참 자세에서 이만큼 틀리게 한다."""
        bot = self.bots[name]
        wrong = (bot.x + dx, bot.y + dy, bot.yaw + math.radians(turn_deg))
        self.off[name] = chain(wrong, back(self.true(bot)))

    def report(self):
        if self.slip_when_stuck and self.bots["pode1"].stuck:
            self.slip("pode1", *self.slip_when_stuck)
            self.slip_when_stuck = None
        for bot in self.bots.values():
            if bot.name in self.silent:
                continue
            state = self._state(bot)
            seen = self.seen(bot) if state == "BLOCKED" else None
            if seen is not None:
                seen = chain(self.off.get(bot.name, (0.0, 0.0, 0.0)), (*seen, 0.0))[:2]
            self.traffic.on_robot_state(bot.name, *self.told(bot), state, obstacle=seen and (*seen, "unknown"))
        self.feed_local()

    def map_odom(self, bot) -> tuple:
        return self.off.get(bot.name, (0.0, 0.0, 0.0))

    def _apply(self, item):
        super()._apply(item)
        if isinstance(item, SetPoseCmd) and self.takes:
            self.off[item.robot] = chain((item.x, item.y, item.yaw), back(self.true(self.bots[item.robot])))


def blocked_and_wrong(plan, slip=(0.06, 0.03, 45.0), box=CORNER_BOX, **params):
    """상자 앞에 막혀 선 순간, 관제가 맡기 전에 보고 자세가 틀어진다."""
    # 하네스는 막히자마자 BLOCKED를 보고하고 같은 걸음에 관제가 맡는다
    world, call = start(on(**params), Lost)
    advisor = give(world, plan)
    world.obstacles.append(box)
    world.slip_when_stuck = slip
    assert world.run_until(lambda: world.bots["pode1"].stuck, 60.0)
    return world, advisor


def after(world, kinds, mark) -> list:
    """mark 뒤에 pode1에 나간 명령."""
    return [c for c in world.sent(kinds, "pode1")][mark:]


# ---- 맞는 정도와 다시 찾기 ----

@pytest.mark.parametrize("layout", ["v7", "d2"])
def test_the_fit_is_high_at_the_true_pose_and_low_when_it_is_wrong(layout):
    site = load_fleet_map(layout)
    walls = pose_fit.walls_of(site)
    true = (*site.node_pose({"v7": "W_X", "d2": "X_W"}[layout]), 0.4)
    local = local_costmap(true, fixed_points(site))
    good = pose_fit.fit(NearView(LocalMap(local, (0.0, 0.0, 0.0)), true), walls)
    wrong = (true[0] + 0.08, true[1] - 0.04, true[2] + math.radians(45))
    off = chain(wrong, back(true))
    bad = NearView(LocalMap(local, off), wrong)
    assert good > 0.9 and pose_fit.fit(bad, walls) < 0.18
    pose, _ = pose_fit.search(bad, walls)
    far, turn = apart(pose, true)
    assert far < 0.02 and turn < 2.0


def test_an_almost_empty_map_is_unknown():
    site = load_fleet_map("v7")
    near = NearView(LocalMap(local_costmap((1.0, 0.5), disc(1.0, 0.9, 0.01)[:3]), (0.0, 0.0, 0.0)), (1.0, 0.5, 0.0))
    assert pose_fit.fit(near, pose_fit.walls_of(site)) is None
    assert pose_fit.search(near, pose_fit.walls_of(site))[1] == 0.0


def test_carry_moves_a_pose_by_the_same_correction():
    old, new = (1.0, 0.5, 0.0), (1.1, 0.4, math.pi / 2)
    assert pose_fit.carry(old, new, old) == pytest.approx(new)
    assert pose_fit.carry(old, new, (1.2, 0.5, 0.0)) == pytest.approx((1.1, 0.6, math.pi / 2))


# ---- 맡은 때 ----

def test_a_wrong_pose_is_corrected_before_the_first_question():
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 2.0})])
    bot = world.bots["pode1"]
    assert world.run_until(lambda: "AGENT_DECISION" in codes(world), 20.0)
    (cmd,) = world.sent(SetPoseCmd, "pode1")
    far, turn = apart((cmd.x, cmd.y, cmd.yaw), world.true(bot))
    assert far < 0.02 and turn < 2.0
    told = advisor.asked[0]["pose"]
    assert math.dist((told["x"], told["y"]), (bot.x, bot.y)) < 0.02
    assert codes(world).index("AGENT_TRIGGER") < codes(world).index("AGENT_POSE") < codes(world).index("AGENT_DECISION")


def test_a_right_pose_is_left_alone_and_the_question_goes_out_at_once():
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 2.0})], slip=None)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 20.0)
    assert advisor.asked, "the same tick"
    world.run(8.0)
    assert not world.sent(SetPoseCmd) and "AGENT_POSE" not in codes(world)


def test_the_correction_does_not_count_as_having_got_out():
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 1.0})] * 3, slip=(0.28, 0.0, 45.0))
    assert world.run_until(lambda: advisor.asked, 20.0)
    ep = world.traffic._agent_book().eps["pode1"]
    assert math.dist(ep.at[:2], (world.bots["pode1"].x, world.bots["pode1"].y)) < 0.03
    world.run(5.0)
    assert "AGENT_SOLVED" not in codes(world)


# ---- 원래 길을 다시 보내기 전 ----

def slips_while_acting(world, slip=(0.06, 0.03, 45.0)):
    """에이전트의 행동 동안 보고 자세가 틀어진다."""
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 20.0)
    world.slip("pode1", *slip)
    return len(world.sent(ROUTE, "pode1"))


def test_the_route_goes_out_only_after_the_pose_is_corrected():
    world, _ = blocked_and_wrong([STAY], slip=None)
    mark = slips_while_acting(world)
    assert world.run_until(lambda: world.sent(SetPoseCmd, "pode1"), 20.0)
    assert not after(world, ROUTE, mark), "no route with the wrong pose"
    world.obstacles.clear()
    assert world.run_until(lambda: after(world, ROUTE, mark), 10.0)
    assert apart(world.told(world.bots["pode1"]), world.true(world.bots["pode1"]))[0] < 0.02
    assert world.run_until(lambda: "AGENT_SOLVED" in codes(world), 30.0)


def test_a_way_it_cannot_turn_onto_is_not_sent_after_a_correction():
    """고치고 보니 뒤로 나가는 길과 반대쪽을 보고 있다(물러나기는 돌지 않는다)."""
    world, _ = blocked_and_wrong([BACK], slip=None, box=DOCK_EXIT_BOX)
    mark = slips_while_acting(world)
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world), 20.0)
    assert "faces 180 deg away" in next(e.detail for e in world.events if e.code == "AGENT_RETRY")
    assert world.sent(SetPoseCmd, "pode1") and not after(world, ROUTE, mark)


def test_an_unsure_pose_sends_no_route_and_ends_isolated_after_the_tries():
    world, advisor = blocked_and_wrong([BACK] * 3, slip=None, box=EXPRESS_BOX)
    mark = slips_while_acting(world)
    assert world.run_until(lambda: world.traffic._robots["pode1"].health.fault, 90.0)
    m = world.traffic._robots["pode1"]
    assert m.health.fault_reason == POSE_LOST and m.health.pose_doubt
    assert not after(world, ROUTE, mark) and not world.sent(SetPoseCmd)
    assert len(advisor.asked) >= 2, "it may still try small moves that the laser checks"
    assert world.traffic.grants.held_by("pode1"), "keeps what it holds: nobody knows where it stands"
    assert "GOAL_RETRY" not in codes(world), "the rules do not take a robot whose pose is wrong"
    assert not world.traffic._agent_holds(m)
    assert any(isinstance(c, RobotIsolated) and c.reason == POSE_LOST for c in world.sent(RobotIsolated))


def test_a_robot_that_does_not_take_the_pose_gets_no_route():
    world, _ = blocked_and_wrong([STAY] * 3, slip=None)
    world.takes = False
    mark = slips_while_acting(world)
    assert world.run_until(lambda: world.traffic._robots["pode1"].health.fault, 120.0)
    assert not after(world, ROUTE, mark)
    assert 1 <= len(world.sent(SetPoseCmd, "pode1")) <= 2, "it does not ask forever"


def test_no_map_after_the_action_sends_no_route():
    world, advisor = blocked_and_wrong([BACK, (C.WAIT, {"seconds": 1.0})], slip=None)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 20.0)
    mark = len(world.sent(ROUTE, "pode1"))
    world.feed_local = lambda: None
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world), 20.0)
    assert not after(world, ROUTE, mark)


def test_without_a_map_after_its_moves_the_robot_ends_isolated():
    """마지막까지 움직인 뒤의 지도를 못 보면 위치를 모르는 것이다: 룰 복구가 원래 길을 보내지 않게 세운다."""
    world, _ = blocked_and_wrong([BACK] * 3, slip=None)
    mark = slips_while_acting(world)
    world.feed_local = lambda: None
    assert world.run_until(lambda: world.traffic._robots["pode1"].health.fault, 90.0)
    m = world.traffic._robots["pode1"]
    assert m.health.fault_reason == POSE_LOST and not after(world, ROUTE, mark)
    assert "GOAL_RETRY" not in codes(world)


def test_a_zone_it_cannot_take_keeps_the_route_back_in_a_later_try_too(monkeypatch):
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 1.0})] * 2)
    traffic = world.traffic
    monkeypatch.setattr(traffic, "_take_where_it_stands", lambda m: None)
    held = traffic.grants.held_by
    monkeypatch.setattr(traffic.grants, "held_by", lambda name: ("WORK_DOCK",) if name == "pode1" else held(name))
    mark = len(world.sent(ROUTE, "pode1"))
    assert world.run_until(lambda: len(advisor.asked) >= 2, 30.0)
    assert "stands outside the zones" in next(e.detail for e in world.events if e.code == "AGENT_RETRY")
    assert not after(world, ROUTE, mark)


@pytest.mark.parametrize("ends", ["handoff", "hold"])
def test_a_zone_it_cannot_take_keeps_the_rules_away_too(monkeypatch, ends):
    """고친 자리의 구역을 못 쥔 채 끝나면 룰 복구도 거기서 길을 보내지 않게 세운다."""
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 1.0})])  # 두 번째 물음에는 고르지 않는다
    traffic = world.traffic
    monkeypatch.setattr(traffic, "_take_where_it_stands", lambda m: None)
    held = traffic.grants.held_by
    monkeypatch.setattr(traffic.grants, "held_by", lambda name: ("WORK_DOCK",) if name == "pode1" else held(name))
    mark, m = len(world.sent(ROUTE, "pode1")), traffic._robots["pode1"]
    assert world.run_until(lambda: advisor.asked, 20.0)
    m.manual_hold = ends == "hold"
    assert world.run_until(lambda: not traffic._agent_holds(m), 60.0)
    assert m.health.fault_reason == POSE_LOST and not after(world, ROUTE, mark)


def test_a_hold_while_it_relocalizes_waits_for_the_new_pose():
    world, _ = blocked_and_wrong([(C.RELOCALIZE, {})], slip=None, agent_relocalize=True)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 20.0)
    m, ep = world.traffic._robots["pode1"], world.traffic._agent_book().eps["pode1"]
    m.manual_hold = True
    world.run(ep.until - world.now - 0.3)
    assert world.traffic._agent_holds(m) and ep.phase == "acting" and ep.moved
    world.slip("pode1", 0.06, 0.03, 45.0)  # 다시 잡은 자세가 틀렸다
    world.run(10.0)
    fixed = apart(world.told(world.bots["pode1"]), world.true(world.bots["pode1"]))[0] < 0.02
    assert not world.traffic._agent_holds(m) and (fixed or m.health.fault_reason == POSE_LOST)


def test_zero_switches_the_check_off():
    world, _ = blocked_and_wrong([BACK], slip=None, agent_pose_fit=0.0)
    mark = slips_while_acting(world)
    world.run(6.0)
    assert not world.sent(SetPoseCmd)
    assert after(world, ROUTE, mark), "as before: the route goes out from the pose it reports"


# ---- 끼어드는 것 ----

def test_a_pause_while_correcting_lets_the_correction_end_and_moves_nothing():
    world, advisor = blocked_and_wrong([BACK])
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 20.0)
    assert not advisor.asked
    world.traffic._robots["pode1"].manual_hold = True
    mark = len(world.sent(ROUTE, "pode1"))
    world.run(8.0)
    assert apart(world.told(world.bots["pode1"]), world.true(world.bots["pode1"]))[0] < 0.02
    assert not advisor.asked and not after(world, ROUTE, mark)
    assert not world.traffic._robots["pode1"].health.fault


def test_a_robot_lost_while_its_pose_is_known_wrong_is_isolated():
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 8.0})], box=EXPRESS_BOX)
    assert world.run_until(lambda: advisor.asked, 20.0)
    world.silent.add("pode1")
    assert world.run_until(lambda: world.traffic._robots["pode1"].health.fault, 60.0)
    assert world.traffic._robots["pode1"].health.fault_reason == POSE_LOST


def test_a_robot_lost_during_the_agents_move_is_isolated():
    """움직이는 동안 끊기면 자세를 다시 보지 못했다: 돌아와도 원래 길을 보내지 않는다."""
    world, _ = blocked_and_wrong([BACK], slip=None)
    mark = slips_while_acting(world)
    world.silent.add("pode1")
    assert world.run_until(lambda: world.traffic._robots["pode1"].health.fault, 60.0)
    assert world.traffic._robots["pode1"].health.fault_reason == POSE_LOST
    world.silent.clear()
    world.run(10.0)
    assert not after(world, ROUTE, mark)


def test_a_robot_lost_before_the_agent_moved_it_is_left_to_the_rules():
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 8.0})], slip=None)
    assert world.run_until(lambda: advisor.asked, 20.0)
    world.silent.add("pode1")
    assert world.run_until(lambda: not world.traffic._agent_holds(world.traffic._robots["pode1"]), 60.0)
    assert not world.traffic._robots["pode1"].health.fault


def test_isolating_a_robot_that_already_failed_keeps_its_reason():
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 8.0})], box=EXPRESS_BOX)
    assert world.run_until(lambda: advisor.asked, 20.0)
    m = world.traffic._robots["pode1"]
    world.traffic._fail(m, "ROBOT_ERROR")
    world.run(1.0)
    assert m.health.fault_reason == "ROBOT_ERROR" and m.health.pose_doubt


def test_a_corrected_pose_outside_the_held_zones_takes_the_zone_it_stands_in():
    """마당에 서 있는데 급행 안이라고 알던 로봇: 고친 뒤에는 선 구역을 쥐고 새 길을 고른다."""
    world, _ = blocked_and_wrong([BACK], slip=None)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 20.0)
    bot = world.bots["pode1"]
    told = world.told(bot)
    world.obstacles.clear()
    # 실제로는 급행 아래 마당에 있다. 관제는 지나온 것으로 알고 마당을 놓았다
    x, y = told[0], 0.62
    world.traffic.grants.release_zone("pode1", "HALL")
    assert world.site.zone_at(x, y) not in (None, *world.traffic.grants.held_by("pode1"))
    bot.x, bot.y, bot.cmd, bot.points = x, y, None, []
    world.off["pode1"] = chain(told, back(world.true(bot)))
    assert world.run_until(lambda: world.sent(SetPoseCmd, "pode1"), 20.0)
    assert world.run_until(lambda: world.site.zone_at(x, y) in world.traffic.grants.held_by("pode1"), 10.0)


def test_the_search_does_not_hold_up_the_fleet(monkeypatch):
    gate, real = threading.Event(), pose_fit.search

    def slow(near, walls):
        gate.wait(10.0)
        return real(near, walls)
    monkeypatch.setattr(pose_fit, "search", slow)
    world, advisor = blocked_and_wrong([BACK], agent_sync=False)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 20.0)
    before = world.now
    world.run(1.0)
    assert world.now > before and not world.sent(SetPoseCmd), "ticks go on while the pose is searched"
    gate.set()
    world.traffic._agent_book().eps["pode1"].check.job.result(10.0)
    assert world.run_until(lambda: world.sent(SetPoseCmd, "pode1"), 5.0)
    world.traffic.close_agent()


def test_a_search_that_does_not_end_is_given_up_and_a_dropped_one_is_cancelled(monkeypatch):
    gate, begun = threading.Event(), []

    def stuck(near, walls):
        begun.append(near)
        gate.wait(20.0)
        return (0.0, 0.0, 0.0), 0.0
    monkeypatch.setattr(pose_fit, "search", stuck)
    world, _ = blocked_and_wrong([BACK], agent_sync=False)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 20.0)
    job = world.traffic._agent_book().eps["pode1"].check.job
    waiting = world.traffic._agent_book().finder.submit(stuck, None, None)  # 뒤에 줄 선 다른 로봇의 찾기
    world.traffic._agent_book().eps["pode1"].check.job = waiting
    world.silent.add("pode1")
    assert world.run_until(lambda: world.traffic._robots["pode1"].health.fault, 60.0)
    assert waiting.cancelled() and not job.cancelled() and len(begun) == 1
    gate.set()
    world.traffic.close_agent()


def test_a_search_over_its_time_counts_as_not_found(monkeypatch):
    gate = threading.Event()
    monkeypatch.setattr(pose_fit, "search", lambda near, walls: gate.wait(20.0))
    world, _ = blocked_and_wrong([BACK], agent_sync=False)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 20.0)
    assert world.run_until(lambda: "AGENT_POSE" in codes(world), 15.0)
    assert "did not end" in next(e.detail for e in world.events if e.code == "AGENT_POSE")
    gate.set()
    world.traffic.close_agent()


def test_a_broken_search_counts_as_not_found(monkeypatch):
    def broken(near, walls):
        raise ValueError("no walls")
    monkeypatch.setattr(pose_fit, "search", broken)
    world, advisor = blocked_and_wrong([(C.WAIT, {"seconds": 8.0})])
    assert world.run_until(lambda: advisor.asked, 20.0)
    assert world.traffic._agent_book().eps["pode1"].lost and not world.sent(SetPoseCmd)


def test_a_box_beside_the_robot_does_not_make_a_right_pose_look_wrong():
    world, _ = blocked_and_wrong([(C.WAIT, {"seconds": 2.0})], slip=None)
    world.obstacles.append((0.72, 0.62, 0.10 + ROBOT_R))
    world.run(6.0)
    assert "AGENT_TRIGGER" in codes(world) and not world.sent(SetPoseCmd)
