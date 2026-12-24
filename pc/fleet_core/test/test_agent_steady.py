"""물을 때의 둘레가 지도 한 장에 흔들리지 않는가, 직전에 거절된 답과 뒤의 로봇을 모델에 알려 주는가(12-25 두 대 장면에서 못 푼 까닭 셋).

local costmap은 서 있는 로봇에게도 한 칸씩 달리 온다. 한 장만 보고 "검사를 통과했다"고 준 보기가 움직이기 직전의 다음 장에서 거절되어
답 24개 가운데 8개가 없어졌다(results/2026-12-24/two_pode 5절)."""
import json
import math
from dataclasses import replace

import numpy as np
import pytest
from agent_local import local_costmap
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import prompts
from fleet_core.agent_recovery.geometry import DIRS
from fleet_core.agent_recovery.local_map import LOOK_M, LocalMap, NearView, SteadyView
from fleet_core.agent_recovery.view import snapshot
from fleet_core.common.commands import RetreatCmd
from fleet_core.traffic.zone.agent_watch import STEADY_MAPS, STEADY_S
from test_agent_aside import A, scene, two_robots
from test_agent_local_map import BOX_R, REAR_M, Boxed, box_behind, near_of
from test_agent_watch import EXPRESS_BOX, Facing, codes, give, on, start

POSE = (1.0, 0.30, 0.0)


def view(*gaps):
    """뒤 상자까지의 틈이 장마다 다른 지도들(None이면 상자가 안 찍힌 장). 첫째가 가장 새 것."""
    return SteadyView([near_of(POSE, None if g is None else box_behind(POSE, g)) for g in gaps])


# ---- 여러 장으로 본 둘레 ----
def test_a_move_must_pass_on_every_map_and_a_distance_is_the_shortest():
    clear, seen = view(None, None), view(None, 0.08)
    assert clear.back(0.08) == "" and clear.sweep([(-0.08, 0.0, 0.0)]) == ""
    assert seen.back(0.08) and seen.sweep([(-0.08, 0.0, 0.0)]) and seen.back(0.03) == ""
    assert clear.go(1.3, 0.30) == "" and seen.go(1.3, 0.30) == ""  # 앞은 어느 장에서도 비었다
    assert seen.clearance()["back"] == near_of(POSE, box_behind(POSE, 0.08)).clearance()["back"] < clear.clearance()["back"]
    assert seen.around()["back"] < 0.09 and seen.around()["front"] == clear.around()["front"]
    assert seen.turn_room() == view(0.08).turn_room() < clear.turn_room()


def test_seen_from_another_pose_it_still_asks_every_map():
    seen = view(None, 0.08).at((1.05, 0.30, 0.0))
    assert isinstance(seen, SteadyView) and seen.pose == (1.05, 0.30, 0.0)
    assert seen.back(0.08) == "" and seen.back(0.12)


def test_one_unknown_map_makes_it_unknown():
    far = NearView(LocalMap(local_costmap((1.95, 0.30), np.zeros((0, 2))), (0.0, 0.0, 0.0)), POSE)
    seen = SteadyView([near_of(POSE), far])
    assert seen.turn_room() is None and set(seen.around().values()) == {None} and "unknown" in seen.back(0.08)


# ---- 관제 안에서 ----
class Flickering(Facing):
    """pode1의 뒤 상자가 ghost가 참인 장에만 찍힌다."""
    ghost = staticmethod(lambda n: False)
    gap = 0.05

    def feed_local(self):
        self.n = getattr(self, "n", 0) + 1
        super().feed_local()

    def local_bodies(self, bot):
        extra = [(bot.x - REAR_M - self.gap - BOX_R, bot.y, BOX_R)] if bot.name == "pode1" and self.ghost(self.n) else []
        return super().local_bodies(bot) + extra


def asked(plan, ghost, **kw):
    world, _ = start(on(**kw), world_type=Flickering)
    world.ghost = ghost
    advisor = give(world, plan)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: advisor.asked, 120.0)
    return world, advisor


def test_the_question_only_offers_and_takes_what_passes_on_the_last_maps():
    back = (C.BACK_UP, {"distance_m": 0.10})
    world, advisor = asked([back], lambda n: False)
    assert "AGENT_ACT" in codes(world) or world.run_until(lambda: "AGENT_ACT" in codes(world), 5.0)
    assert any(m["steps"] == "back 0.15" for m in advisor.asked[0]["moves"])
    world, advisor = asked([back], lambda n: n % 3 == 0)
    assert not any(m["steps"].startswith("back 0.1") for m in advisor.asked[0]["moves"])
    assert world.run_until(lambda: C.EV_REFUSED in codes(world), 5.0) and not world.sent(RetreatCmd, "pode1")


def standing(world):
    t = world.traffic
    return t._agent_standing_maps(t._robots["pode1"], world.now)


def waits(**kw):
    """에이전트가 2초 기다리게 한 사이: 선 자리의 지도가 다 모였다."""
    world, advisor = asked([(C.WAIT, {"seconds": 2.0})], lambda n: False, **kw)
    assert world.run_until(lambda: len(standing(world)) == STEADY_MAPS, 2.0)
    return world, advisor


def test_only_maps_from_while_the_robots_stood_there_count():
    world, _ = waits()
    t = world.traffic
    m, o = t._robots["pode1"], t._robots["pode2"]
    assert len(standing(world)) == STEADY_MAPS and standing(world)[0] is t._agent_book().local["pode1"]
    m.x += 0.05
    assert not standing(world)
    m.x -= 0.05
    o.x, o.y = m.x - 0.40, m.y  # 다른 로봇이 곁으로 왔다: 앞의 지도에는 그 로봇이 없다
    assert not standing(world)
    t.agent_local_map("pode1", t._agent_book().local["pode1"].lmap, (0.0, 0.0, 0.0))
    assert len(standing(world)) == 1
    o.yaw += 0.5  # 곁에서 돌기만 해도 몸이 놓인 자리가 달라진다
    assert not standing(world)
    o.yaw -= 0.5
    o.placed = False  # 자리를 모르게 되었다
    assert not standing(world)
    o.placed = True
    o.x, o.y = m.x - 5.0, m.y
    t.agent_local_map("pode1", t._agent_book().local["pode1"].lmap, (0.0, 0.0, 0.0))
    o.x -= 0.5  # 멀리서 움직이는 로봇은 둘레를 바꾸지 않는다
    assert len(standing(world)) == 1
    assert not t._agent_standing_maps(m, world.now + STEADY_S + 0.1)  # 오래된 것은 세지 않는다


def test_old_maps_are_laid_on_the_pose_the_robot_believes_now():
    """odom 틀의 칸은 그대로인데 AMCL이 map -> odom을 옮겼다: 앞의 지도도 지금 것으로 놓는다."""
    world, _ = waits()
    t = world.traffic
    m = t._robots["pode1"]
    old = t._agent_near(m, world.now)
    m.x += 0.03
    t.agent_local_map("pode1", old.local.lmap, (0.03, 0.0, 0.0))
    seen = t._agent_near(m, world.now, steady=True)
    assert len(seen.views) == STEADY_MAPS
    assert all(np.allclose(np.sort(v.cells, axis=0), np.sort(old.cells, axis=0), atol=1e-9) for v in seen.views)


def test_the_first_question_does_not_wait_but_the_next_one_waits_for_new_maps():
    """BLOCKED를 보고하면 바로 묻는다(사용자 지시). 움직인 뒤에는 선 자리의 지도가 모인 뒤에 묻는다."""
    world, advisor = asked([(C.BACK_UP, {"distance_m": 0.05}), (C.WAIT, {"seconds": 2.0})], lambda n: False)
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world), 60.0)
    assert world.run_until(lambda: len(advisor.asked) == 2, STEADY_S + 5.0)
    assert len(standing(world)) == STEADY_MAPS
    seen = world.traffic._agent_book().eps["pode1"].gate.frame.near
    assert isinstance(seen, SteadyView) and len(seen.views) == STEADY_MAPS


def test_waiting_for_maps_ends_even_when_they_stop_coming(monkeypatch):
    world, advisor = asked([(C.BACK_UP, {"distance_m": 0.05}), (C.WAIT, {"seconds": 2.0})], lambda n: False)
    monkeypatch.setattr("fleet_core.traffic.zone.agent_watch.STEADY_MAPS", 10_000)
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world), 60.0)
    assert world.run_until(lambda: len(advisor.asked) == 2, STEADY_S + 5.0)


def retrying():
    """무엇을 해 본 뒤 막 멈춰서 다시 물으려는 때: 선 자리의 지도가 아직 하나도 없다."""
    world, advisor = asked([(C.WAIT, {"seconds": 2.0})] * 2, lambda n: False)
    t = world.traffic
    m, ep = t._robots["pode1"], t._agent_book().eps["pode1"]
    ep.tried.append({"tool": C.BACK_UP, "args": {"distance_m": 0.05}, "result": "test", "solved": False, "method": "test", "source": C.FROM_LLM})
    t._agent_book().maps["pode1"].clear()
    assert len(advisor.asked) == 1
    return world, advisor, t, m, ep


def test_with_no_map_from_where_it_stands_it_waits_for_them():
    """가던 중의 지도로 묻지 않는다."""
    world, advisor, t, m, ep = retrying()
    t._agent_ask(m, ep, world.now)
    assert len(advisor.asked) == 1 and ep.gather is not None
    begun = world.now
    assert world.run_until(lambda: len(advisor.asked) == 2, STEADY_S + 0.5)  # 이 세계의 지도는 초당 10장이다
    assert world.now - begun >= 0.5 and len(ep.gate.frame.near.views) == STEADY_MAPS


def test_when_no_map_comes_at_all_it_does_not_wait():
    world, advisor, t, m, ep = retrying()
    t._agent_book().local.clear()
    t._agent_ask(m, ep, world.now)
    assert len(advisor.asked) == 2 and ep.gather is None


def test_a_pause_while_it_gathers_maps_does_not_forget_a_living_goal(monkeypatch):
    """원래 goal이 살아 있으면 PAUSE가 풀린 뒤 이어서 묻는다. 묻고 답을 기다리는 동안과 같다."""
    world, advisor, t, m, ep = retrying()
    t._agent_ask(m, ep, world.now)
    goal, m.goal = m.goal, object()
    monkeypatch.setattr(type(t), "running", False)
    t._agent_poll(m, ep, world.now + STEADY_S + 0.1)
    assert t._agent_book().eps.get("pode1") is ep and len(advisor.asked) == 1
    monkeypatch.setattr(type(t), "running", True)
    m.goal = goal
    t._agent_poll(m, ep, world.now + STEADY_S + 0.2)
    assert len(advisor.asked) == 2


def test_the_robot_is_told_to_go_by_the_newest_map_alone():
    """움직이기 직전의 검사는 전과 같다: 방금 온 지도 한 장."""
    world, _ = asked([(C.WAIT, {"seconds": 2.0})], lambda n: False)
    t = world.traffic
    m, ep = t._robots["pode1"], t._agent_book().eps["pode1"]
    assert isinstance(t._agent_frame(m, ep, world.now).near, NearView)


def test_the_record_keeps_every_map_the_answer_was_checked_on(tmp_path):
    path = tmp_path / "log.jsonl"
    world, advisor = asked([(C.BACK_UP, {"distance_m": 0.05}), (C.WAIT, {"seconds": 2.0})], lambda n: False, agent_log_path=str(path))
    assert world.run_until(lambda: len(advisor.asked) == 2, 60.0) and world.run_until(lambda: "wait" in path.read_text(encoding="utf-8"), 5.0)
    last = [r for r in map(json.loads, path.read_text(encoding="utf-8").splitlines()) if r["what"] == "decision"][-1]
    assert last["near"]["cells"] and len(last["older"]) == STEADY_MAPS - 1 and last["older"][0]["at"] < last["near"]["at"]


# ---- 직전에 거절된 답 ----
def test_an_answer_refused_just_before_it_moves_is_told_in_the_next_question():
    world, _ = start(on(), world_type=Boxed)
    advisor = give(world, [(C.BACK_UP, {"distance_m": 0.06}), (C.WAIT, {"seconds": 2.0})], latency=2.0)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    bot = world.bots["pode1"]
    world.late_box = (bot.x - REAR_M - 0.034 - BOX_R, bot.y, BOX_R)
    assert world.run_until(lambda: len(advisor.asked) == 2, 15.0)
    told, = advisor.asked[1]["tried"]
    assert told["tool"] == C.BACK_UP and told["args"] == {"distance_m": 0.06} and told["solved"] is False
    assert "nothing moved" in told["result"] and "touch" in told["result"]
    ep = world.traffic._agent_book().eps["pode1"]
    assert ep.tries == 1 and not world.sent(RetreatCmd, "pode1")
    assert not world.traffic._agent_book().memory.records  # 움직이지 않은 것은 실패한 방법으로 기억하지 않는다


# ---- 뒤의 로봇 ----
def test_the_room_behind_ends_at_the_body_of_another_robot():
    """B의 몸이 A가 물러날 폭과 1.7 cm 겹치는데, 가운데에서 쏜 선은 지나쳐 "0.88 m 비었음"이라고 했다(12-24 C5 · C6)."""
    f = scene((A[0], A[1] + 0.014, 0.0))
    f = replace(f, near=near_of(f.pose))  # B가 지도에 몇 칸만 찍히는 것보다 심하게: 하나도 안 찍힌다
    snap = snapshot(f)
    assert snap["clearance_m"]["back"] == pytest.approx(0.44, abs=0.01)  # 두 몸의 깎인 모서리끼리 만난다(코와 꼬리 사이는 0.41 m)
    assert min(snap["around_m"].values()) == pytest.approx(0.41, abs=0.02)
    aside = snapshot(replace(f, others=tuple(replace(o, y=0.51) for o in f.others)))
    assert aside["clearance_m"]["back"] > 0.6  # 비켜 서면 뒤가 빈다


@pytest.mark.parametrize("k, name", [(k, DIRS[k]) for k in range(0, 8, 2)])
def test_a_robot_on_any_side_shortens_that_side_only(k, name):
    pose = (1.0, 0.30, 0.6)
    a = pose[2] + k * math.pi / 4
    near = near_of(pose)
    other = (pose[0] + 0.40 * math.cos(a), pose[1] + 0.40 * math.sin(a), a + 1.0)
    got, clear = near.clearance([other]), near.clearance()
    assert got[name] < 0.36 and {n for n in got if got[n] < clear[n]} == {name}
    assert near.around([other])[name] < 0.36
    assert SteadyView([near, near]).clearance([other]) == got and SteadyView([near]).around([other]) == near.around([other])


def test_a_robot_as_close_as_3_cm_reads_zero():
    near = near_of(POSE)
    behind = (POSE[0] - REAR_M - 0.02 - 0.04, POSE[1], 0.0)
    assert near.clearance([behind])["back"] == 0.0 and near.around([behind])["back"] == 0.0
    assert near.clearance()["front"] <= LOOK_M


def test_the_prompt_says_that_the_room_counts_the_other_robots():
    assert "other robots" in prompts.SYSTEM_PROMPT.split("clearance_m (")[1].split(";")[0]


def test_the_scene_of_two_robots_offers_no_way_out_in_words():
    """기대하는 풀이를 답으로 적지 않는다(사용자 지시 12-24): 상태에는 B의 자리와 거리만 있다."""
    world, advisor, _ = two_robots([(None, {})])
    assert world.run_until(lambda: advisor.asked, 10.0)
    words = json.dumps({k: v for k, v in advisor.asked[0].items() if k not in ("robot", "others", "blockers")}).lower()
    assert "make_way" not in words and "pode2" not in words
