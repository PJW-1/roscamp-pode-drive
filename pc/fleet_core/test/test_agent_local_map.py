"""에이전트의 여유 · 빈 점 · 후진 · 곧은 이동 검사가 로봇의 local costmap을 쓰는가(사용자 지시 12-22 여섯째 1번)."""
import json
import math
from dataclasses import replace

import numpy as np
import pytest
from agent_local import disc, fixed_points, line, local_costmap
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.geometry import Scene
from fleet_core.agent_recovery.local_map import TOUCH_M, LocalMap, NearView
from fleet_core.agent_recovery.memory import action_of, method_of
from fleet_core.agent_recovery.view import Frame, FrozenGateway, move_mode, snapshot
from fleet_core.common.commands import CancelCmd, MoveCmd, RetreatCmd
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.keepout import in_keepout
from fleet_core.manager import FleetManager
from fleet_core.traffic.zone.agent_watch import GO_ON_S, GO_ON_WAIT_S, Episode
from test_agent_watch import EXPRESS_BOX, ROBOT_R, Facing, codes, give, on, start

REAR_M, FRONT_M, HALF_M = 0.076, 0.040, 0.056  # Nav2 발자국 다각형의 뒤 · 앞 · 옆
BOX_R = 0.065
EXPRESS = (1.0, 0.89, 0.0)


def frame(pose, held, points=(), layout="d2", odom=(0.0, 0.0, 0.0), known=True, others=(), with_site=False):
    site = load_fleet_map(layout)
    pts = [np.asarray(p) for p in points]
    if with_site:
        pts.append(fixed_points(site))
    lmap = local_costmap(pose, np.vstack(pts) if pts else np.zeros((0, 2)), odom=odom)
    near = NearView(LocalMap(lmap, odom), pose) if known else None
    return Frame("pode1", "transport", pose, site.zone_at(*pose[:2]) or "", held, site,
                 Scene(site, 0.085, [(o.x, o.y, o.body_m) for o in others]), tuple(others), C.BLOCKED_NOW, near=near)


def near_of(pose, points=None) -> NearView:
    return NearView(LocalMap(local_costmap(pose, np.zeros((0, 2)) if points is None else points), (0.0, 0.0, 0.0)), pose)


def box_behind(pose, gap, r=BOX_R):
    d = REAR_M + gap + r
    return disc(pose[0] - d * math.cos(pose[2]), pose[1] - d * math.sin(pose[2]), r)


# ---- 급행 뒤의 상자 ----

def test_a_box_3_4_cm_behind_on_the_express_rejects_backing_6_cm():
    clear = frame(EXPRESS, ("EXPRESS",), with_site=True)
    assert in_keepout(clear.site, 0.85, 0.89)  # 전역 지도에서는 금지 구역 칸에 묻히던 자리다
    assert FrozenGateway(clear).back_up("pode1", 0.06).ok
    boxed = frame(EXPRESS, ("EXPRESS",), [box_behind(EXPRESS, 0.034)], with_site=True)
    for d in (0.03, 0.06, 0.15):
        result = FrozenGateway(boxed).back_up("pode1", d)
        assert result.status == C.REJECTED, d
    assert snapshot(boxed)["clearance_m"]["back"] <= 0.034


@pytest.mark.parametrize("yaw_odom", [0.0, 0.4, 2.0, -1.2])
def test_the_answer_does_not_depend_on_how_odom_lies_on_the_map(yaw_odom):
    odom = (0.7, -0.4, yaw_odom)
    pose = (1.0, 0.30, 0.6)
    f = frame(pose, ("HALL",), [box_behind(pose, 0.10)], odom=odom)
    back = snapshot(f)["clearance_m"]["back"]
    assert 0.10 - 0.02 <= back <= 0.10
    assert FrozenGateway(f).back_up("pode1", 0.03).ok  # 3 cm 물러나도 5 cm 넘게 남는다
    assert FrozenGateway(f).back_up("pode1", 0.09).status == C.REJECTED


# ---- 모름 ----

def test_without_a_local_map_everything_near_is_unknown_and_moves_are_rejected():
    f = frame((1.0, 0.30, 0.0), ("HALL",), known=False)
    snap = snapshot(f)
    assert snap["clearance_m"] == {"front": None, "back": None, "left": None, "right": None}
    assert snap["free_points"] == []
    for ask in (lambda g: g.back_up("pode1", 0.03), lambda g: g.move_to("pode1", 1.25, 0.30)):
        result = ask(FrozenGateway(f))
        assert result.status == C.REJECTED and "unknown" in result.detail
    assert FrozenGateway(f).wait("pode1", 2.0).ok  # 움직이지 않는 도구는 된다
    inside = frame((0.12, 0.76, 0.0), ("HALL",), known=False)
    assert snapshot(inside)["in_keepout"] and snapshot(inside)["keepout_exit"] is None


def test_a_move_that_leaves_the_map_window_is_unknown():
    pose = (1.0, 0.30, 0.0)
    site = load_fleet_map("d2")
    near = NearView(LocalMap(local_costmap((0.45, 0.30), np.zeros((0, 2))), (0.0, 0.0, 0.0)), pose)  # 창이 x 1.45까지
    f = Frame("pode1", "transport", pose, "HALL", ("HALL",), site, Scene(site, 0.085), (), C.STILL, near=near)
    assert FrozenGateway(f).move_to("pode1", 1.2, 0.30).ok
    beyond = FrozenGateway(f).move_to("pode1", 1.5, 0.30)
    assert beyond.status == C.REJECTED and "unknown" in beyond.detail
    assert snapshot(f)["clearance_m"]["front"] <= 1.45 - 1.0 - FRONT_M


# ---- 3 cm 안은 닿아 있을 수 있다(12-10 실측) ----

def test_something_within_3_cm_counts_as_touching():
    pose = (1.0, 0.30, 0.0)
    f = frame(pose, ("HALL",), [box_behind(pose, 0.025)])
    assert snapshot(f)["clearance_m"]["back"] == 0.0
    assert FrozenGateway(f).back_up("pode1", 0.03).status == C.REJECTED
    assert FrozenGateway(f).move_to("pode1", 1.25, 0.30).ok  # 멀어지는 쪽은 된다


def test_a_wall_close_beside_allows_moving_along_it_but_not_toward_it():
    pose = (1.0, 0.30, 0.0)
    y = 0.30 + HALF_M + 0.02
    wall = line((0.2, y), (1.8, y))
    assert FrozenGateway(frame(pose, ("HALL",), [wall])).back_up("pode1", 0.12).ok
    # 뒤로 갈수록 벽 쪽으로 붙는 자세(왼쪽 뒤가 벽으로 간다)
    tilted = (1.0, 0.30, -math.radians(6))
    assert FrozenGateway(frame(tilted, ("HALL",), [wall])).back_up("pode1", 0.12).status == C.REJECTED
    away = (1.0, 0.30, math.radians(6))
    near = frame(away, ("HALL",), [line((0.2, y + 0.01), (1.8, y + 0.01))])
    assert FrozenGateway(near).back_up("pode1", 0.12).ok


def test_a_corner_of_a_cell_near_the_body_corner_is_not_missed():
    pose = (1.0, 0.30, 0.0)
    f = frame(pose, ("HALL",))
    # 뒤 0.05 m를 물러난 몸의 왼쪽 뒤 모서리에서 45도 바깥의 칸 하나: 중심은 3 cm + 칸 반(3.6 cm)보다 멀지만
    # 칸 모서리는 3 cm 안이다(중심까지만 재던 LethalMap.near의 빈틈)
    lmap = f.near.local.lmap
    rear = (1.0 - 0.05 - 0.071, 0.30 + 0.042)
    centre = (rear[0] - 0.0262, rear[1] + 0.0262)
    assert math.dist(centre, rear) > TOUCH_M + lmap.res / 2
    assert math.dist((centre[0] + lmap.res / 2, centre[1] - lmap.res / 2), rear) < TOUCH_M
    ox, oy = centre[0] - 80.5 * lmap.res, centre[1] - 80.5 * lmap.res  # 그 자리가 (80, 80) 칸의 중심이 되게
    one = replace(lmap, ox=ox, oy=oy, cells=frozenset([80 * lmap.width + 80]))
    g = replace(f, near=NearView(LocalMap(one, (0.0, 0.0, 0.0)), pose))
    assert g.near._cells[0] == pytest.approx((centre[0] - 1.0, centre[1] - 0.30))
    assert FrozenGateway(g).back_up("pode1", 0.05).status == C.REJECTED
    assert FrozenGateway(f).back_up("pode1", 0.05).ok


def test_a_cell_seen_corner_first_is_measured_to_its_corner():
    pose = (1.0, 0.30, math.pi / 4)  # 로봇이 격자에 45도로 서면 칸은 모서리부터 다가온다
    f = frame(pose, ("HALL",))
    lmap = f.near.local.lmap

    def with_cell(past_touch):
        """뒤로 0.05 m 간 뒤끝에서 TOUCH_M + past_touch만큼 떨어진 자리가 칸 중심."""
        d = REAR_M + 0.05 + TOUCH_M + past_touch
        cx, cy = pose[0] - d * math.sqrt(0.5), pose[1] - d * math.sqrt(0.5)
        one = replace(lmap, ox=cx - 80.5 * lmap.res, oy=cy - 80.5 * lmap.res, cells=frozenset([80 * lmap.width + 80]))
        return FrozenGateway(replace(f, near=NearView(LocalMap(one, (0.0, 0.0, 0.0)), pose)))
    assert with_cell(0.6 * lmap.res).back_up("pode1", 0.05).status == C.REJECTED  # 모서리는 3 cm 안이다
    assert with_cell(0.8 * lmap.res).back_up("pode1", 0.05).ok


def test_turning_on_the_spot_counts_the_rear_corners():
    pose = (1.0, 0.30, 0.0)
    post = disc(1.0 - 0.02, 0.30 + 0.105, 0.01)  # 왼쪽 옆 4 cm: 곧게 갈 때는 비지만 돌면 뒤 모서리가 다가간다
    f = frame(pose, ("HALL",), [post])
    assert FrozenGateway(f).move_to("pode1", 1.3, 0.30).ok
    turned = FrozenGateway(f).move_to("pode1", 1.0, 0.13)  # 오른쪽으로 90도 돌면 뒤가 왼쪽 기둥 쪽으로 간다
    assert turned.status == C.REJECTED and "touch" in turned.detail


# ---- 진열대 건너기 · 금지 구역 안에서 나가기(B1) ----

def test_the_room_to_turn_is_what_is_left_around_the_farthest_corner():
    reach = math.hypot(0.076, 0.037)  # 뒤 모서리
    for beside in (0.03, 0.10, 0.20):  # 오른쪽 벽까지 회전 중심에서
        room = near_of((1.0, 0.0, 0.0), line((0.5, -beside), (1.5, -beside))).turn_room()
        assert beside - reach - 0.02 <= room <= beside - reach, beside  # 칸 하나만큼은 가깝게 본다
    assert near_of((1.0, 0.0, 0.0)).turn_room() > 0.5


def test_the_turning_circle_must_lie_inside_the_map_window():
    seen = LocalMap(local_costmap((1.0, 0.0, 0.0), np.zeros((0, 2))), (0.0, 0.0, 0.0))  # 창은 로봇 둘레 1 m
    assert NearView(seen, (1.85, 0.0, 0.0)).turn_room() is not None
    for x in (1.92, 1.99, 2.5):  # 도는 원의 일부나 로봇이 창 밖이다: 빈 자리가 아니라 모름이다
        assert NearView(seen, (x, 0.0, 0.0)).turn_room() is None


def test_a_move_across_a_shelf_is_rejected_even_where_nav2_drives():
    pose = (0.86, 0.26, math.pi / 2)
    f = frame(pose, ("HALL",), layout="v7", with_site=True)
    assert move_mode(f, 0.86, 0.55) == "nav_goal" and f.scene.fits((0.86, 0.55))
    assert FrozenGateway(f).move_to("pode1", 0.86, 0.55).status == C.REJECTED
    assert not any(p["y"] > 0.404 for p in snapshot(f)["free_points"])


def test_out_of_a_keepout_it_drives_straight_and_the_exit_is_one_it_can_reach():
    f = frame((0.12, 0.745, 0.0), ("HALL",), with_site=True)
    out = snapshot(f)["keepout_exit"]
    assert out is not None and move_mode(f, out["x"], out["y"]) == "follow_path"
    assert FrozenGateway(f).move_to("pode1", out["x"], out["y"]).ok
    # 급행 안에서는 가장 가까운 바깥이 진열대 너머다: 곧게 못 가는 점은 내지 않는다
    express = frame((1.0, 0.887, 0.0), ("EXPRESS",), layout="v7", with_site=True)
    assert snapshot(express)["keepout_exit"] is None


def test_every_free_point_in_the_snapshot_is_accepted_by_the_tool():
    f = frame((1.0, 0.30, 0.3), ("HALL",), [disc(1.22, 0.36, BOX_R)], with_site=True)
    points = snapshot(f)["free_points"]
    assert points
    for p in points:
        assert FrozenGateway(f).move_to("pode1", p["x"], p["y"]).ok, p


# ---- 관제 안에서 ----

def test_the_agent_sends_a_plain_retreat_and_a_marked_straight_move():
    world, _ = start(on())
    give(world, [(C.BACK_UP, {"distance_m": 0.06})] * 3)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 120.0)
    back = world.sent(RetreatCmd, "pode1")[-1]
    assert back.path == () and back.distance_m == pytest.approx(0.06)  # 로봇의 Nav2 BackUp이 뒤를 보며 간다


class Boxed(Facing):
    """묻는 순간까지는 뒤가 비어 있고, 묻고 난 뒤(답을 기다리는 사이) 뒤에 상자가 놓인다."""
    late_box = None

    def local_bodies(self, bot):
        extra = [self.late_box] if self.late_box and bot.name == "pode1" else []
        return super().local_bodies(bot) + extra


def test_the_chosen_move_is_checked_again_with_the_newest_map_before_it_is_sent():
    world, _ = start(on(), world_type=Boxed)
    give(world, [(C.BACK_UP, {"distance_m": 0.06}), (C.WAIT, {"seconds": 2.0})], latency=2.0)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    bot = world.bots["pode1"]
    world.late_box = (bot.x - REAR_M - 0.034 - BOX_R, bot.y, BOX_R)
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world), 10.0)
    assert not world.sent(RetreatCmd, "pode1")
    assert "no longer" in next(e.detail for e in world.events if e.code == "AGENT_RETRY")


def test_an_old_map_is_unknown():
    world, _ = start(on())
    advisor = give(world, [(C.BACK_UP, {"distance_m": 0.06})] * 3)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: world.bots["pode1"].stuck or "AGENT_TRIGGER" in codes(world), 120.0)
    traffic = world.traffic
    m, now = traffic._robots["pode1"], world.now
    ep = traffic._agent_book().eps["pode1"]
    assert traffic._agent_frame(m, ep, now).near is not None
    assert traffic._agent_frame(m, ep, now + traffic.params.agent_map_age_s + 0.6).near is None
    traffic._agent_book().local.clear()
    assert traffic._agent_frame(m, ep, now).near is None
    assert advisor.asked


def test_the_global_costmap_of_the_cleaner_is_not_used_by_the_agent():
    world, _ = start(on())
    give(world, [(C.WAIT, {"seconds": 2.0})])
    world.traffic.on_costmap("pode1", local_costmap((1.0, 0.89), disc(0.8, 0.89, 0.05)))
    m = world.traffic._robots["pode1"]
    f = world.traffic._agent_frame(m, Episode("pode1", C.STILL, "", 0.0, (m.x, m.y, m.yaw), 0), world.now)
    assert not hasattr(f.scene, "lmap")


# ---- 관제 입력 ----

def manager(on_: bool, now):
    params = replace(load_params(), agent_recovery=on_, agent_memory_path="")
    return FleetManager(load_fleet_map("d2"), params, ["pode1", "pode2"], lambda: now[0], [])


GRID = (0.0125, -1.0, -1.0, 160, 160, [[0, 3], [200, 1]])


def test_the_local_costmap_is_recorded_and_reaches_the_agent():
    lines, now = [], [5.0]
    fm = manager(True, now)
    fm.record_to(lines.append)
    fm.on_local_costmap("pode1", *GRID, (0.5, 0.2, 0.1), 0.4)
    rec = json.loads(lines[-1])
    assert rec["in"] == "on_local_costmap" and rec["args"][0] == "pode1" and rec["args"][-2:] == [[0.5, 0.2, 0.1], 0.4]
    local = fm.traffic._agent_book().local["pode1"]
    assert local.lmap.at == pytest.approx(4.6) and len(local.lmap.cells) == 4 and local.tf == (0.5, 0.2, 0.1)
    here = (0.0, 0.0, 0.0)
    for bad in ((*GRID, (math.nan, 0.0, 0.0), 0.0), (*GRID, (0.0, 0.0), 0.0), (0.0, *GRID[1:], here, 0.0),
                (*GRID, here, math.nan), (*GRID, here, -0.1)):
        fm.on_local_costmap("pode2", *bad)
    fm.on_local_costmap("nobody", *GRID, here, 0.0)
    assert set(fm.traffic._agent_book().local) == {"pode1"}
    fm.traffic.close_agent()


def test_with_the_agent_off_the_local_costmap_is_not_taken():
    lines, now = [], [5.0]
    fm = manager(False, now)
    fm.record_to(lines.append)
    before = len(lines)
    fm.on_local_costmap("pode1", *GRID, (0.0, 0.0, 0.0), 0.0)
    assert len(lines) == before and "_agent_bk" not in fm.traffic.__dict__


def test_the_marked_straight_move_out_of_a_keepout():
    world, _ = start(on())
    give(world, [(C.WAIT, {"seconds": 2.0})])
    m = world.traffic._robots["pode1"]
    bot = world.bots["pode1"]
    bot.x, bot.y, bot.yaw = 0.12, 0.745, 0.0
    bot.cmd = bot.run = None
    world.report()
    traffic = world.traffic
    traffic.grants.held_by = lambda name: ("HALL",)
    ep = Episode("pode1", C.STILL, "", world.now, (m.x, m.y, m.yaw), 0)
    traffic._agent_book().eps["pode1"] = ep
    ep.gate = FrozenGateway(traffic._agent_frame(m, ep, world.now))
    out = snapshot(ep.gate.frame)["keepout_exit"]
    traffic._agent_apply(m, ep, C.Action(C.MOVE_TO, {"x": out["x"], "y": out["y"]}), C.FROM_FAKE, world.now)
    move = [c for c in traffic._out if isinstance(c, MoveCmd)][-1]
    assert move.target_id == "AGENT" and move.mode == "follow_path" and len(move.path) == 2
    assert not [c for c in traffic._out if isinstance(c, CancelCmd) and c.goal_id == move.goal_id]


# ---- 조금 물러나 제자리에서 돌아 빠져나가기(사용자 지시 12-23) ----
WIDE = (1.0, 0.24, 0.0)  # 넓은 구역(HALL)에서 +x를 봄


def box_ahead(pose, gap, r=BOX_R):
    d = FRONT_M + gap + r
    return disc(pose[0] + d * math.cos(pose[2]), pose[1] + d * math.sin(pose[2]), r)


def test_right_before_a_box_the_agent_hears_how_far_to_back_up_to_turn():
    f = frame(WIDE, ("HALL",), [box_ahead(WIDE, 0.005)])
    turn = snapshot(f)["turn_in_place"]
    assert turn["now"] is False and 0.04 <= turn["back_up_m"] <= 0.08 and turn["free_points"]
    gate = FrozenGateway(f)
    p = turn["free_points"][0]
    assert gate.back_and_go("pode1", turn["back_up_m"], p["x"], p["y"]).ok
    assert gate.chosen == C.Action(C.BACK_AND_GO, {"distance_m": turn["back_up_m"], "x": p["x"], "y": p["y"]})


def test_with_room_around_no_backing_is_suggested():
    assert snapshot(frame(WIDE, ("HALL",)))["turn_in_place"] == {"now": True, "back_up_m": None, "free_points": []}


def test_boxes_before_and_behind_leave_no_distance_to_turn():
    f = frame(WIDE, ("HALL",), [box_ahead(WIDE, 0.005), box_behind(WIDE, 0.05)])
    assert snapshot(f)["turn_in_place"] == {"now": False, "back_up_m": None, "free_points": []}
    assert snapshot(frame(WIDE, ("HALL",), known=False))["turn_in_place"]["now"] is None


@pytest.mark.parametrize("d, x, y, why", [
    (0.30, 1.0, 0.45, "distance_m"), (0.07, 2.4, 0.24, "within"), (0.07, 1.25, 0.24, "touch"),
    (0.03, 0.97, 0.45, "touch"),  # 3 cm로는 아직 돌 수 없다
])
def test_every_leg_is_checked_before_the_first_one_starts(d, x, y, why):
    f = frame(WIDE, ("HALL",), [box_ahead(WIDE, 0.005)])
    result = FrozenGateway(f).back_and_go("pode1", d, x, y)
    assert result.status == C.REJECTED and why in result.detail


def test_the_method_is_remembered_from_the_robot_body():
    action = C.Action(C.BACK_AND_GO, {"distance_m": 0.07, "x": 1.0, "y": 0.45})
    method = method_of(action, (1.0, 0.25, 0.0))
    turned = action_of(method, (1.0, 0.25, math.pi / 2), {})
    assert turned.tool == C.BACK_AND_GO and turned.args["distance_m"] == 0.07
    assert (turned.args["x"], turned.args["y"]) == pytest.approx((0.8, 0.25))


def before_a_box(side_box=None):
    """pode1을 넓은 구역의 상자 바로 앞에 세우고 물러나 돌아가기를 시작한다."""
    world, _ = start(on())
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 3)
    traffic, bot = world.traffic, world.bots["pode1"]
    world.obstacles.append((WIDE[0] + FRONT_M + 0.005 + BOX_R, WIDE[1], BOX_R + ROBOT_R))
    bot.x, bot.y, bot.yaw = WIDE
    bot.cmd = bot.run = None
    world.report()
    world.feed_local()
    traffic.grants.held_by = lambda name: ("HALL",)
    m = traffic._robots["pode1"]
    ep = Episode("pode1", C.STILL, "", world.now, (m.x, m.y, m.yaw), 0)
    traffic._agent_book().eps["pode1"] = ep
    ep.gate = FrozenGateway(traffic._agent_frame(m, ep, world.now))
    turn = snapshot(ep.gate.frame)["turn_in_place"]
    x, y, d = turn["free_points"][0]["x"], turn["free_points"][0]["y"], turn["back_up_m"]
    traffic._agent_apply(m, ep, C.Action(C.BACK_AND_GO, {"distance_m": d, "x": x, "y": y}), C.FROM_FAKE, world.now)
    back = [c for c in traffic._out if isinstance(c, RetreatCmd)][-1]
    assert (back.path, back.distance_m) == ((), d) and not [c for c in traffic._out if isinstance(c, MoveCmd)
                                                           and c.target_id == "AGENT"]
    bot.x -= d
    if side_box:
        world.obstacles.append((x, y, BOX_R + ROBOT_R))
    world.report()
    world.feed_local()
    assert traffic._agent_result("pode1", back.goal_id, True, "")
    return world, traffic, m, ep, (x, y), advisor


def agent_moves(traffic):
    return [c for c in traffic._out if isinstance(c, MoveCmd) and c.target_id == "AGENT"]


def test_backing_turning_and_going_on_are_two_goals_of_one_try():
    world, traffic, m, ep, point, _ = before_a_box()
    traffic._agent_acting(m, ep, world.now + GO_ON_S / 2)
    assert not agent_moves(traffic) and ep.phase == "acting"  # 물러난 자세와 새 지도를 기다린다
    traffic._agent_acting(m, ep, world.now + GO_ON_S)
    move, = agent_moves(traffic)
    assert (move.x, move.y) == pytest.approx(point) and ep.goal_id == move.goal_id
    assert traffic._agent_result("pode1", move.goal_id, True, "")
    assert ep.phase == "verifying" and ep.tries == 0


def test_the_second_leg_waits_for_a_map_made_after_backing():
    world, traffic, m, ep, _, _ = before_a_box()
    book, done = traffic._agent_book(), world.now
    fresh = book.local["pode1"]
    book.local["pode1"] = replace(fresh, lmap=replace(fresh.lmap, at=done - 0.1))  # 물러나기가 끝나기 전에 만든 지도
    traffic._agent_acting(m, ep, done + GO_ON_S)
    assert not agent_moves(traffic) and ep.phase == "acting"
    book.local["pode1"] = replace(fresh, lmap=replace(fresh.lmap, at=done + GO_ON_S))
    traffic._agent_acting(m, ep, done + GO_ON_S + 0.1)
    assert len(agent_moves(traffic)) == 1


def test_no_new_map_after_backing_ends_the_try():
    world, traffic, m, ep, _, _ = before_a_box()
    book, done = traffic._agent_book(), world.now
    old = book.local["pode1"]
    book.local["pode1"] = replace(old, lmap=replace(old.lmap, at=done - 0.1))
    traffic._agent_acting(m, ep, done + GO_ON_WAIT_S)
    assert not agent_moves(traffic) and ep.tries == 1 and "no new map" in ep.tried[0]["result"]


def test_a_box_that_came_while_backing_stops_the_second_leg():
    world, traffic, m, ep, _, _ = before_a_box(side_box=True)
    traffic._agent_acting(m, ep, world.now + GO_ON_S)
    assert not agent_moves(traffic) and ep.tries == 1
    assert "no longer fits" in ep.tried[0]["result"] and ep.tried[0]["solved"] is False
