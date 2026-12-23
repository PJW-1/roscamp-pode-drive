"""시뮬 도크 대역의 마커 도킹: 앞 자리에서 끝 자리(P-n, W, O)까지 움직임 계산. ROS 없이 돈다."""
import math
from types import SimpleNamespace

import pytest
from fleet_gz_sim.dock_stand_in import (
    BODY_RADIUS_M,
    ParkPlan,
    at_dock,
    body_gaps,
    dock_outcome,
    park_feedback,
    park_plan,
    park_step,
    side_front,
    side_plan,
)

NORTH, SOUTH = math.pi / 2, -math.pi / 2
# v7 마커 표: P-n은 남쪽 벽에서 0.033 + 0.15 - 0.08 = 0.103, 앞 자리 E-n은 y 0.24에서 남쪽을 본다
FRONTS = {"P-1": 0.12, "P-2": 0.38, "P-3": 0.64}
MAP_TEXT = """
dock_markers:
  camera_m: 0.033
  park: {camera_m: 0.15, reverse_m: 0.08}
"""
DT = 0.02  # 대역 고리 간격(s)


def _site(text=MAP_TEXT, fronts=True):
    nodes = {name: SimpleNamespace(x=x, y=0.103, yaw=NORTH) for name, x in FRONTS.items()}
    marks = {name: SimpleNamespace(dock=name, node=f"E-{name[-1]}", yaw=SOUTH, marker=2,
                                   marker_xy=(x, 0.0), made=False)
             for name, x in FRONTS.items()}
    site = SimpleNamespace(parking=tuple(FRONTS), nodes=nodes, source_text=text,
                           node_pose=lambda n: (nodes[n].x, nodes[n].y),
                           bounds=lambda: (0.0, 0.0, 1.98, 0.98),
                           shelves=((0.704, 0.364, 1.014, 0.404),),
                           sim_shelves=((0.30, 0.20, 0.50, 0.40),))
    if fronts:
        site.fronts = marks
    return site


def _drive(plan, pose, limit_s=40.0):
    """단륜 운동학으로 적분한다. (마지막 자세, 걸린 s, 지나간 단계들)"""
    x, y, yaw = pose
    phase, seen, t = "approach", [], 0.0
    while t < limit_s:
        phase, v, w = park_step(plan, phase, (x, y, yaw))
        if not seen or seen[-1] != phase:
            seen.append(phase)
        if phase == "done":
            assert (v, w) == (0.0, 0.0)
            break
        x, y = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT
        yaw += w * DT
        t += DT
    return (x, y, yaw), t, seen


def _yaw_off(yaw, want):
    return abs(math.degrees(math.remainder(yaw - want, math.tau)))


def test_the_plan_turns_where_the_camera_is_park_camera_m_from_the_marker():
    plan = park_plan(_site(), "P-2")
    assert plan.end == pytest.approx((0.38, 0.103))
    assert plan.turn == pytest.approx((0.38, 0.183))  # 0.103 + reverse_m
    assert plan.face == pytest.approx(SOUTH) and plan.end_yaw == pytest.approx(NORTH)


def test_no_plan_without_a_marker_table_or_for_a_station():
    assert park_plan(_site(fronts=False), "P-1") is None  # 마커 표 없는 지도(옛 v7)
    assert park_plan(_site(), "W") is None
    side = _site()
    side.fronts["P-1"] = SimpleNamespace(**{**vars(side.fronts["P-1"]), "marker": 1})
    assert park_plan(side, "P-1") is None


@pytest.mark.parametrize("spot", sorted(FRONTS))
def test_from_the_front_spot_the_robot_backs_into_the_spot_facing_north(spot):
    plan = park_plan(_site(), spot)
    end, took, seen = _drive(plan, (FRONTS[spot], 0.24, SOUTH))
    assert seen == ["approach", "turn", "reverse", "done"]
    assert math.dist(end[:2], plan.end) < 0.01
    assert _yaw_off(end[2], NORTH) < 3.0
    assert took < 25.0
    assert dock_outcome(end, plan.end)[0]


@pytest.mark.parametrize("dx, dy, dyaw_deg", [(0.02, 0.0, 0.0), (-0.02, 0.01, 8.0),
                                               (0.0, -0.03, -8.0), (0.015, 0.06, 12.0)])
def test_a_robot_a_little_off_the_front_spot_still_ends_in_the_spot(dx, dy, dyaw_deg):
    plan = park_plan(_site(), "P-1")
    start = (0.12 + dx, 0.24 + dy, SOUTH + math.radians(dyaw_deg))
    end, took, seen = _drive(plan, start)
    assert seen[-1] == "done" and took < 25.0
    assert math.dist(end[:2], plan.end) < 0.02
    assert _yaw_off(end[2], NORTH) < 5.0


@pytest.mark.parametrize("dx", [0.0, 0.02, -0.02])
def test_a_robot_already_past_the_turn_point_backs_up_to_it_first(dx):
    """후진하며 다가가기 끝으로 돌아갈 때도 옆으로 벗어난 만큼 줄인다(조향 부호가 뒤집힌다)."""
    plan = park_plan(_site(), "P-3")
    end, took, seen = _drive(plan, (0.64 + dx, 0.16, SOUTH))
    assert seen[0] == "approach" and seen[-1] == "done" and took < 25.0
    assert math.dist(end[:2], plan.end) < 0.01 + abs(dx) * 0.6
    if dx:  # 되돌아가는 동안 옆으로 더 벗어나지 않는다(부호가 틀리면 2.2 cm까지 벌어진다)
        x, y, yaw = 0.64 + dx, 0.16, SOUTH
        phase = "approach"
        while phase == "approach":
            phase, v, w = park_step(plan, phase, (x, y, yaw))
            assert abs(x - 0.64) <= abs(dx) + 1e-6
            x, y, yaw = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT, yaw + w * DT


def test_commands_stay_slow():
    plan = ParkPlan(turn=(0.12, 0.183), end=(0.12, 0.103), face=SOUTH, end_yaw=NORTH)
    for pose, phase in [((0.12, 0.6, SOUTH), "approach"), ((0.12, 0.183, SOUTH), "turn"),
                        ((0.12, 0.183, NORTH), "reverse")]:
        _phase, v, w = park_step(plan, phase, pose)
        assert abs(v) <= 0.05 + 1e-9 and abs(w) <= 0.6 + 1e-9


def test_body_gaps_take_the_nearest_shelf_of_both_lists_and_the_nearest_wall():
    """기록 전용: 몸(반지름 BODY_RADIUS_M 원)과 진열대(shelves와 sim_shelves) · 벽 사이 틈."""
    assert BODY_RADIUS_M == pytest.approx(0.085)
    shelf, wall = body_gaps(_site(), (0.12, 0.103))
    assert shelf == pytest.approx(math.hypot(0.18, 0.097) - 0.085)  # sim_shelves 쪽 모서리
    assert wall == pytest.approx(0.103 - 0.085)
    shelf, _wall = body_gaps(_site(), (0.75, 0.30))
    assert shelf == pytest.approx(0.064 - 0.085)  # 겹치면 음수


def test_feedback_follows_the_station_phases():
    assert park_feedback("approach") == "APPROACH"
    assert park_feedback("turn") == park_feedback("reverse") == "ALIGN"
    assert park_feedback("done") == "DONE"


def test_the_real_v7_map_gives_the_same_plan():
    from fleet_core.traffic.site import load_site
    site = load_site("v7")
    if not hasattr(site, "fronts"):
        pytest.skip("this fleet_core has no dock_markers (team S7-2 not merged)")
    for spot, x in FRONTS.items():
        plan = park_plan(site, spot)
        assert plan.end == pytest.approx((x, 0.103), abs=1e-4)
        assert plan.turn == pytest.approx((x, 0.183), abs=1e-4)
        front = site.node_pose(site.fronts[spot].node)
        assert front == pytest.approx((x, 0.24))
        end, _took, _seen = _drive(plan, (*front, site.fronts[spot].yaw))
        assert math.dist(end[:2], plan.end) < 0.01
        shelf, wall = body_gaps(site, end[:2])
        assert wall == pytest.approx(0.103 - BODY_RADIUS_M, abs=0.01)
        assert shelf > wall  # 칸 앞에는 진열대가 없다


STATIONS = {"WORK": ("W", "W_F", (1.887, 0.505), NORTH), "OUTBOUND": ("O", "O_F", (0.22, 0.887), math.pi)}


@pytest.mark.parametrize("name", sorted(STATIONS))
@pytest.mark.parametrize("off", [(0.0, 0.0, 0.0), (0.045, 0.0, 10.0), (-0.045, 0.0, -10.0), (0.0, 0.045, -10.0), (0.0, -0.045, 10.0)])
def test_a_side_dock_drives_from_the_front_spot_to_the_dock(name, off):
    """실물 노드처럼 마커 쪽으로 다가가 왼쪽으로 돌고 앞으로 간다. 몸(사각형)은 벽에 닿지 않는다."""
    from fleet_core.traffic.site import load_site
    site = load_site("v7")
    dock, front, want, yaw = STATIONS[name]
    fx, fy = site.node_pose(front)
    start = (fx + off[0], fy + off[1], site.fronts[dock].yaw + math.radians(off[2]))
    assert not at_dock(site, side_front(site, name), start)
    plan = side_plan(site, side_front(site, name), start)
    assert plan.end == pytest.approx(want, abs=1e-3)
    end, took, seen = _drive(plan, start)
    assert seen[:2] == ["approach", "turn"] and seen[-1] == "done" and took < 25.0
    assert math.dist(end[:2], want) < 0.02 and _yaw_off(end[2], yaw) < 8.0
    x0, y0, x1, y1 = site.bounds()
    x, y, a = start
    phase = "approach"
    while phase != "done":
        phase, v, w = park_step(plan, phase, (x, y, a))
        x, y, a = x + v * math.cos(a) * DT, y + v * math.sin(a) * DT, a + w * DT
        for cx, cy in ((0.04, 0.056), (0.04, -0.056), (-0.07, 0.056), (-0.07, -0.056)):  # 몸 꼭짓점(앞 4 · 뒤 7 · 반폭 5.6 cm)
            px, py = x + cx * math.cos(a) - cy * math.sin(a), y + cx * math.sin(a) + cy * math.cos(a)
            assert x0 < px < x1 and y0 < py < y1


def test_a_robot_at_the_dock_or_not_at_the_front_spot_is_not_driven():
    from fleet_core.traffic.site import load_site
    site = load_site("v7")
    front = side_front(site, "OUTBOUND")
    assert at_dock(site, front, (0.24, 0.887, math.pi))  # 도크 자리까지 몰고 왔다(dock_front 끔)
    assert at_dock(site, front, (0.28, 0.90, math.pi))  # 6 cm 어긋나도 0.15 m 안이면 전처럼 움직이지 않고 잰다
    assert not at_dock(site, front, (0.30, 0.78, math.pi))  # 앞 자리에 선 로봇이 이미 돌아 있어도 도크에 온 것이 아니다
    assert side_plan(site, front, (0.60, 0.60, front.yaw)) is None
    assert side_plan(site, front, (0.30, 0.78, front.yaw + math.radians(40))) is None
    assert side_front(site, "P-1") is None  # 주차 칸은 park_plan이 맡는다
