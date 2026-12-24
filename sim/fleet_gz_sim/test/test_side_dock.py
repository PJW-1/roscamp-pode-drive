"""시뮬 도크 대역의 스테이션 측면 도킹(ID 1): 앞 자리 W_F · O_F에서 W · O까지 움직임 계산. ROS 없이 돈다."""
import math

import pytest
from fleet_core.traffic.site import load_site
from fleet_gz_sim.dock_stand_in import (
    SIDE_FAILED,
    dock_outcome,
    on_the_dock,
    park_feedback,
    side_plan,
    side_step,
)

DT = 0.02  # 대역 고리 간격(s)
X, Y = 1.98, 0.98  # v7 벽
REAR, FORE, HALF = -0.0745, 0.0387, 0.056  # Nav2 발자국(바퀴까지)
ORDER = ["approach", "face", "wall", "side", "step", "done"]


def _drive(plan, pose, limit_s=40.0):
    """단륜 운동학으로 적분한다. (마지막 자세, 걸린 s, 지나간 단계들, 발자국과 벽 사이 최소 틈 m)"""
    x, y, yaw = pose
    phase, seen, t, gap = "approach", [], 0.0, math.inf
    while t < limit_s:
        phase, v, w = side_step(plan, phase, (x, y, yaw))
        if not seen or seen[-1] != phase:
            seen.append(phase)
        if phase == "done" or phase in SIDE_FAILED:
            assert (v, w) == (0.0, 0.0)
            break
        assert abs(v) <= 0.05 + 1e-9 and abs(w) <= 0.6 + 1e-9
        x, y = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT
        yaw += w * DT
        t += DT
        for bx, by in ((REAR, HALF), (REAR, -HALF), (FORE, HALF), (FORE, -HALF)):
            cx, cy = x + bx * math.cos(yaw) - by * math.sin(yaw), y + bx * math.sin(yaw) + by * math.cos(yaw)
            gap = min(gap, cx, cy, X - cx, Y - cy)
    return (x, y, yaw), t, seen, gap


def _front(site, dock):
    front = site.fronts[dock]
    return (*site.node_pose(front.node), front.yaw)


@pytest.fixture(scope="module")
def site():
    return load_site("v7")


def test_the_plan_ends_on_the_dock_the_map_computed(site):
    out, work = side_plan(site, "O"), side_plan(site, "W")
    assert out.end == pytest.approx((0.22, 0.887), abs=1e-4) and out.end_yaw == pytest.approx(math.pi)
    assert out.wall_yaw == pytest.approx(math.pi / 2) and out.marker == pytest.approx((0.25, 0.98))
    assert work.end == pytest.approx((1.887, 0.505), abs=1e-4) and work.end_yaw == pytest.approx(math.pi / 2)
    assert work.wall_yaw == pytest.approx(0.0) and work.marker == pytest.approx((1.98, 0.475))
    assert out.start_m == pytest.approx(0.133)  # 카메라~마커 0.10 + 카메라가 앞선 0.033


def test_only_a_station_with_a_side_marker_gets_a_plan(site):
    assert side_plan(site, "P-1") is None  # 주차 칸은 park_plan이 맡는다
    assert side_plan(site, "HALL") is None
    old = type("Old", (), {"stations": {}, "parking": ()})()  # 마커 표가 없는 지도
    assert side_plan(old, "O") is None


@pytest.mark.parametrize("dock", ["O", "W"])
def test_from_the_front_spot_the_robot_ends_on_the_dock(site, dock):
    plan = side_plan(site, dock)
    end, took, seen, gap = _drive(plan, _front(site, dock))
    assert seen == [p for p in ORDER if dock == "O" or p != "face"]  # W_F는 이미 벽을 정면으로 본다
    assert math.dist(end[:2], plan.end) < 0.012
    assert abs(math.degrees(math.remainder(end[2] - plan.end_yaw, math.tau))) < 4.0
    assert took < 20.0
    assert gap > 0.015


@pytest.mark.parametrize("off", [(0.061, -0.025), (0.029, -0.037), (0.040, -0.027), (0.043, 0.022)])
def test_the_poses_that_failed_in_gazebo_now_reach_the_outbound_dock(site, off):
    """12-23 · 12-24 주문 판에서 O_F에 이만큼 벗어나 섰다. 옛 대역은 앞의 셋을 15 cm 밖이라 실패로 냈다."""
    plan = side_plan(site, "O")
    x, y, yaw = _front(site, "O")
    start = (x + off[0], y + off[1], yaw)
    end, _took, seen, gap = _drive(plan, start)
    assert seen == ORDER and gap > 0.01
    assert math.dist(end[:2], plan.end) < 0.012
    assert dock_outcome(end, plan.end)[0]


@pytest.mark.parametrize("dock", ["O", "W"])
@pytest.mark.parametrize("dx, dy, dyaw_deg", [(0.03, 0.0, 10.0), (-0.03, 0.0, -10.0), (0.0, 0.03, 10.0), (0.0, -0.03, -10.0)])
def test_a_robot_a_little_off_the_front_spot_still_docks_clear_of_the_wall(site, dock, dx, dy, dyaw_deg):
    plan = side_plan(site, dock)
    x, y, yaw = _front(site, dock)
    end, _took, seen, gap = _drive(plan, (x + dx, y + dy, yaw + math.radians(dyaw_deg)))
    assert seen[-1] == "done" and gap > 0.0
    assert math.dist(end[:2], plan.end) < 0.015


def test_a_robot_that_cannot_see_the_marker_does_not_move(site):
    """실물은 카메라(시야 62도)에 마커가 보여야 시작한다."""
    plan = side_plan(site, "O")
    x, y, yaw = _front(site, "O")
    assert side_step(plan, "approach", (x, y, yaw + math.radians(60.0))) == ("hidden", 0.0, 0.0)
    assert side_step(plan, "approach", (0.46, 0.62, 0.0)) == ("hidden", 0.0, 0.0)
    assert side_step(plan, "approach", (x, y, yaw + math.radians(12.0)))[0] == "approach"


def test_a_robot_closer_to_the_wall_than_the_dock_fails(site):
    """실물은 벽 쪽으로 더 갈 거리가 없으면 후진하지 않고 실패한다(TOO_CLOSE)."""
    plan = side_plan(site, "O")
    _end, _took, seen, _gap = _drive(plan, (0.25, 0.905, math.pi / 2))
    assert seen[-1] == "too_close"


def test_feedback_uses_the_same_words():
    assert park_feedback("approach") == "APPROACH"
    assert {park_feedback(p) for p in ("face", "wall", "side", "step")} == {"ALIGN"}


def test_a_robot_the_manager_drove_to_the_dock_itself_is_only_measured(site):
    """앞 자리를 끈 관제는 도크 자리까지 끝 방향으로 몰고 온다. 그때는 옛 대역처럼 자리만 잰다."""
    for dock in ("O", "W"):
        plan, (x, y), front = side_plan(site, dock), site.node_pose(dock), _front(site, dock)
        for off in ((0.0, 0.0), (0.0, -0.06), (-0.037, -0.015)):  # 셋째는 W보다 W_F에 가깝다
            assert on_the_dock(plan, (x + off[0], y + off[1], plan.end_yaw), front[:2])
        assert not on_the_dock(plan, (x, y - 0.20, plan.end_yaw), front[:2])  # 옛 성공 범위 15 cm 밖
        for turn in (-60.0, -15.0, 0.0, 15.0):
            assert not on_the_dock(plan, (*front[:2], front[2] + math.radians(turn)), front[:2])
    assert not on_the_dock(side_plan(site, "W"), (1.86, 0.50, 0.1), site.node_pose("W_F"))


def test_every_pose_the_manager_may_dock_from_keeps_clear_of_the_wall(site):
    """앞 자리에서 8 cm · 관제가 허락하는 15도까지."""
    for dock in ("O", "W"):
        plan, (x, y, yaw) = side_plan(site, dock), _front(site, dock)
        for r in (0.04, 0.08):
            for k in range(8):
                for turn in (-15.0, 0.0, 15.0):
                    start = (x + r * math.cos(k * math.pi / 4), y + r * math.sin(k * math.pi / 4), yaw + math.radians(turn))
                    end, _took, seen, gap = _drive(plan, start)
                    assert gap > 0.0, (dock, start, gap)
                    assert seen[-1] in ("done", "hidden", "too_close"), (dock, start, seen)
                    assert seen[-1] != "done" or math.dist(end[:2], plan.end) < 0.02, (dock, start, end)
