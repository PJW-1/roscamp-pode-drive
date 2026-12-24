"""진열대 · 벽이 costmap에 보일 때(스캔 거르개 없음 = 실물)의 움직임 검사: 같은 진열대 · 벽의 칸은 한 물체로 보고 가장 가까운 거리끼리 견준다.
나란히 물러나는 것은 되고, 실제로 닿는 움직임은 계속 거절되는가(사용자 지시 12-24)."""
import math
import random
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
from agent_local import line, local_costmap, outline
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import drive, known_map
from fleet_core.agent_recovery.geometry import Scene
from fleet_core.agent_recovery.local_map import BODY, LocalMap, NearView, _signed_gap
from fleet_core.agent_recovery.view import (
    Frame,
    FrozenGateway,
    inside_held,
    pose_doubt,
    snapshot,
)
from fleet_core.fleet_map import load_fleet_map
from fleet_core.traffic.zone.clean_avoid import LethalMap
from fleet_core.traffic.zone.controller import ZoneTraffic
from test_agent_local_map import frame

V7 = load_fleet_map("v7")
NORTH = V7.shelves[0]
MID_X, FACE_Y = (NORTH[0] + NORTH[2]) / 2, NORTH[1]
SIDE_M = 0.056  # 몸 옆 반폭
ODOMS = [(0.0, 0.0, 0.0), (0.31, -0.17, 0.4), (-0.2, 0.55, 2.0), (0.05, 0.02, math.radians(1.5))]


def box(cx, cy, lx=0.13, ly=0.10):
    return (cx - lx / 2, cy - ly / 2, cx + lx / 2, cy + ly / 2)


def beside(gap, deg=0.0, believed=(0.0, 0.0), boxes=(), odom=(0.0, 0.0, 0.0), x=MID_X, site=True):
    """북쪽 진열대에서 gap만큼 떨어져 선 로봇. 관제는 believed만큼 어긋난 자리를 믿는다."""
    true = (x, FACE_Y - SIDE_M - gap, math.radians(deg))
    pose = (true[0] + believed[0], true[1] + believed[1], true[2])
    pts = np.vstack([outline(V7.bounds(), -0.002), *(outline(s) for s in V7.shelves), *(outline(b, 0.0) for b in boxes)])
    tf = (odom[0] + believed[0], odom[1] + believed[1], odom[2])  # 참 odom 자세에 믿는 어긋남을 더한 map -> odom
    near = NearView(LocalMap(local_costmap(true, pts, odom=odom), tf), pose, V7 if site else None)
    return Frame("pode1", "transport", pose, "HALL", ("HALL",), V7, Scene(V7, 0.085), (), C.STILL, near=near)


def asked(f, steps):
    return FrozenGateway(f).drive("pode1", steps)


# ---- 나란한 움직임은 된다 ----
@pytest.mark.parametrize("odom", ODOMS)
@pytest.mark.parametrize("gap", [0.003, 0.012])
def test_backing_along_a_shelf_it_sees_is_allowed(gap, odom):
    f = beside(gap, odom=odom, believed=(0.0, 0.014))
    assert f.near.back(0.10) == "" and f.near.back(0.15) == ""
    assert f.near.sweep(drive.road(drive.parse("back 0.10")[0])) == ""
    assert FrozenGateway(f).back_up("pode1", 0.10).ok


@pytest.mark.parametrize("odom", ODOMS)
def test_backing_away_from_the_shelf_in_two_bends_is_allowed(odom):
    f = beside(0.003, odom=odom, believed=(0.0, 0.014))
    assert asked(f, "back 0.13 left 10; back 0.10 left 20").ok


def test_the_room_behind_is_told_as_the_check_sees_it():
    """상태의 clearance_m이 0이라 적힌 쪽으로 물러나는 것이 되면 모델이 헷갈린다."""
    room = beside(0.003).near.clearance()
    assert room["back"] > 0.25 and room["front"] > 0.25 and room["left"] == 0.0 and room["right"] > 0.1


def test_without_the_map_every_cell_stands_for_itself():
    assert beside(0.003, site=False).near.back(0.10)


# ---- 실제로 닿는 움직임은 거절된다 ----
@pytest.mark.parametrize("odom", ODOMS)
def test_moves_into_the_shelf_are_refused(odom):
    f = beside(0.003, odom=odom)
    for steps in ("back 0.10 right 20", "back 0.12 right 40", "forward 0.25 left 30"):  # 꼬리나 코가 진열대 쪽으로 간다
        assert f.near.sweep([q for leg in drive.parse(steps) for q in drive.shape(leg)]), steps
        assert asked(f, steps).status == C.REJECTED, steps
    assert f.near.go(MID_X, FACE_Y - 0.30)  # 제자리에서 90도 돌면 모서리가 닿는다
    assert beside(0.003, deg=-6, odom=odom).near.back(0.12)  # 꼬리가 진열대 쪽이다
    ahead = beside(0.10, deg=90, odom=odom)
    assert ahead.near.go(MID_X, FACE_Y - 0.05) and ahead.near.go(MID_X, FACE_Y - 0.06)


def test_the_3_cm_before_a_shelf_ahead_is_kept():
    """진열대를 앞에 두고 곧게 가면 3 cm 앞에서 서야 한다."""
    for gap in (0.10, 0.15):
        y = FACE_Y - gap - 0.040  # 앞끝에서 gap
        near = beside(0.0, deg=90).near.at((MID_X, y, math.pi / 2))
        assert near.go(MID_X, y + gap - 0.05) == "" and near.go(MID_X, y + gap - 0.025)


@pytest.mark.parametrize("odom", ODOMS)
@pytest.mark.parametrize("off", [0.0, 0.01, 0.03])
def test_a_box_against_the_shelf_does_not_hide_in_it(off, odom):
    """진열대에 붙거나 가까운 상자: 진열대와 한 물체로 묶이면 안 된다."""
    b = box(MID_X - 0.076 - 0.08 - 0.05, FACE_Y - 0.065 - off, 0.10, 0.13)  # 뒤끝에서 8 cm 뒤
    f = beside(0.003, boxes=[b], odom=odom)
    assert f.near.back(0.10) and f.near.sweep(drive.road(drive.parse("back 0.10")[0]))
    assert asked(f, "back 0.10").status == C.REJECTED and f.near.back(0.03) == ""


END_ODOMS = [(0.013 * k, -0.007 * k, 0.17 * k) for k in range(24)]


@pytest.mark.parametrize("believed", [(0.0, 0.016), (0.008, 0.014), (-0.008, 0.012)])
def test_the_corner_of_a_shelf_belongs_to_the_shelf(believed):
    """진열대 끝을 지나 앞으로 나간다(12-24 점검 H1 F-2). 믿는 자리가 진열대 쪽으로 틀리면 모서리 칸만 딴 물체로 보여 거절했다."""
    got = [asked(beside(0.005, -5.0, believed, x=1.497, odom=o), "forward 0.15") for o in END_ODOMS]
    assert all(r.ok for r in got), [r.detail for r in got if not r.ok][:2]


@pytest.mark.parametrize("off", [0.0, 0.01, 0.02])
def test_a_box_at_the_end_of_a_shelf_is_still_seen(off):
    """진열대 끝에 이어 놓은 상자가 앞을 막는다: 모서리를 넓게 보아 묶어도 닿는 움직임은 거절한다."""
    b = box(NORTH[2] + 0.055, FACE_Y - 0.02 - off, 0.10, 0.08)  # 면보다 6 cm 넘게 앞으로 나와 몸이 지나는 폭을 막는다
    for o in END_ODOMS:
        f = beside(0.005, -5.0, (0.0, 0.016), boxes=[b], x=1.497, odom=o)
        assert asked(f, "forward 0.15").status == C.REJECTED


def test_a_thing_sticking_out_of_the_shelf_is_not_the_shelf():
    """진열대에서 4 cm 튀어나온 것(짐 · 막대)은 진열대로 치지 않는다."""
    post = (MID_X - 0.076 - 0.05, FACE_Y - 0.04, MID_X - 0.076 - 0.04, FACE_Y)
    f = beside(0.003, boxes=[post])
    assert f.near.back(0.10) and f.near.sweep(drive.road(drive.parse("back 0.10")[0]))


def test_no_accepted_move_touches_anything():
    """무작위 자리 · 상자 · 움직임 · odom: 관제가 받아 준 움직임을 참 자리의 물체에 대 보면 닿지 않는다."""
    rng, took, refused = random.Random(11), 0, 0
    legs = [drive.Leg(-1, m, math.radians(b)) for m in (0.05, 0.10, 0.15) for b in (-40, -20, -10, 0, 10, 20, 40)
            if abs(math.radians(b)) <= m / drive.BEND_R_M]
    legs += [drive.Leg(1, m, math.radians(b)) for m in (0.10, 0.20) for b in (-60, -30, 0, 30, 60) if abs(math.radians(b)) <= m / drive.BEND_R_M]
    legs += [drive.Leg(1, 0.10, 0.0, math.radians(t)) for t in (-90, 90)]
    for _ in range(120):
        gap, deg, x = rng.uniform(0.002, 0.05), rng.uniform(-12, 12), rng.uniform(NORTH[0] + 0.05, NORTH[2] - 0.05)
        boxes = [box(x + rng.uniform(-0.35, 0.35), FACE_Y - rng.uniform(0.04, 0.30), *rng.choice([(0.13, 0.10), (0.10, 0.13)]))]
        f = beside(gap, deg, boxes=boxes, odom=(rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-3, 3)), x=x)
        things = [outline(s, 0.0) for s in V7.shelves] + [outline(b, 0.0) for b in boxes]
        now = [_gap(things[k], f.pose) for k in range(len(things))]
        if min(now) < 0.001:
            continue
        for leg in legs:
            if f.near.sweep(drive.shape(leg)):
                refused += 1
                continue
            took += 1
            for thing, was in zip(things, now, strict=True):
                left = min(_gap(thing, drive.place(f.pose, q)) for q in drive.shape(leg))
                # 칸(1.25 cm)으로 보는 만큼은 어긋난다: 겹치지 않아야 하고, 떨어져 있던 물체에는 1.5 cm 안으로 가지 않아야 한다
                assert left > min(0.0, was - 0.013) and (was < 0.04 or left > 0.015), (gap, deg, str(leg), was, left)
    assert took > 200 and refused > 200


def _gap(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = points - np.array(pose[:2])
    return float(_signed_gap(np.column_stack((d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c)), BODY).min())


# ---- 지도와 견준 표지 ----
def test_the_labels_follow_the_robot_and_the_other_checks_stay_strict():
    f = beside(0.003)
    moved = f.near.at((f.pose[0] - 0.05, f.pose[1], f.pose[2]))
    assert moved.back(0.05) == ""
    loose = frame((1.0, 0.30, 0.0), ("HALL",), [line((0.2, 0.30 + SIDE_M + 0.02), (1.8, 0.30 + SIDE_M + 0.02))])
    assert replace(loose, near=NearView(loose.near.local, loose.pose, loose.site)).near.back(0.12) == ""
    assert drive.check(f, drive.parse("back 0.10"), inside_held) == ""


# ---- 위치 의심: 몸의 실제 모양으로, 2 cm 넘게 겹칠 때만(사용자 지시 12-24) ----
@pytest.mark.parametrize("deg, y, overlap", [(0, 0.709, 0.011), (-5, 0.709, 0.013)])  # 12-24 판의 두 자리에서 관제가 믿은 자세
def test_a_robot_standing_along_a_shelf_is_not_in_doubt(deg, y, overlap):
    f = replace(beside(0.003), pose=(1.30, y, math.radians(deg)))
    assert known_map.gap(V7, f.pose) == pytest.approx(-overlap, abs=0.002)
    assert not pose_doubt(f)


@pytest.mark.parametrize("pose", [(1.30, 0.720, 0.0), (1.30, 0.740, math.pi / 2), (0.05, 0.3, 0.0), (1.114, 0.774, 0.0)])
def test_a_body_more_than_2_cm_inside_a_shelf_or_a_wall_is_in_doubt(pose):
    assert known_map.gap(V7, pose) < -0.02 and pose_doubt(replace(beside(0.003), pose=pose))


def test_a_pose_off_by_25_mm_beside_a_shelf_is_no_longer_seen_as_doubt():
    """허용 겹침 2 cm의 값: 참 틈이 1.8 cm인 곳에서 2.5 cm 틀리면 0.7 cm만 겹친다. 이런 틀림은 라이다로 지도와 견주는 검사(agent_pose_fit)가 본다."""
    f = replace(beside(0.003), pose=(1.0, 0.705, 0.0))
    assert known_map.gap(V7, f.pose) == pytest.approx(-0.007, abs=1e-6) and not pose_doubt(f)


# ---- 보기: 조금 휘는 후진과 두 번에 나눠 휘는 후진 ----
def zigzag(odom=(0.0, 0.0, 0.0)):
    """12-24 판의 지그재그 자리: 진열대에 붙어 서고, 앞과 뒤에 상자가 엇갈려 있다."""
    return beside(0.003, believed=(0.0, 0.014), boxes=[box(1.015, 0.509, 0.10, 0.13), box(1.280, 0.649, 0.10, 0.13)], odom=odom, x=1.130)


@pytest.mark.parametrize("odom", ODOMS)
def test_slight_and_two_part_bends_are_offered(odom):
    f = zigzag(odom)
    moves = {m["steps"]: m["can_turn_after"] for m in snapshot(f)["moves"]}
    slight = [m for m in moves if m.startswith("back") and ";" not in m and m.split()[-1] in ("10", "20")]
    split = [m for m in moves if m.count("back") == 2 and m.count("left") == 2]
    assert slight and split, moves
    assert all(asked(f, m).ok for m in moves)


# ---- 면의 칸이 몇 개 비어 있어도 진열대는 이어진 물체다(12-24 녹화: 몸 옆의 칸이 비면 진열대가 4 mm쯤 멀어 보였다) ----
def with_hole(f, x0, x1):
    """북쪽 진열대 앞면에서 x0 ~ x1의 칸을 지운 같은 장면(odom이 map과 같은 때만)."""
    lmap = f.near.local.lmap
    xy = {c: (lmap.ox + (c % lmap.width + 0.5) * lmap.res, lmap.oy + (c // lmap.width + 0.5) * lmap.res) for c in lmap.cells}
    left = frozenset(c for c, (x, y) in xy.items() if not (x0 < x < x1 and abs(y - FACE_Y) < 0.05))
    assert len(left) < len(lmap.cells)
    return replace(f, near=NearView(replace(f.near.local, lmap=replace(lmap, cells=left)), f.pose, V7))


@pytest.mark.parametrize("ahead", [0.0, 0.02, 0.05])
def test_a_few_missing_cells_beside_the_body_do_not_make_the_shelf_look_farther(ahead):
    whole = beside(0.003)
    f = with_hole(whole, MID_X - ahead - 0.045, MID_X - ahead + 0.045)
    assert f.near.beside()[4] == pytest.approx(whole.near.beside()[4], abs=0.002)
    assert f.near.back(0.10) == "" and f.near.sweep(drive.road(drive.parse("back 0.10")[0]), 0.01) == ""
    assert f.near.sweep([(0.0, 0.01 * k / 4, 0.0) for k in range(5)], 0.01)  # 빈 곳 쪽으로 1 cm 다가가기


# ---- 가는 동안의 검사(agent_touch): 보고 자세가 떨리거나 AMCL이 고쳐진 것은 다가가는 것이 아니다 ----
def on_the_way(now, start, steps, touch=True):
    """start에서 떠난 단계의 길 위에서 now를 본다."""
    leg, = drive.parse(steps)
    me = SimpleNamespace(_agent_near=lambda m, t: now.near, params=SimpleNamespace(agent_touch=touch))
    ep = SimpleNamespace(road=tuple(drive.place(start.pose, q) for q in drive.shape(leg)), beside=start.near.beside())
    x, y, yaw = now.pose
    return ZoneTraffic._agent_watch_road(me, SimpleNamespace(x=x, y=y, yaw=yaw), ep, 0.0)


SHAKES = [(0.0, 0.010), (0.0, 0.018), (0.003, 0.014), (0.0, 0.0), (-0.004, 0.028)]  # 처음 믿은 어긋남은 (0, 0.014)


@pytest.mark.parametrize("gone", [0.0, 0.03, 0.07, 0.12])
def test_a_shaking_pose_does_not_stop_a_back_along_the_shelf(gone):
    start = beside(0.003, believed=(0.0, 0.014))
    seen = [beside(0.003, believed=b, x=MID_X - gone) for b in SHAKES]
    assert [on_the_way(f, start, "back 0.15") for f in seen] == [""] * len(SHAKES)
    assert any(on_the_way(f, start, "back 0.15", touch=False) for f in seen)  # 스위치를 끄면 전과 같다


def test_a_rest_of_the_road_that_gets_closer_is_still_stopped():
    """몸이 이미 옆으로 밀려 다가선 것은 로봇의 검사(pode_touch_guard)가 세운다. 여기서는 남은 길이 다가가는가를 본다."""
    start = beside(0.012, believed=(0.0, 0.014))
    there = MID_X - 0.05
    assert on_the_way(beside(0.012, believed=(0.0, 0.014), x=there), start, "back 0.15") == ""
    assert on_the_way(beside(0.012, believed=(0.0, 0.014), x=there, deg=-6), start, "back 0.15")  # 꼬리가 진열대로 간다
    tail = there - 0.076
    for off in (0.0, -0.05):  # 뒤에 새로 온 상자(몸 가운데 뒤, 옆으로 비낀 것)
        new = box(tail - 0.03 - 0.065, FACE_Y - SIDE_M - 0.012 + off)
        assert on_the_way(beside(0.012, believed=(0.0, 0.014), x=there, boxes=(new,)), start, "back 0.15")


def test_a_new_thing_on_the_road_as_laid_on_the_map_still_counts():
    """몸이 길에서 옆으로 2 cm 밀려난 때: 지금 몸 기준의 남은 길만 보면 비켜 가지만, 길로 돌아가면 닿는 상자."""
    start = beside(0.15)
    y = start.pose[1]
    new = box(MID_X - 0.05 - 0.076 - 0.03 - 0.065, y + SIDE_M + 0.011 + 0.05, ly=0.10)
    now = beside(0.17, x=MID_X - 0.05, boxes=(new,))
    assert now.near.sweep([(-0.01 * k, 0.0, 0.0) for k in range(11)], 0.01) == ""
    assert on_the_way(now, start, "back 0.15")


def test_a_road_that_leaves_the_shelf_and_comes_back_is_compared_with_the_start_of_the_step():
    """진열대 끝을 지나며 도는 길: 가운데에서는 멀어졌다가 조금 다가간다. 떠날 때보다 가깝지는 않다."""
    start, away = beside(0.004), beside(0.016)
    back_in = [(0.0, 0.001 * k, 0.0) for k in range(8)]  # 지금보다 7 mm 다가간다(떠날 때보다는 5 mm 멀다)
    assert away.near.sweep(back_in, 0.01)
    assert away.near.sweep(back_in, 0.01, was=start.near.beside()) == ""
    assert away.near.sweep([(0.0, 0.001 * k, 0.0) for k in range(17)], 0.01, was=start.near.beside())


# ---- 진열대가 두 줄로 보이는데 몸 옆 구간에는 뒷줄만 찍힌 것(12-24 두 대 장면 점검 H2: 로봇이 출발한 뒤 움직이지 않아 칸이 진열대와 나란하다) ----
@pytest.mark.parametrize("hidden", [(76, 86), (70, 90)])
def test_a_back_row_beside_the_body_stays_on_the_face_the_robot_sees(hidden):
    """지도 메시지의 칸 크기는 단정밀도라 두 줄의 간격이 묶는 한계(한 칸)와 소수점 끝자리에서 갈렸다: 원점을 조금씩 옮겨도 답은 같아야 한다."""
    pose, res, front, back = (1.13, 0.709, 0.0), float(np.float32(0.0125)), 83, 84  # 몸 중심에서 5.6 cm, 6.9 cm인 줄
    cells = frozenset({front * 160 + c for c in range(50, 112) if not hidden[0] <= c <= hidden[1]} | {back * 160 + c for c in range(66, 96)})
    for nudge in np.linspace(-1e-6, 1e-6, 81):
        near = NearView(LocalMap(LethalMap(res, -0.9875, -0.9875 + nudge, 160, 160, cells), pose), pose, V7)
        assert near.back(0.15) == "" and near.clearance()["back"] > 0.25, nudge
