"""옮긴 사람 회피 규칙(numpy)이 시뮬에서 판정한 원래 코드(torch)와 같은 답을 낸다. 답 파일은 tools/person_dodge/make_golden.py가 만든다."""
import json
import math
from pathlib import Path

import dodge_scenes as ds
import numpy as np
import pytest
from pode_fsm.person_band import WHEELS, segment_clearance
from pode_fsm.person_follow import STILL_S
from pode_fsm.person_pilot import PersonPilot, boxes_from_grid, resample
from pode_fsm.person_table import TURN_M, PersonTable, TableCfg, box_gap, track

GOLDEN = json.loads((Path(__file__).parent / "dodge_golden.json").read_text(encoding="utf-8"))["scenes"]


@pytest.mark.parametrize("name", list(ds.SCENES))
def test_the_ported_rule_gives_the_answers_of_the_judged_one(name):
    got, want = ds.summary(ds.play(ds.SCENES[name], ds.Ported(ds.SCENES[name].movers))), GOLDEN[name]
    assert got["modes"] == want["modes"]
    np.testing.assert_allclose(got["values"], want["values"], atol=2e-6)


def test_the_scenes_use_every_answer_of_the_table():
    assert {m for s in GOLDEN.values() for _, m, _ in s["modes"]} == {"go", "slow", "stop", "back", "side", "help"}


def test_a_person_is_followed_by_the_lidar_after_leaving_the_camera_view():
    """옆 · 뒤는 카메라가 못 본다: 라이다 덩어리로 이어 가고, 추적한 자리가 참 자리와 가깝다."""
    p = PersonPilot(ds.BOXES, bounds=ds.BOUNDS)
    walk = ds.pacing((1.2, 0.56), (1.2, 0.68), 0.05)
    ok = []
    for i in range(160):
        t, yaw = i * 0.05, 0.0 if i < 40 else math.pi / 2  # 2초 뒤 로봇이 돌아 사람이 시야 밖으로 나간다
        here, who = (0.8, 0.58, yaw), walk(i * 0.05)
        if i % 2 == 0:
            r = ds.raycast(np.array(here[:2]), yaw + np.radians(np.arange(-180, 180)), ds.BOXES, who)
            p.scan(t, here, here, r, -math.pi, math.radians(1), (0.0, 0.0, 0.0))
            if i < 40:
                p.det(t, here, [("person", 0.36, who[1] - 0.58)])
        a = p.step(t, here, here)
        if i >= 80:
            ok.append(a.person is not None and math.dist(a.person, who) < 0.03)
    assert np.mean(ok) > 0.95 and a.unseen_s > 5.0


# ---- 카메라가 말하지 않은 움직이는 것(movers) ----
def watch(p, walk, here=(0.8, 0.58, 0.0), n=60, robots=()):
    """서 있는 로봇이 스캔만 받는다. 스텝마다 (답, 참 자리)."""
    out = []
    p.robots = list(robots)
    for i in range(n):
        t, who = i * 0.1, walk(i * 0.1)
        r = ds.raycast(np.array(here[:2]), here[2] + np.radians(np.arange(-180, 180)), ds.BOXES, who)
        p.scan(t, here, here, r, -math.pi, math.radians(1), (0.0, 0.0, 0.0))
        out.append((p.step(t, here, here), who))
    return out


def test_something_that_walks_unseen_by_the_camera_is_followed_only_when_asked():
    walk = ds.pacing((0.8, 0.95), (0.8, 0.70), 0.06)  # 로봇의 바로 옆(90도)에서 다가온다
    assert all(a.person is None and not a.guess for a, _ in watch(PersonPilot(ds.BOXES, bounds=ds.BOUNDS), walk, (0.8, 0.45, 0.0), 40))
    walk = ds.pacing((0.95, 0.45), (0.95, 0.70), 0.06)
    got = watch(PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True), walk, n=40)
    first = next(i for i, (a, _) in enumerate(got) if a.person is not None)
    assert first <= 16  # 5 cm 옮기는 0.9 s와 다섯 번 더 재는 시간
    assert all(a.guess and math.dist(a.person, who) < 0.03 for a, who in got[first:])


def test_what_stands_still_and_other_robots_are_not_taken_for_walkers():
    for walk, robots in ((ds.standing(0.95, 0.58), ()), (ds.pacing((0.95, 0.45), (0.95, 0.70), 0.06), "at")):
        p = PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True)
        for i in range(60):
            t, who, here = i * 0.1, walk(i * 0.1), (0.8, 0.58, 0.0)
            p.robots = [tuple(who)] if robots else []
            r = ds.raycast(np.array(here[:2]), np.radians(np.arange(-180, 180)), ds.BOXES, who)
            p.scan(t, here, here, r, -math.pi, math.radians(1), (0.0, 0.0, 0.0))
            assert p.step(t, here, here).person is None


def test_a_walker_the_camera_names_is_no_longer_a_guess_and_one_it_calls_an_object_is_dropped():
    walk = ds.pacing((1.05, 0.45), (1.05, 0.70), 0.06)
    for kind in ("person", "object"):
        p, here = PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True), (0.8, 0.58, 0.0)
        got = watch(p, walk, n=20)[-1][0]
        assert got.guess and got.person is not None
        for i in range(20, 23):
            t, who = i * 0.1, walk(i * 0.1)
            p.scan(t, here, here, ds.raycast(np.array(here[:2]), np.radians(np.arange(-180, 180)), ds.BOXES, who), -math.pi,
                   math.radians(1), (0.0, 0.0, 0.0))
            p.det(t, here, [(kind, who[0] - 0.04 - here[0], who[1] - here[1])])
            got = p.step(t, here, here)
        assert not got.guess and (got.person is not None) == (kind == "person")


def test_a_walker_seen_so_far_is_kept_when_the_map_frame_is_corrected():
    """추적의 틀을 다시 맞춰도(위치 추정이 크게 고쳐짐) 후보의 처음 자리가 함께 옮겨져, 서 있는 것이 걸은 것으로 보이지 않는다."""
    for walk, moves in ((ds.standing(0.95, 0.58), False), (ds.pacing((0.95, 0.45), (0.95, 0.70), 0.06), True)):
        p, here, first = PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True), (0.8, 0.58, 0.0), None
        for i in range(20):
            t, who = i * 0.1, walk(i * 0.1)
            map_ = here if i < 5 else (0.8, 0.52, 0.0)
            r = ds.raycast(np.array(here[:2]), np.radians(np.arange(-180, 180)), ds.BOXES, who)
            p.scan(t, here, map_, r, -math.pi, math.radians(1), (0.0, 0.0, 0.0))
            if p.step(t, here, map_).person is not None and first is None:
                first = i
        assert (first is not None) is moves and (first is None or first <= 16)


def past_the_shelf(still_s, walk, n):
    """급행 길을 서쪽으로 가다 진열대 끝에서 선다. 진열대에 가려 있던 상자가 드러나며 가장 가까운 점이 옮겨 간다(주문 판 dock_1에서 네 번).
    스텝마다 사람으로 본 것: "" 없음, "box" 상자, "person" 참 사람."""
    p, boxes, x, out = PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True, still_s=still_s), np.vstack((ds.BOXES, (0.29, 0.395, 0.43, 0.485))), 1.15, []
    for i in range(n):
        t, x = i * 0.1, max(x - 0.012, 0.68)
        here, who = (x, 0.887, math.pi), walk(t)
        r = ds.raycast(np.array(here[:2]), here[2] + np.radians(np.arange(-180, 180)), boxes, np.array(who))
        p.scan(t, here, here, r, -math.pi, math.radians(1), (0.0, 0.0, 0.0))
        got = p.step(t, here, here).person
        out.append("" if got is None else "person" if math.dist(got, who) < 0.1 else "box")
    return out


def test_a_box_taken_for_a_walker_is_let_go_so_that_the_one_track_is_free_for_a_real_one():
    def walk(t):  # 8초 뒤 옆에서 걸어 나온다
        return (0.2, 0.3) if t < 8.0 else (0.2 + 0.06 * (t - 8.0), 0.75)

    old, new = past_the_shelf(0.0, walk, 125), past_the_shelf(STILL_S, walk, 125)
    assert old.count("box") > 80 and "person" not in old  # 원래 추적기는 상자를 쥔 채 사람을 못 본다
    assert 0 < new.count("box") <= 17 and "box" not in new[60:]
    assert all(v == "person" for v in new[105:])


@pytest.mark.parametrize("speed", [0.045, 0.06])
def test_a_slow_walker_is_not_let_go(speed):
    caught = 0
    for far in (0.12, 0.16, 0.22, 0.30):
        for deg in (0, 60, 90, 150):
            way = np.array((math.cos(math.radians(deg)), math.sin(math.radians(deg))))

            def walk(t, far=far, way=way):
                return np.array((0.8 + far, 0.58)) + way * (speed * t - 0.08)

            old, new = ([a.person is not None for a, _ in watch(PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True, still_s=s), walk, n=40)]
                        for s in (0.0, STILL_S))
            assert new == old
            caught += any(old)
    assert caught >= 12  # 열여섯 가운데. 나머지는 원래 추적기도 못 잡는다


def test_a_walker_that_stops_is_let_go_unless_the_camera_named_it_and_is_caught_again_when_it_walks():
    def walk(t):  # 1.5초 걷고 3초 섰다가 다시 걷는다
        return np.array((0.95, 0.45 + 0.06 * (min(t, 1.5) + max(t - 4.5, 0.0))))

    p = PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True, still_s=STILL_S)
    seen = [a.person is not None for a, _ in watch(p, walk, n=70)]
    assert seen[15] and not any(seen[35:45]) and all(seen[65:])  # 다시 걷고 2초 안에 잡는다
    p, here = PersonPilot(ds.BOXES, bounds=ds.BOUNDS, movers=True, still_s=STILL_S), (0.8, 0.58, 0.0)
    for i in range(45):
        t, who = i * 0.1, walk(i * 0.1)
        p.scan(t, here, here, ds.raycast(np.array(here[:2]), np.radians(np.arange(-180, 180)), ds.BOXES, who), -math.pi, math.radians(1), (0.0, 0.0, 0.0))
        if 12 <= i < 16:
            p.det(t, here, [("person", who[0] - 0.04 - here[0], who[1] - here[1])])
        got = p.step(t, here, here)
    assert got.person is not None and not got.guess


# ---- 피한 자리에서 제자리로 돌 수 있는 틈 ----
def shelf_gap(x, y):
    return float(np.hypot(np.maximum(np.maximum(ds.BOXES[:, 0] - x, x - ds.BOXES[:, 2]), 0.0),
                          np.maximum(np.maximum(ds.BOXES[:, 1] - y, y - ds.BOXES[:, 3]), 0.0)).min())


def dodge(cfg, start, walk, vel, end, steps=120):
    """참 자리로 대응표만 닫힌 고리로 돌린다. 규칙이 비키기를 마치고 Nav2나 관제에 넘긴 자리의 (중심에서 벽 · 진열대까지 거리, 사람 중심까지 가장 가까웠던 거리)."""
    table = PersonTable(ds.DT, ds.BOXES, cfg)
    path, cum = resample([start[:2], end])
    x, y, yaw = start
    people, began = [], False
    for i in range(steps):
        who, xy = walk(i * ds.DT), np.array((x, y))
        people.append(math.dist((x, y), who))
        a = np.radians(np.arange(360))
        r = np.minimum(ds.raycast(xy, a, ds.BOXES, who), 3.0)
        v, w = table.step(track(math.atan2(end[1] - y, end[0] - x) - yaw, ds.CAP), path, cum, 0, xy, yaw, ds.CAP, who, np.array(vel), True,
                          xy + r[:, None] * np.stack((np.cos(a), np.sin(a)), -1))
        if table.mode not in ("back", "side"):
            if began and table.mode in ("go", "help"):
                break  # Nav2에 돌려주거나 관제에 넘긴다
            continue
        began = True
        x, y, yaw = x + ds.DT * v * math.cos(yaw), y + ds.DT * v * math.sin(yaw), yaw + ds.DT * w
    assert began and i < steps - 1
    return shelf_gap(x, y), min(people)


# 주문 판 dock_1의 456.9초: 규칙이 진열대 옆 8.2 ~ 8.4 cm에 로봇을 세웠고, 이어받은 Nav2가 그 자리에서 돌다 0.1 cm 닿았다(돌 때 몸의 뒤 모서리가
# 8.45 cm까지 나온다). 사람은 진열대 틈에서 내려오는 중이다
@pytest.mark.parametrize("x", [1.224, 1.235, 1.25])
def test_it_steps_aside_to_where_it_can_still_turn_on_the_spot(x):
    scene = (x, 0.282, 0.0), lambda t: np.array((1.139, max(0.385 - 0.06 * t, 0.31))), (0.0, -0.06), (1.6, 0.282)
    old, before = dodge(TableCfg(wheels=WHEELS), *scene)
    new, person = dodge(TableCfg(wheels=WHEELS, turn_m=TURN_M), *scene)
    assert old < 0.0845 < new  # 기다림이 이어지면(첫 번째) 넓히기를 마치지 않고 넘긴다. 그래도 돌 수는 있는 자리다
    assert x < 1.23 or new > 0.0945
    assert person > before - 0.01


def after_a_side_step(who, end, steps):
    """진열대 옆에서 피한 뒤, 바퀴가 막혀 그 자리에서 못 움직이는 로봇. 위험은 지나갔고 사람은 who에 서 있다. 스텝마다 (대응, 넘김)."""
    table, here = PersonTable(ds.DT, ds.BOXES, TableCfg(wheels=WHEELS, turn_m=TURN_M)), (1.30, 0.281, 0.0)
    table.moved = True
    path, cum = resample([here[:2], end])
    a = np.radians(np.arange(360))
    r = np.minimum(ds.raycast(np.array(here[:2]), a, ds.BOXES, np.array(who)), 3.0)
    pts, out = np.array(here[:2]) + r[:, None] * np.stack((np.cos(a), np.sin(a)), -1), []
    for _ in range(steps):
        table.step(track(0.0, ds.CAP), path, cum, 0, np.array(here[:2]), 0.0, ds.CAP, np.array(who), np.zeros(2), True, pts)
        out.append((table.mode, table.help))
    return out


def test_making_room_to_turn_gives_up_when_the_robot_does_not_move():
    got = after_a_side_step((1.0, 0.60), (1.9, 0.281), 80)
    assert got[0][0] in ("back", "side") and got[-1][0] == "go"
    assert sum(m != "go" for m, _ in got) * ds.DT <= 2.1


def test_making_room_to_turn_does_not_delay_the_wait_or_the_handover():
    got = after_a_side_step((1.60, 0.281), (1.9, 0.281), 80)
    assert all(m == "stop" for m, _ in got[:55]) and got[-1] == ("help", True)


def test_it_does_not_go_on_moving_where_no_place_is_wider():
    """위쪽 통로는 폭이 18.6 cm라 가운데에서도 9.3 cm뿐이다: 위험이 지나가면 바로 돌려준다."""
    gap, _ = dodge(TableCfg(wheels=WHEELS, turn_m=TURN_M), (1.0, 0.887, 0.0), lambda t: np.array((1.30 - 0.08 * min(t, 1.5), 0.887)), (-0.08, 0.0),
                   (1.5, 0.887))
    assert gap > 0.088


def test_the_wait_is_counted_in_time_not_in_steps():
    """제어 박자가 절반으로 느려져도 3초에 넘긴다."""
    at = {}
    for dt in (0.05, 0.1):
        p = PersonPilot(ds.BOXES, bounds=ds.BOUNDS)
        here, who = (0.8, 0.58, 0.0), np.array((1.2, 0.58))
        p.set_path([(0.8, 0.58), (1.75, 0.58)])
        for i in range(round(6 / dt)):
            t = i * dt
            r = ds.raycast(np.array(here[:2]), np.radians(np.arange(-180, 180)), ds.BOXES, who)
            p.scan(t, here, here, r, -math.pi, math.radians(1), (0.0, 0.0, 0.0))
            p.det(t, here, [("person", 0.36, 0.0)])
            p.pace(dt)
            a = p.step(t, here, here)
            if a.mode == "stop":
                at.setdefault((dt, "stop"), t)
            if a.help:
                at.setdefault((dt, "help"), t)
    for dt in (0.05, 0.1):
        assert at[dt, "help"] - at[dt, "stop"] == pytest.approx(3.0, abs=0.11)


def test_the_boxes_of_a_grid_cover_its_occupied_cells_once():
    rng = np.random.default_rng(3)
    g = np.where(rng.random((30, 40)) < 0.3, 100, 0)
    g[5:9, 10:20] = -1
    boxes = boxes_from_grid(g.ravel(), 40, 30, 0.05, -1.0, 2.0)
    seen = np.zeros_like(g)
    for x0, y0, x1, y1 in np.round((boxes - (-1.0, 2.0, -1.0, 2.0)) / 0.05).astype(int):
        seen[y0:y1, x0:x1] += 1
    assert (seen == (g == 100)).all()
    assert len(boxes_from_grid(np.zeros(12), 4, 3, 0.05, 0.0, 0.0)) == 0


def test_the_wheels_stick_out_of_the_body_only_beside_the_axle():
    body, real = TableCfg(), TableCfg(wheels=WHEELS)

    def gaps(x, y):
        a, b = np.array((x, y - 0.2)), np.array((x, y))
        at = np.zeros(2), np.array(0.0)
        return [(float(box_gap(x, y, 0.0, 0.0, 0.0, c)), float(segment_clearance(*at, a, b, c.wheels) if y < 0 else segment_clearance(*at, b, b, c.wheels)))
                for c in (body, real)]

    for y in (0.10, -0.10):
        assert np.allclose(gaps(0.0, y), [(0.053,) * 2, (0.044,) * 2])
    assert np.allclose(gaps(0.10, 0.0), [(0.0613,) * 2] * 2)  # 앞은 그대로
    assert PersonPilot(ds.BOXES, cfg=real).table.band.spec.wheels == WHEELS and PersonPilot(ds.BOXES).table.band.spec.wheels is None


def test_a_box_that_is_not_on_the_map_closes_the_way_ahead():
    for box, free in ((None, True), ((1.0, 0.5, 1.1, 0.66), False)):
        p, here = PersonPilot(ds.BOXES, bounds=ds.BOUNDS), (0.85, 0.58, 0.0)
        boxes = ds.BOXES if box is None else np.vstack((ds.BOXES, box))
        p.scan(0.0, here, here, ds.raycast(np.array(here[:2]), np.radians(np.arange(-180, 180)), boxes, None), -math.pi, math.radians(1),
               (0.0, 0.0, 0.0))
        p.step(0.0, here, here)
        assert p.clear_ahead(here, 0.12, 0.0) is free
