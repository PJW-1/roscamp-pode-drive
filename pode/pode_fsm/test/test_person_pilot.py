"""옮긴 사람 회피 규칙(numpy)이 시뮬에서 판정한 원래 코드(torch)와 같은 답을 낸다. 답 파일은 tools/person_dodge/make_golden.py가 만든다."""
import json
import math
from pathlib import Path

import dodge_scenes as ds
import numpy as np
import pytest
from pode_fsm.person_band import WHEELS, segment_clearance
from pode_fsm.person_pilot import PersonPilot, boxes_from_grid
from pode_fsm.person_table import TableCfg, box_gap

GOLDEN = json.loads((Path(__file__).parent / "dodge_golden.json").read_text(encoding="utf-8"))["scenes"]


@pytest.mark.parametrize("name", list(ds.SCENES))
def test_the_ported_rule_gives_the_answers_of_the_judged_one(name):
    got, want = ds.summary(ds.play(ds.SCENES[name], ds.Ported())), GOLDEN[name]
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
