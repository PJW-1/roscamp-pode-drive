"""clean_avoid 헤드리스: v7 가짜 세계에 청소 로봇 혼자, 바닥 물체를 비용 지도로 바꿔 관제에 1 s마다 넣는다.

Nav2 전역 비용 지도 대신 물체 원 안에 중심이 든 0.025 m 칸을 치명 칸으로 찍는다(벽 · 진열대는 찍지 않는다:
clean_avoid는 청소 격자 바닥 밖 칸을 보지 않는다). 스위치를 켠 청소 로봇이 물체 앞에서 닿기 전에 멈추고,
같은 줄 너머로 돌아가거나 남은 줄을 건너뛰고, 바퀴를 끝내는지 본다.
"""
from __future__ import annotations

import math
import re

import pytest
from fake_robots.world import Obstacle
from fake_robots.world.world import ZoneWorld
from fleet_core.fleet_map import load_fleet_map

CLEANER = "pode3"
RES = 0.025


def _costmap(w, obstacles):
    # 청소 격자 상자는 지도 경계(coverage.CleanGrid.box = site.bounds()). 교통 층 안쪽은 읽지 않는다(test_fms_boundary)
    x0, y0, x1, y1 = load_fleet_map("v7").bounds()
    ox, oy = x0 - 0.05, y0 - 0.05
    width, height = math.ceil((x1 - x0 + 0.1) / RES), math.ceil((y1 - y0 + 0.1) / RES)
    cells = []
    for j in range(height):
        for i in range(width):
            cx, cy = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            if any(o.t0 <= w.t < o.t1 and math.hypot(cx - o.x, cy - o.y) <= o.radius for o in obstacles):
                cells.append(j * width + i)
    runs = []
    for c in cells:
        if runs and runs[-1][0] + runs[-1][1] == c:
            runs[-1][1] += 1
        else:
            runs.append([c, 1])
    return RES, ox, oy, width, height, [tuple(r) for r in runs]


def _run(obstacles, until_s=700.0, **over):
    w = ZoneWorld(layout="v7", seed=1, robots={CLEANER: "P-1"}, cleaners=(CLEANER,), orders=[],
                  injections=list(obstacles), overrides={"clean_avoid": True, **over})
    feed_at = 0.0
    while w.t < until_s and not any(e.code == "CLEAN_LAP_DONE" for _, e in w.events):
        if w.t >= feed_at:
            w.manager.on_costmap(CLEANER, *_costmap(w, obstacles))
            feed_at = w.t + 1.0
        w.step()
    return w


def _mine(w):
    return [(t, e) for t, e in w.events if e.robot == CLEANER]


@pytest.fixture(scope="module")
def around():
    # 서쪽 넓은 곳 넷째 줄(줄 3, y 0.5875) 위: test_world_cleaner의 물체와 같은 자리
    return _run([Obstacle(0.35, 0.5875, 0.05)])


def test_the_cleaner_stops_before_the_object_and_goes_around_it(around):
    w = around
    codes = [e.code for _, e in _mine(w)]
    assert "CLEAN_AVOID_STOP" in codes and "CLEAN_AVOID_AROUND" in codes
    # 줄 위 물체 앞에서 관제가 먼저 세운다: 로봇이 물체 앞에서 막혀 기다리는 흐름은 없다
    assert "BLOCKED_WAIT" not in codes and "CLEAN_DETOUR" not in codes
    # 물체(y 0.5375 ~ 0.6375)는 줄 3 위에 있고 줄 2(y 0.4875)의 몸 자리(0.085 m)에도 들어간다: 먼저 만난 줄에서 선다
    stop = next(e for _, e in _mine(w) if e.code == "CLEAN_AVOID_STOP")
    assert stop.detail.split(":")[0] in ("line 2", "line 3")
    x, y = map(float, re.search(r"lethal ahead at \(([-\d.]+), ([-\d.]+)\)", stop.detail).groups())
    assert math.hypot(x - 0.35, y - 0.5875) <= 0.05 + RES
    assert not w.violations


def test_the_lap_finishes_with_the_gap_kept_and_no_stuck(around):
    w = around
    codes = [e.code for _, e in _mine(w)]
    assert "CLEAN_LAP_DONE" in codes and "CLEAN_STUCK" not in codes
    assert "CLEAN_AVOID_GAP" in codes


def _span(detail):
    m = re.match(r"line (\d+) \(([-\d.]+), ([-\d.]+)\)-\(([-\d.]+), ([-\d.]+)\)", detail)
    return None if m is None else m.groups()


def test_an_object_to_the_end_of_the_line_skips_the_rest_and_gives_up_after_one_retry():
    # 줄 0(y 0.3125, 0.1375 → 0.5875) 끝을 막는 물체: 너머에 몸 들어갈 자리가 없다(줄 1 시작도 막을 수 있다)
    w = _run([Obstacle(0.50, 0.3125, 0.06)])
    mine = [e for _, e in _mine(w)]
    codes = [e.code for e in mine]
    assert "CLEAN_AVOID_STOP" in codes
    assert not [e for e in mine if e.code == "CLEAN_AVOID_AROUND" and e.detail.startswith("line 0:")]
    gaps = {_span(e.detail) for e in mine if e.code == "CLEAN_AVOID_GAP"}
    retries = [_span(e.detail) for e in mine if e.code == "CLEAN_AVOID_RETRY"]
    skipped = [_span(e.detail) for e in mine if e.code == "CLEAN_SKIPPED"]
    assert any(g[0] == "0" for g in gaps)
    # 남긴 구간마다 다시 시도 한 번, 그래도 막혀 CLEAN_SKIPPED 한 번(구간은 기록된 그대로)
    assert sorted(retries) == sorted(gaps)
    assert sorted(skipped) == sorted(gaps)
    assert "CLEAN_LAP_DONE" in codes and "CLEAN_STUCK" not in codes
    assert not w.violations


def test_nav2_avoid_reaches_the_lines_beyond_an_object_below_the_shelf():
    # 12-14 8단계 실물 자리: 북쪽 진열대 바로 아래 물체. 끄면 줄 6의 돌아가는 다리가 금지 구역 띠로 거절된다
    below = [Obstacle(1.10, 0.605, 0.04)]
    off, on = _run(below), _run(below, clean_nav2_avoid=True)
    refused = [e.detail for _, e in _mine(off) if e.code == "CLEAN_AVOID_GAP" and "keepout" in e.detail]
    assert any(d.startswith("line 6 ") for d in refused)
    codes = [e.code for _, e in _mine(on)]
    assert "CLEAN_LAP_DONE" in codes and "CLEAN_STUCK" not in codes and not on.violations
    assert not any("keepout" in e.detail for _, e in _mine(on) if e.code == "CLEAN_AVOID_GAP")

    def missed(w):
        spans = [_span(e.detail) for _, e in _mine(w) if e.code == "CLEAN_SKIPPED"]
        return sum(math.dist((float(a), float(b)), (float(c), float(d))) for _, a, b, c, d in spans)

    assert missed(on) < missed(off)
