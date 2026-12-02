"""가장자리 한 바퀴(계획 6-1): 벽을 따라 몸 옆이 벽에서 edge_gap_m 떨어진 선, 다각형 쓸기 검사, 재연결 점."""
import math
from dataclasses import replace
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from fleet_core import coverage as cov
from fleet_core.coverage import CleanGrid, Params, coverage, edge_clear, make_plan, rounded
from fleet_core.fleet_map import load_fleet_map

REPO = Path(__file__).resolve().parents[3]
NAV2 = REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
LAYOUTS = ("v7", "d2")


@pytest.fixture(scope="module", params=LAYOUTS)
def layout_plan(request):
    return request.param, make_plan(load_fleet_map(request.param))


def _offset(params: Params) -> float:
    return cov.body_half_width() + params.edge_gap_m


def _wall(box, p) -> float:
    return min(p[0] - box[0], box[2] - p[0], p[1] - box[1], box[3] - p[1])


# ---- 발자국은 Nav2 local costmap의 다각형과 같다 ----
def test_footprint_matches_the_local_costmap():
    data = yaml.safe_load(NAV2.read_text(encoding="utf-8"))
    text = data["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
    assert [tuple(p) for p in yaml.safe_load(text)] == list(cov.FOOTPRINT)
    assert cov.body_half_width() == pytest.approx(0.056)


# ---- 가장자리 다리가 있고 모두 다각형 쓸기 검사를 통과한다 ----
def test_edge_legs_exist_and_pass_the_sweep(layout_plan):
    _, plan = layout_plan
    assert plan.edges
    for pts in plan.edges:
        assert edge_clear(plan.grid, pts, plan.params), pts
    assert cov.rounded_problems(plan) == []


# ---- 다리 양 끝은 원 검사를 통과하는 청소 격자 빈칸(제자리 회전과 재연결 자리) ----
def test_edge_legs_start_and_end_on_free_cells(layout_plan):
    _, plan = layout_plan
    free = cov.reached(plan.grid.free, plan.grid.cell(plan.start))
    for pts in plan.edges:
        for end in (pts[0], pts[-1]):
            i, j = plan.grid.cell(end)
            assert free[j, i] and cov.path_clear(plan.grid, [end]), end


# ---- 가장 벽에 붙는 곳은 몸 옆이 벽에서 목표 틈만큼(중심 0.056 + g) ----
def test_edge_runs_at_the_target_gap(layout_plan):
    _, plan = layout_plan
    want = _offset(plan.params)
    near = min(_wall(plan.grid.box, p) for pts in plan.edges for p in pts)
    assert near == pytest.approx(want, abs=1e-6)
    # 곧은 부분은 벽과 나란하다: 목표 거리에 놓인 점이 다리마다 둘 이상
    for pts in plan.edges:
        on = [p for p in pts if abs(_wall(plan.grid.box, p) - want) <= 1e-6]
        assert len(on) >= 2, pts


# ---- 지도에만 있는 경계(다른 구역, keepout_extra)와 진열대는 지금 여유를 지킨다 ----
def test_edge_keeps_the_old_margin_from_zones_and_shelves(layout_plan):
    _, plan = layout_plan
    for pts in plan.edges:
        for a, b in pairwise(rounded(pts, plan.params.turn_radius_m)):
            for rect, need in plan.grid.blocked:
                assert cov._segment_rect(a, b, rect) >= need - 1e-9, (rect, a, b)


# ---- 다리 길이: 벽을 따라 가는 부분은 edge_max_m 남짓 이하, min_edge_m 이상 ----
def test_edge_legs_are_cut_into_short_goals(layout_plan):
    _, plan = layout_plan
    p = plan.params
    for pts in plan.edges:
        span = cov.path_length(pts[1:-1])
        assert span >= p.min_edge_m - 2 * p.edge_dip_m - 1e-6
        # 모서리를 끼면 양쪽 벽 몫이 하나씩 들어간다
        assert span <= 2 * p.edge_max_m + 1e-6


# ---- 커버율: 가장자리를 더하면 HALL 바닥 기준이 오른다 ----
def test_edge_raises_hall_floor_coverage(layout_plan):
    layout, plan = layout_plan
    lanes, _ = coverage(plan)
    with_edge = cov.edge_coverage(plan)
    assert with_edge > lanes + (0.03 if layout == "v7" else 0.02)


# ---- 가장자리 파라미터는 줄과 줄 사이 이동을 바꾸지 않는다 ----
def test_edge_params_leave_the_lanes_alone():
    site = load_fleet_map("v7")
    plain = make_plan(site)
    other = make_plan(site, Params(edge_gap_m=0.04, edge_shelves=True, edge_max_m=0.4))
    assert plain.lines == other.lines and plain.transits == other.transits
    assert plain.edges != other.edges


# ---- 진열대 가장자리는 기본 끔. 켜면 진열대를 따라가는 다리가 더해진다 ----
def test_shelf_edges_are_off_by_default_and_add_legs_when_on():
    site = load_fleet_map("v7")
    plain = make_plan(site)
    shelves = make_plan(site, Params(edge_shelves=True))
    assert not Params().edge_shelves
    assert len(shelves.edges) > len(plain.edges)
    want = _offset(shelves.params)
    near = min(cov._point_rect(p, rect) for pts in shelves.edges for p in pts
               for rect in site.shelves)
    assert near == pytest.approx(want, abs=1e-6)
    for pts in shelves.edges:
        assert edge_clear(shelves.grid, pts, shelves.params, site.shelves), pts


# ---- 다각형 쓸기: 벽 가까이 곧게 가는 선 ----
def _box_site():
    zones = {"HALL": SimpleNamespace(id="HALL", rects=((0.0, 0.0, 2.0, 1.0),))}
    return SimpleNamespace(bounds=lambda: (0.0, 0.0, 2.0, 1.0), zones=zones, shelves=(),
                           sim_shelves=(), keepout_extra=())


@pytest.mark.parametrize(("gap", "correction", "ok"), [
    (0.086, 0.02, True),    # 몸 옆 0.056 + 보정 0.02 < 0.086
    (0.075, 0.02, False),   # 보정만큼 넓힌 옆이 벽을 넘는다
    (0.086, 0.04, False),   # 보정 상한이 크면 같은 선도 안 된다
    (0.060, 0.0, True),     # 보정 없이 몸 옆만이면 6 cm도 된다
])
def test_sweep_widens_the_body_by_the_correction(gap, correction, ok):
    grid = CleanGrid(_box_site(), Params())
    params = Params(edge_correction_m=correction)
    assert edge_clear(grid, [(0.5, gap), (1.5, gap)], params) is ok


def test_sweep_sees_the_rear_corner_on_a_turn():
    """벽 쪽으로 꺾는 선: 뒤 모서리(0.0845 m)가 벽에 닿는 자세를 본다."""
    grid = CleanGrid(_box_site(), Params())
    params = Params(edge_correction_m=0.0)
    assert edge_clear(grid, [(0.5, 0.2), (1.0, 0.2)], params)
    # 벽에서 0.07 m 선 위에서 곧장 벽으로 꺾으면 앞이 벽을 넘는다
    assert not edge_clear(grid, [(0.5, 0.07), (1.0, 0.07), (1.0, 0.0)], params)


# ---- 수치 기록: 새 기본값을 바꾸면 이 표도 본다 ----
def test_default_values():
    p = Params()
    assert (p.edge_gap_m, p.edge_correction_m, p.edge_shelves, p.edge_max_m, p.edge_dip_m,
            p.min_edge_m) == (0.03, 0.02, False, 0.60, 0.08, 0.20)
    assert replace(p, edge_gap_m=0.04).edge_gap_m == 0.04
    assert math.isclose(_offset(p), 0.086)


# ---- 저장된 좌표(0.1 mm)로도 가장자리 검사 통과 ----
def test_saved_edges_pass_the_sweep(layout_plan):
    layout, plan = layout_plan
    data = yaml.safe_load(cov.data_path(layout).read_text(encoding="utf-8"))
    assert len(data["edges"]) == len(plan.edges) and not data["edge_dropped"]
    for edge in data["edges"]:
        assert edge_clear(plan.grid, [tuple(p) for p in edge["points"]], plan.params)
    assert len(data["edge_transits"]) == len(plan.edges) + 1
