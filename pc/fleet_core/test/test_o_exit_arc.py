"""출고 도크 O를 나서는 원호 길(G15, 관제 파라미터 o_exit_arc, 기본 끔).

예전 out_out은 O에서 서남서(195도)로 꺾어 나간 뒤 (0.18, 0.854)에서 75도 꺾는다.
원호 길은 O에서 서쪽을 본 채 바로 반지름 0.14로 왼쪽(남쪽)으로 돌고 그 접선으로 O_OUT에 닿는다.
지도 variants.o_exit_arc가 out_out 점만 바꾼다.
몸 여유는 nav2_params local footprint로 잰다(설명과 숫자는 results/2026-12-06/o_exit_arc/README.md).
"""
import copy
import math
from dataclasses import replace
from itertools import pairwise

import pytest
import yaml
from fleet_core.common.commands import MoveCmd, MoveOrderCmd
from fleet_core.common.params import DEFAULT_PARAMS, load_params
from fleet_core.fleet_map import FleetMap, FleetMapError, load_fleet_map
from fleet_core.fleet_map.fleet_map import DATA
from zone_harness import Harness

# nav2_params.yaml local_costmap footprint(base_footprint 틀, 회전 중심이 앞쪽)
FOOTPRINT = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
             (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049),
             (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]
DOCK_O = (0.285, 0.882)
OLD_POINTS = [DOCK_O, (0.18, 0.854), (0.18, 0.62)]
ARC_RADIUS_M = 0.14
ARC_CENTRE = (DOCK_O[0], DOCK_O[1] - ARC_RADIUS_M)


def body_gaps(x, y, yaw, site):
    """몸 꼭짓점과 북쪽, 서쪽 벽(지도 bounds, 단차 면) 사이."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(x + fx * c - fy * s, y + fx * s + fy * c) for fx, fy in FOOTPRINT]
    x0, _, _, y1 = site.bounds()
    return y1 - max(p[1] for p in pts), min(p[0] for p in pts) - x0


def swept_gaps(points, site, start_yaw=math.pi, step_deg=1.0):
    """길을 따라 몸이 길 방향을 본다. 꺾는 점에서는 제자리에서 돈다.

    출발 자세 start_yaw에서 첫 구간 방향까지 도는 것도 넣는다."""
    north = west = math.inf
    yaw = start_yaw
    for a, b in pairwise(points):
        want = math.atan2(b[1] - a[1], b[0] - a[0])
        turn = math.remainder(want - yaw, math.tau)
        n = max(1, math.ceil(abs(math.degrees(turn)) / step_deg))
        for k in range(n + 1):
            gn, gw = body_gaps(*a, yaw + turn * k / n, site)
            north, west = min(north, gn), min(west, gw)
        yaw = want
        for k in range(21):
            x, y = a[0] + (b[0] - a[0]) * k / 20, a[1] + (b[1] - a[1]) * k / 20
            gn, gw = body_gaps(x, y, yaw, site)
            north, west = min(north, gn), min(west, gw)
    return north, west


@pytest.fixture(scope="module")
def site():
    return load_fleet_map("v7")


@pytest.fixture(scope="module")
def arc_site(site):
    return site.variant("o_exit_arc")


def test_the_arc_is_off_by_default():
    assert load_params().o_exit_arc is False
    data = yaml.safe_load(DEFAULT_PARAMS.read_text(encoding="utf-8"))
    assert data["o_exit_arc"] is False


def test_the_default_map_keeps_the_old_exit(site):
    assert list(site.edge("O", "O_OUT").points) == OLD_POINTS
    assert site.variants == ()


def test_the_variant_changes_only_the_exit_path(site, arc_site):
    assert arc_site.variants == ("o_exit_arc",)
    changed = [(e.a, e.b) for e in site.edges() if arc_site.edge(e.a, e.b).points != e.points]
    assert changed == [("O", "O_OUT")]
    assert arc_site.nodes == site.nodes and arc_site.zones == site.zones
    old, new = site.edge("O", "O_OUT"), arc_site.edge("O", "O_OUT")
    # 같은 구역을 같은 차례로 지난다: 잠그는 구역(OUT_DOCK)과 HALL 밖으로 나가지 않는다
    assert new.zones == old.zones == ("OUT_DOCK", "HALL")
    assert new.mode == old.mode and new.path == "out_out"


def test_the_arc_leaves_o_facing_west_and_is_tangent_at_both_ends(arc_site):
    pts = list(arc_site.edge("O", "O_OUT").points)
    assert pts[0] == DOCK_O and pts[-1] == (0.18, 0.62)
    bends = pts[1:-1]
    # 꺾는 점은 모두 중심 (0.285, 0.742), 반지름 0.14 원 위다
    for p in bends:
        assert math.dist(p, ARC_CENTRE) == pytest.approx(ARC_RADIUS_M, abs=1e-3), p
    # O에서 첫 구간은 서쪽에서 반 꺾음(5도 나누기의 반) 안이다: 서쪽을 보고 선 몸이 꺾지 않고 나선다
    first = math.degrees(math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])) % 360
    assert 180.0 < first <= 183.0
    # 이웃 구간 사이 꺾임은 5도에 점 반올림(0.1 mm) 몫을 더한 6도 이하다
    # (제자리 회전을 부르는 0.70 rad보다 훨씬 작다)
    turns = [abs(math.degrees(math.remainder(
        math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0]), math.tau)))
        for a, b, c in zip(pts, pts[1:], pts[2:], strict=False)]
    assert max(turns) <= 6.0, turns
    # 마지막 직선은 원의 접선이다
    last = bends[-1]
    radial = (last[0] - ARC_CENTRE[0], last[1] - ARC_CENTRE[1])
    tangent = (pts[-1][0] - last[0], pts[-1][1] - last[1])
    assert abs(radial[0] * tangent[0] + radial[1] * tangent[1]) / math.hypot(*tangent) < 2e-3


def test_the_arc_body_stays_further_from_the_wall_than_the_old_exit(site, arc_site):
    old_north, old_west = swept_gaps(site.edge("O", "O_OUT").points, site)
    new_north, new_west = swept_gaps(arc_site.edge("O", "O_OUT").points, site)
    # 예전 길: O에서 195도로 꺾는 15도 제자리 회전에서 3.64 cm(곧게 선 몸은 4.20 cm)
    assert old_north == pytest.approx(0.0364, abs=5e-4)
    assert new_north > old_north
    assert new_north >= 0.039
    assert new_west >= 0.08 and old_west >= 0.08


def test_unknown_variant_and_unknown_path_are_refused(site):
    with pytest.raises(FleetMapError, match="variant"):
        site.variant("nope")
    data = yaml.safe_load((DATA / "fleet_map_v7.yaml").read_text(encoding="utf-8"))
    bad = copy.deepcopy(data)
    bad["variants"]["o_exit_arc"]["paths"]["no_such_path"] = {"points": ["O", "O_OUT"]}
    with pytest.raises(FleetMapError, match="no_such_path"):
        FleetMap(bad, variants=("o_exit_arc",))
    bad = copy.deepcopy(data)
    bad["variants"]["o_exit_arc"]["nodes"] = {}
    with pytest.raises(FleetMapError, match="paths"):
        FleetMap(bad, variants=("o_exit_arc",))
    # 갈래는 점만 바꾼다: reverse, two_way 같은 다른 속성은 받지 않는다
    bad = copy.deepcopy(data)
    bad["variants"]["o_exit_arc"]["paths"]["out_out"]["two_way"] = True
    with pytest.raises(FleetMapError, match="points"):
        FleetMap(bad, variants=("o_exit_arc",))


def test_a_variant_keeps_the_other_settings_of_the_path(site):
    """후진 경로(bay_in_1, reverse)의 점만 바꾼 갈래는 후진 경로로 남는다."""
    data = yaml.safe_load((DATA / "fleet_map_v7.yaml").read_text(encoding="utf-8"))
    data["variants"]["o_exit_arc"]["paths"]["bay_in_1"] = {"points": ["E-1", [0.12, 0.17], "P-1"]}
    changed = FleetMap(data, variants=("o_exit_arc",)).edge("E-1", "P-1")
    assert changed.mode == site.edge("E-1", "P-1").mode == "retreat"
    assert changed.points == ((0.12, 0.24), (0.12, 0.17), (0.12, 0.10))


def _exit_path(arc: bool, order_model: bool):
    world = Harness(layout="v7", starts={"pode1": "O"},
                    params=replace(load_params(), use_order_model=order_model, o_exit_arc=arc))
    world.report()
    out = world.call("OUTBOUND", "pode1")
    assert world.run_until(lambda: world.result_of(out), 30.0)
    since = len(world.commands)
    world.traffic.on_release("pode1")
    bot = world.bots["pode1"]
    assert world.run_until(lambda: bot.y < 0.66, 30.0), world.log[-20:]
    assert not world.problems, world.problems
    sent = []
    for c in world.commands[since:]:
        if c.robot != "pode1":
            continue
        if isinstance(c, MoveCmd) and c.target_id == "O_OUT":
            sent.append(c.path)
        elif isinstance(c, MoveOrderCmd):
            sent += [seg.path for seg in (*c.base, *c.horizon) if seg.end_node == "O_OUT"]
    assert sent, world.log[-20:]
    return [(x, y) for x, y, _ in sent[0]]


@pytest.mark.parametrize("order_model", [False, True])
def test_the_fleet_sends_the_arc_only_when_the_param_is_on(site, arc_site, order_model):
    assert _exit_path(False, order_model) == pytest.approx(list(site.edge("O", "O_OUT").points))
    assert _exit_path(True, order_model) == pytest.approx(list(arc_site.edge("O", "O_OUT").points))
