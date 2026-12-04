"""계획 시간 측정 도구(tools/real_pode/plan_bench.py)의 순수 함수. ROS 없이 돈다."""
import copy
import importlib.util
import math
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
NAV_CONFIG = ROOT / "pode" / "pode_nav_config"
NAV2 = yaml.safe_load((NAV_CONFIG / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))
SMAC_DIR = NAV_CONFIG / "params" / "smac_lattice"
SMAC = yaml.safe_load((SMAC_DIR / "smac_lattice.yaml").read_text(encoding="utf-8"))
FLEET_MAP = ROOT / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_map_v7.yaml"
MAP = ROOT / "tools" / "real_pode" / "maps" / "arena_v7_a.yaml"


def _module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bench = _module("plan_bench", ROOT / "tools" / "real_pode" / "plan_bench.py")
owners = _module("pode_nav_params", NAV_CONFIG / "launch" / "pode_nav_params.py")


def test_path_length_and_percentile():
    assert bench.path_length([(0, 0), (3, 4), (3, 5)]) == pytest.approx(6.0)
    assert bench.path_length([]) == 0
    assert bench.percentile([], 95) is None
    assert bench.percentile(list(range(1, 21)), 95) == 19
    assert bench.percentile([5.0], 50) == 5.0


def test_the_copied_nodes_are_the_fleet_map_v7_nodes():
    nodes = yaml.safe_load(FLEET_MAP.read_text(encoding="utf-8"))["nodes"]
    for name, copied in bench.NODES.items():
        assert copied == {k: nodes[name][k] for k in ("x", "y", "yaw_deg") if k in nodes[name]}


def test_every_default_pair_names_known_nodes_and_uses_their_yaw():
    nodes = bench.NODES
    for pair in bench.PAIRS:
        bench.pair_poses(nodes, pair)
    start, goal = bench.pair_poses(nodes, "O_OUT:E-3")
    # O_OUT은 yaw가 없어 E-3 쪽을 보고, E-3은 지도 yaw 90도로 선다
    assert start[2] == pytest.approx(math.atan2(0.24 - 0.62, 0.64 - 0.18))
    assert goal[2] == pytest.approx(math.pi / 2)
    with pytest.raises(ValueError, match="unknown node"):
        bench.pair_poses(nodes, "O_OUT:NOWHERE")


def test_navfn_params_keep_the_robot_planner_and_drop_the_scan_layer():
    params = bench.bench_params(NAV2, "navfn")
    assert params["planner_server"] == NAV2["planner_server"]
    gc = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert gc["plugins"] == ["static_layer", "inflation_layer"]
    assert "obstacle_layer" not in gc and gc["static_layer"]["map_topic"] == "/map"
    robot = NAV2["global_costmap"]["global_costmap"]["ros__parameters"]
    for key in ("footprint", "footprint_padding", "resolution", "inflation_layer"):
        assert gc[key] == robot[key]
    assert NAV2["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"][1] == (
        "obstacle_layer")  # 원본은 그대로


@pytest.mark.parametrize("lattice", [None, "diff_2p5cm_r0p20.json"])
def test_smac_params_are_the_launch_overlay(lattice):
    params = bench.bench_params(NAV2, "smac_lattice", owners, SMAC, SMAC_DIR, lattice)
    expected = owners.with_smac_lattice(copy.deepcopy(NAV2), SMAC, SMAC_DIR)
    block = params["planner_server"]["ros__parameters"]["GridBased"]
    want = expected["planner_server"]["ros__parameters"]["GridBased"]
    if lattice:
        assert Path(block["lattice_filepath"]).name == lattice
        block = {k: v for k, v in block.items() if k != "lattice_filepath"}
        want = {k: v for k, v in want.items() if k != "lattice_filepath"}
    assert block == want
    gc = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert gc["footprint"] == expected["global_costmap"]["global_costmap"]["ros__parameters"][
        "footprint"]
    with pytest.raises(ValueError, match="navfn or smac_lattice"):
        bench.bench_params(NAV2, "theta")


def test_paint_boxes_marks_only_the_cells_under_the_box():
    meta = yaml.safe_load(MAP.read_text(encoding="utf-8"))
    image = (MAP.parent / meta["image"]).read_bytes()
    painted = bench.paint_boxes(image, meta, bench.SCENES["f_cart"])
    head = image.split(maxsplit=4)
    width, height = int(head[1]), int(head[2])
    before, after = head[4][:width * height], painted.split(maxsplit=4)[4]
    changed = [i for i in range(width * height) if before[i] != after[i]]
    assert changed and all(after[i] == 0 for i in changed)
    res, ox, oy = meta["resolution"], meta["origin"][0], meta["origin"][1]
    x0, y0, x1, y1 = bench.SCENES["f_cart"][0]
    for i in changed:
        row, col = divmod(i, width)
        cx = ox + (col + 0.5) * res
        cy = oy + (height - row - 0.5) * res
        assert x0 - res < cx < x1 + res and y0 - res < cy < y1 + res
    assert bench.paint_boxes(image, meta, []) == b"P5\n%d %d\n%s\n" % (
        width, height, head[3]) + before


def test_summarize_counts_failures_and_uses_only_good_plans():
    rows = [{"pair": "A:B", "ok": True, "planning_ms": 10.0, "wall_ms": 12.0, "length_m": 1.0,
             "poses": 40, "cpu_ms_per_plan": 9.0},
            {"pair": "A:B", "ok": False, "planning_ms": None, "wall_ms": 500.0, "length_m": 0.0,
             "poses": 0, "cpu_ms_per_plan": 9.0}]
    [s] = bench.summarize(rows)
    assert (s["n"], s["ok"], s["plan_max_ms"], s["wall_p95_ms"], s["length_m"]) == (
        2, 1, 10.0, 12.0, 1.0)


def test_sets_override_only_the_planner_block():
    extra = bench.parse_sets(["rotation_penalty=1.0", "cache_obstacle_heuristic=true"])
    assert extra == {"rotation_penalty": 1.0, "cache_obstacle_heuristic": True}
    params = bench.bench_params(NAV2, "smac_lattice", owners, SMAC, SMAC_DIR, None, extra)
    block = params["planner_server"]["ros__parameters"]["GridBased"]
    assert block["rotation_penalty"] == 1.0 and block["cache_obstacle_heuristic"] is True
    assert SMAC["planner_server"]["ros__parameters"]["GridBased"]["rotation_penalty"] == 0.5
    with pytest.raises(ValueError, match="KEY=VALUE"):
        bench.parse_sets(["rotation_penalty"])


# ---- Pi 4 계획 중 controller 계산 시간(compute_bench 경우 파일, p95 판정) ----
def test_the_pi4_cases_are_the_compute_bench_rpp_and_l1_blocks():
    mine = yaml.safe_load((ROOT / "tools" / "real_pode" / "smac_pi4_cases.yaml").read_text(
        encoding="utf-8"))["compute_bench"]["ros__parameters"]
    full = yaml.safe_load((ROOT / "pode" / "pode_compute_bench" / "config" / "cases.yaml")
                          .read_text(encoding="utf-8"))["compute_bench"]["ros__parameters"]
    assert mine["cases"] == ["rpp", "mppi_l1"]
    for case in mine["cases"]:
        assert mine[case] == full[case]


def test_samples_p95_checks_each_case_against_the_caps():
    p95 = _module("samples_p95", ROOT / "tools" / "real_pode" / "samples_p95.py")
    rows = [{"case": "rpp", "ms": str(v)} for v in [1.0] * 19 + [30.0]]
    rows += [{"case": "mppi_l1", "ms": str(v)} for v in [20.0] * 19 + [51.0]]
    out, ok = p95.check(rows, 25.0, 50.0)
    assert dict((c, (n, p, over)) for c, n, p, over in out) == {
        "rpp": (20, 1.0, 0), "mppi_l1": (20, 20.0, 1)}
    assert ok is False
    assert p95.check(rows[:20], 25.0, 50.0)[1] is True
