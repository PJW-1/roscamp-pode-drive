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
    rows = [{"pair": "A:B", "kind": "first", "ok": True, "planning_ms": 10.0, "wall_ms": 12.0,
             "length_m": 1.0, "poses": 40, "cpu_ms_per_plan": 9.0},
            {"pair": "A:B", "kind": "replan", "ok": False, "planning_ms": None, "wall_ms": 500.0,
             "length_m": 0.0, "poses": 0, "cpu_ms_per_plan": 9.0}]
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


P95 = _module("samples_p95", ROOT / "tools" / "real_pode" / "samples_p95.py")


def _bench_dir(tmp_path, ms_by_case, errors=None, n=None, exit_code="0", window=None):
    d = tmp_path / "cb"
    d.mkdir()
    lines = ["case,iter,ms"] + [f"{c},{i},{v}" for c, ms in ms_by_case.items()
                                for i, v in enumerate(ms)]
    (d / "samples.csv").write_text("\n".join(lines) + "\n")
    head = "case,kind,plugin,rate_hz,batch_size,time_steps,model_dt,n,errors,overruns,wall_s"
    runs = [head] + [f"{c},controller,x,20,0,0,0,{(n or {}).get(c, len(ms))},"
                     f"{(errors or {}).get(c, 0)},0,1.0" for c, ms in ms_by_case.items()]
    (d / "runs.csv").write_text("\n".join(runs) + "\n")
    if exit_code is not None:
        (d / "exit_code.txt").write_text(exit_code + "\n")
    if window is not None:
        (d / "window.txt").write_text(f"{window[0]} {window[1]}\n")
    return d


GOOD = {"rpp": [1.0] * 20, "mppi_l1": [20.0] * 20}


def test_samples_p95_checks_each_case_against_the_caps(tmp_path):
    ms = {"rpp": [1.0] * 19 + [30.0], "mppi_l1": [20.0] * 19 + [51.0]}
    ok, lines = P95.judge(_bench_dir(tmp_path, ms), ["rpp", "mppi_l1"], 20, 25.0, 50.0)
    assert ok is False and any("mppi_l1" in x and "over_50ms=1" in x for x in lines)


def test_samples_p95_passes_clean_runs(tmp_path):
    ok, _ = P95.judge(_bench_dir(tmp_path, GOOD), ["rpp", "mppi_l1"], 20, 25.0, 50.0)
    assert ok is True


def test_errored_calls_fail_even_when_their_times_are_short(tmp_path):
    d = _bench_dir(tmp_path, GOOD, errors={"mppi_l1": 3})
    assert P95.judge(d, ["rpp", "mppi_l1"], 20, 25.0, 50.0)[0] is False


def test_a_missing_case_a_short_run_or_a_bad_exit_code_fails(tmp_path):
    only_rpp = _bench_dir(tmp_path, {"rpp": [1.0] * 20})
    assert P95.judge(only_rpp, ["rpp", "mppi_l1"], 20, 25.0, 50.0)[0] is False
    (tmp_path / "x").mkdir()
    short = _bench_dir(tmp_path / "x", GOOD, n={"rpp": 15})
    assert P95.judge(short, ["rpp", "mppi_l1"], 20, 25.0, 50.0)[0] is False
    (tmp_path / "y").mkdir()
    bad = _bench_dir(tmp_path / "y", GOOD, exit_code="2")
    assert P95.judge(bad, ["rpp", "mppi_l1"], 20, 25.0, 50.0)[0] is False
    (tmp_path / "z").mkdir()
    none = _bench_dir(tmp_path / "z", GOOD, exit_code=None)
    assert P95.judge(none, ["rpp", "mppi_l1"], 20, 25.0, 50.0)[0] is False


def test_the_overlap_check_needs_good_1hz_plans_through_the_whole_window(tmp_path):
    d = _bench_dir(tmp_path, GOOD, window=(100.0, 160.0))
    plans = [{"t_wall": str(90.0 + k), "ok": "True"} for k in range(80)]
    assert P95.overlap(d, plans)[0] is True
    gap = [p for p in plans if not 120.0 < float(p["t_wall"]) < 140.0]
    assert P95.overlap(d, gap)[0] is False
    failed = [dict(p, ok="False") if float(p["t_wall"]) == 130.0 else p for p in plans]
    assert P95.overlap(d, failed)[0] is False
    late = [p for p in plans if float(p["t_wall"]) > 105.0]
    assert P95.overlap(d, late)[0] is False


def test_the_plans_around_the_window_must_be_close_to_its_edges(tmp_path):
    # 창 100~160, 계획 0 · 101 · 102 · 200: 앞뒤 계획이 있기만 해서는 안 된다
    d = _bench_dir(tmp_path, GOOD, window=(100.0, 160.0))
    sparse = [{"t_wall": str(v), "ok": "True"} for v in (0.0, 101.0, 102.0, 200.0)]
    assert P95.overlap(d, sparse)[0] is False
    # 창 경계를 덮는 가장 가까운 앞 · 뒤 계획까지 1 s 간격이면 통과
    tight = [{"t_wall": str(v), "ok": "True"} for v in [99.5 + k for k in range(62)]]
    assert P95.overlap(d, tight)[0] is True
    # 창 바로 앞 계획이 실패면 덮지 못한 것이다
    failed_edge = [dict(x, ok="False") if x["t_wall"] == "99.5" else x for x in tight]
    assert P95.overlap(d, failed_edge)[0] is False


# ---- 첫 호출(새 goal)과 같은 goal 재계획 ----
def test_each_pair_records_its_first_call_and_then_replans():
    assert bench.kinds(3) == ["first", "replan", "replan"]
    # 1 Hz 계속 판: 한 쌍에 replans번 머문 뒤 다음 쌍(행동 트리가 같은 goal을 다시 계획하듯)
    order = [bench.duration_step(k, 2, 3) for k in range(7)]
    assert order == [(0, "first"), (0, "replan"), (0, "replan"), (1, "first"), (1, "replan"),
                     (1, "replan"), (0, "first")]


def test_totals_keep_the_startup_and_first_calls_in_the_judged_max():
    rows = [{"pair": "A:B", "kind": "startup", "ok": True, "planning_ms": 90.0},
            {"pair": "A:B", "kind": "first", "ok": True, "planning_ms": 40.0},
            {"pair": "A:B", "kind": "replan", "ok": True, "planning_ms": 5.0},
            {"pair": "A:B", "kind": "replan", "ok": True, "planning_ms": 6.0},
            {"pair": "A:B", "kind": "replan", "ok": False, "planning_ms": None}]
    t = bench.totals(rows)
    assert t["plan_max_ms"] == 90.0 and t["plans"] == 5 and t["ok"] == 4
    assert t["first_max_ms"] == 40.0 and t["startup_ms"] == 90.0
    assert t["replan_max_ms"] == 6.0


def test_summarize_splits_first_and_replan_per_pair():
    rows = [{"pair": "A:B", "kind": k, "ok": True, "planning_ms": v, "wall_ms": v,
             "length_m": 1.0, "poses": 10, "cpu_ms_per_plan": 1.0}
            for k, v in (("first", 30.0), ("replan", 2.0), ("replan", 3.0))]
    [s] = bench.summarize(rows)
    assert (s["first_ms"], s["replan_max_ms"], s["plan_max_ms"]) == (30.0, 3.0, 30.0)


def test_failed_startup_calls_are_kept_but_not_judged_as_plans():
    def row(kind, ok, ms):
        return {"pair": "A:B", "kind": kind, "ok": ok, "planning_ms": ms, "wall_ms": ms or 5.0,
                "length_m": 1.0 if ok else 0.0, "poses": 20 if ok else 0}
    rows = [row("startup_fail", False, None), row("startup_fail", False, None),
            row("startup", True, 50.0), row("first", True, 10.0)]
    t = bench.totals(rows)
    assert (t["startup_fails"], t["plans"], t["ok"], t["startup_ms"]) == (2, 2, 2, 50.0)
    never = [row("startup_fail", False, None)]
    t = bench.totals(never)
    assert (t["startup_fails"], t["plans"], t["ok"], t["startup_ms"]) == (1, 0, 0, None)
    assert bench.totals_pass(t) is False
    assert bench.totals_pass(bench.totals(rows)) is True
    [s] = bench.summarize(rows)
    assert (s["n"], s["ok"]) == (2, 2)


def test_the_ready_file_names_this_process_and_its_start():
    line = bench.ready_line(4242, 1700000000.5)
    assert line == "4242 1700000000.500\n"
    assert bench.ready_matches(line, 4242, 1699999990.0) is True
    assert bench.ready_matches(line, 4243, 1699999990.0) is False
    assert bench.ready_matches(line, 4242, 1700000001.0) is False  # 이 프로세스보다 오래된 파일
    assert bench.ready_matches("", 4242, 0.0) is False
