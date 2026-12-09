"""헤드리스 계획기 판 도구: 파라미터 갈래와 요약(ROS 없이)."""
import csv
import math
import importlib.util
from pathlib import Path

HERE = Path(__file__).resolve().parent


def _mod(name):
    spec = importlib.util.spec_from_file_location(name, HERE / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


bp = _mod("bench_params")
sm = _mod("summarize")


def test_variants_change_only_the_planner_and_the_global_footprint():
    navfn = bp.build("navfn")["pode1"]
    lat0 = bp.build("lattice_pad0")["pode1"]
    lat1 = bp.build("lattice_pad001")["pode1"]
    g = lambda d: d["global_costmap"]["global_costmap"]["ros__parameters"]  # noqa: E731
    p = lambda d: d["planner_server"]["ros__parameters"]["GridBased"]  # noqa: E731
    assert p(navfn)["plugin"] == "nav2_navfn_planner::NavfnPlanner"
    assert p(lat0)["plugin"] == p(lat1)["plugin"] == "nav2_smac_planner::SmacPlannerLattice"
    assert g(navfn)["footprint"].startswith("[[0.06, 0.06]") and g(navfn)["footprint_padding"] == 0.01
    assert g(lat0)["footprint"].startswith("[[0.040, 0.021]") and g(lat0)["footprint_padding"] == 0.0
    assert g(lat1)["footprint_padding"] == 0.01
    for d in (navfn, lat0, lat1):
        assert g(d)["plugins"] == ["static_layer", "inflation_layer"]
        assert g(d)["filters"] == ["keepout_filter"]
        assert g(d)["static_layer"]["map_topic"] == "/pode1/map"
        assert d["map_server"]["ros__parameters"]["yaml_filename"].endswith("arena_v7_a.yaml")
        assert d["keepout_mask_server"]["ros__parameters"]["yaml_filename"].endswith("arena_v7_keepout.yaml")


def _write(folder, v, rows, rc):
    with open(folder / f"{v}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["leg", "ok", "plan_ms", "length_m", "error_code", "error_msg"])
        w.writeheader()
        w.writerows(rows)
    if rc is not None:
        (folder / f"{v}.rc").write_text(f"{rc}\n")


def test_a_variant_without_rc_0_is_marked_incomplete(tmp_path):
    row = {"leg": "A->B", "ok": "True", "plan_ms": "1.0", "length_m": "0.5", "error_code": "0", "error_msg": ""}
    _write(tmp_path, "navfn", [row], 0)
    _write(tmp_path, "lattice_pad0", [row], 3)
    _write(tmp_path, "lattice_pad001", [row], None)
    sm.INCOMPLETE.clear()
    text = sm.table(sm.load(tmp_path))
    assert "| NavFn | 1 |" in text
    assert "| L·0 (불완전) |" in text and "| L·0.01 (불완전) |" in text


def test_only_the_named_variants_are_summarized_and_a_missing_csv_shows(tmp_path):
    row = {"leg": "A->B", "ok": "True", "plan_ms": "1.0", "length_m": "0.5", "error_code": "0", "error_msg": ""}
    _write(tmp_path, "navfn", [row], 0)
    _write(tmp_path, "lattice_pad0", [row], 0)  # 지난 판이 남긴 것
    (tmp_path / "lattice_pad001.rc").write_text("2\n")  # CSV 없이 실패
    sm.INCOMPLETE.clear()
    text = sm.table(sm.load(tmp_path, ["navfn", "lattice_pad001"]))
    assert "L·0 |" not in text and "| L·0 " not in text
    assert "| NavFn | 1 |" in text
    assert "| L·0.01 (결과 없음, rc=2) |" in text


dd = _mod("diag_detour")


def test_padding_moves_each_point_outward_like_nav2_pad_footprint():
    got = dd.padded([(0.04, -0.02), (0.0, 0.05)], 0.01)
    want = [(0.05, -0.03), (0.0, 0.06)]
    assert all(math.isclose(a, b) for p, q in zip(got, want) for a, b in zip(p, q))


def test_line_cells_cover_both_ends_without_gaps():
    cells = dd.line_cells(0, 0, 3, 1)
    assert cells[0] == (0, 0) and cells[-1] == (3, 1) and len(cells) == 4
    assert dd.line_cells(2, 2, 2, -1) == [(2, 2), (2, 1), (2, 0), (2, -1)]


def _grid(lethal=(), inscribed=()):
    data = [0] * 100
    for x, y in lethal:
        data[y * 10 + x] = 254
    for x, y in inscribed:
        data[y * 10 + x] = 253
    return dd.Grid(10, 10, 0.1, 0.0, 0.0, data)


def test_check_pose_follows_the_smac_rule():
    square = [(0.1, 0.1), (0.1, -0.1), (-0.1, -0.1), (-0.1, 0.1)]
    assert dd.check_pose(_grid(), square, 0.55, 0.55, 0.0) is None
    assert dd.check_pose(_grid(inscribed=[(5, 5)]), square, 0.55, 0.55, 0.0)[0] == "center cost"
    assert dd.check_pose(_grid(lethal=[(6, 5)]), square, 0.55, 0.55, 0.0)[0] == "outline lethal"
    # 외곽선 안쪽(중심 아님)의 254는 외곽선이 지나지 않으면 보지 않는다(Smac과 같음)
    big = [(0.3, 0.3), (0.3, -0.3), (-0.3, -0.3), (-0.3, 0.3)]
    assert dd.check_pose(_grid(lethal=[(6, 5)]), big, 0.55, 0.55, 0.0) is None
    assert dd.check_pose(_grid(), square, 0.95, 0.55, 0.0)[0] == "footprint outside map"


def test_rotate_straight_rotate_turns_in_place_then_goes_straight():
    poses = dd.rotate_straight_rotate(0.0, 0.0, math.pi / 2, 1.0, 0.0, math.pi / 2)
    assert poses[0] == (0.0, 0.0, math.pi / 2)
    turn = poses[:5]  # 90° = 22.5° 칸 넷
    assert all(p[:2] == (0.0, 0.0) for p in turn) and math.isclose(turn[-1][2], 0.0, abs_tol=1e-12)
    assert [round(math.degrees(p[2]), 1) for p in turn] == [90.0, 67.5, 45.0, 22.5, 0.0]
    assert all(math.isclose(p[2], 0.0, abs_tol=1e-12) for p in poses if 0.0 < p[0] < 1.0)
    assert math.isclose(poses[-1][2], math.pi / 2)


def test_a_sweep_value_is_restored_even_when_the_plan_stops():
    calls = []

    def set_param(name, value):
        calls.append((name, value))
        return True

    def plan():
        raise SystemExit("planner_server down")

    try:
        dd.sweep_one(set_param, plan, "cost_penalty", 0.0, 2.0)
    except SystemExit:
        pass
    assert calls == [("cost_penalty", 0.0), ("cost_penalty", 2.0)]


def test_a_failed_restore_stops_the_diagnosis():
    def set_param(name, value):
        return value == 0.0  # 바꾸기는 되고 되돌리기는 실패

    try:
        dd.sweep_one(set_param, lambda: (0, [(0, 0), (1, 0)], [], 1.0), "cost_penalty", 0.0, 2.0)
    except SystemExit as e:
        assert "restore" in str(e)
    else:
        raise AssertionError("failed restore did not stop")


def test_a_value_that_does_not_set_stops_before_planning():
    planned = []
    try:
        dd.sweep_one(lambda n, v: v != 0.0, lambda: planned.append(1), "cost_penalty", 0.0, 2.0)
    except SystemExit as e:
        assert "set" in str(e)
    else:
        raise AssertionError("failed set did not stop")
    assert planned == []
