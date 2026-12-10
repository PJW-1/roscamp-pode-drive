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


pc = _mod("pick_candidate")


def _t(length, p95=10.0, failed=0, complete=True):
    return {"length": length, "p95": p95, "failed_legs": failed, "complete": complete}


def test_pick_skips_failed_incomplete_and_slow_variants():
    chosen, why = pc.pick({"navfn": _t(13.0), "lattice_pad0": _t(13.1, failed=1),
                           "lattice_pad001": _t(13.1, complete=False), "lattice_r005_pad0": _t(13.1, p95=251.0),
                           "lattice_noae_pad0": _t(15.0)})
    assert chosen == "lattice_noae_pad0"
    assert why["lattice_pad0"].startswith("실패 다리")
    assert why["lattice_pad001"] == "끝까지 못 돎"
    assert why["lattice_r005_pad0"].startswith("p95")


def test_pick_takes_the_length_closest_to_navfn_then_the_lower_p95_within_0_1_m():
    base = {"navfn": _t(13.0)}
    far = pc.pick({**base, "lattice_pad0": _t(13.30, p95=5.0), "lattice_r005_pad0": _t(13.15, p95=50.0)})[0]
    assert far == "lattice_r005_pad0"
    tie = pc.pick({**base, "lattice_pad0": _t(13.20, p95=5.0), "lattice_r005_pad0": _t(13.15, p95=50.0)})[0]
    assert tie == "lattice_pad0"


def test_pick_returns_none_when_nothing_qualifies_or_navfn_is_missing():
    assert pc.pick({"navfn": _t(13.0), "lattice_pad0": _t(13.0, failed=2)})[0] is None
    assert pc.pick({"lattice_pad0": _t(13.0)})[0] is None


def test_new_variants_change_only_the_lattice_file_or_the_analytic_expansion():
    now = bp.build("lattice_pad0")["pode1"]
    for v, file_changes, ae in (("lattice_r005_pad0", True, False), ("lattice_noae_pad0", False, True),
                                ("lattice_r005_noae_pad0", True, True)):
        new = bp.build(v)["pode1"]
        a = dict(now["planner_server"]["ros__parameters"]["GridBased"])
        b = dict(new["planner_server"]["ros__parameters"]["GridBased"])
        assert (a.pop("lattice_filepath") != b.pop("lattice_filepath")) == file_changes
        assert (b.pop("analytic_expansion_max_length", None) == 0.0) == ae
        assert a == b
        assert {k: x for k, x in new.items() if k != "planner_server"} == \
            {k: x for k, x in now.items() if k != "planner_server"}
    assert bp.build("lattice_r005_pad001")["pode1"]["global_costmap"]["global_costmap"]["ros__parameters"][
        "footprint_padding"] == 0.01


def test_long_legs_count_only_legs_more_than_0_1_m_longer_than_navfn(tmp_path):
    def rows(lengths):
        return [{"leg": f"L{i}", "ok": "True", "plan_ms": "1.0", "length_m": str(x), "error_code": "0",
                 "error_msg": ""} for i, x in enumerate(lengths)]
    _write(tmp_path, "navfn", rows([1.0, 1.0, 1.0]), "0")
    _write(tmp_path, "lattice_pad0", rows([1.05, 1.2, 1.1]), "0")
    t = sm.totals(sm.load(tmp_path, ["navfn", "lattice_pad0"]))
    assert t["lattice_pad0"]["long_legs"] == 1
    assert t["navfn"]["long_legs"] == 0


def test_pick_refuses_an_incomplete_or_failing_navfn_reference():
    assert pc.pick({"navfn": _t(13.0, complete=False), "lattice_pad0": _t(13.1)})[0] is None
    assert pc.pick({"navfn": _t(13.0, failed=1), "lattice_pad0": _t(13.1)})[0] is None


def test_pick_skips_a_candidate_whose_length_sum_is_nan():
    chosen, why = pc.pick({"navfn": _t(13.0), "lattice_pad0": _t(float("nan")), "lattice_r005_pad0": _t(13.4)})
    assert chosen == "lattice_r005_pad0"
    assert why["lattice_pad0"] == "길이 합 없음"


def test_long_legs_are_unknown_when_a_leg_has_no_length(tmp_path):
    def rows(lengths):
        return [{"leg": f"L{i}", "ok": "True" if x else "False", "plan_ms": "1.0", "length_m": str(x or 0),
                 "error_code": "0" if x else "5", "error_msg": ""} for i, x in enumerate(lengths)]
    _write(tmp_path, "navfn", rows([1.0, None]), "0")
    _write(tmp_path, "lattice_pad0", rows([1.5, 1.0]), "0")
    t = sm.totals(sm.load(tmp_path, ["navfn", "lattice_pad0"]))
    assert t["lattice_pad0"]["long_legs"] is None


def test_without_names_only_variants_run_in_that_folder_are_read(tmp_path):
    rows = [{"leg": "L0", "ok": "True", "plan_ms": "1.0", "length_m": "1.0", "error_code": "0", "error_msg": ""}]
    _write(tmp_path, "navfn", rows, "0")
    (tmp_path / "lattice_pad0.rc").write_text("not_active\n")
    assert sm.variants_in(tmp_path) == ["navfn", "lattice_pad0"]


def test_the_package_r005_file_has_the_same_primitives_as_the_diagnosis_copy():
    # 12-10부터 bench는 패키지 사본을 쓴다. 12-09 판(raw_v3)과 같은 조각이어야 한다
    import json
    pkg = json.loads(bp.LATTICE_R005.read_text(encoding="utf-8"))
    diag = json.loads((HERE / "diag_r005" / "diff_r005_res0025.json").read_text(encoding="utf-8"))
    assert bp.LATTICE_R005.parent.name == "lattice" and bp.LATTICE_R005.parents[1].name == "params"
    assert pkg.pop("date_generated") == "2026-12-10"
    assert diag.pop("date_generated") == "2026-12-09"
    assert pkg == diag
