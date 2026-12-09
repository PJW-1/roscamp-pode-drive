"""헤드리스 계획기 판 도구: 파라미터 갈래와 요약(ROS 없이)."""
import csv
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
