"""Smac 2D 헤드리스 비교 도구: 파라미터 갈래, 길 모양 값, 요약 판정(ROS 없이)."""
import csv
import importlib.util
import json
import math
import subprocess
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent


def _mod(name):
    spec = importlib.util.spec_from_file_location(name, HERE / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


bp = _mod("bench_params")
geo = _mod("geometry")
sm = _mod("summarize")
pc = _mod("plan_compare")


# ---- 파라미터 갈래 ----
def _g(d):
    return d["global_costmap"]["global_costmap"]["ros__parameters"]


def _p(d):
    return d["planner_server"]["ros__parameters"]["GridBased"]


def test_variants_change_only_the_planner_and_use_the_real_kit_narrow_gap_global_costmap():
    navfn = bp.build("navfn")["pode1"]
    smac = bp.build("smac2d")["pode1"]
    assert _p(navfn)["plugin"] == "nav2_navfn_planner::NavfnPlanner"
    assert _p(smac)["plugin"] == "nav2_smac_planner::SmacPlanner2D"
    assert _p(smac)["tolerance"] == _p(navfn)["tolerance"] == 0.05
    assert _p(smac)["cost_travel_multiplier"] == 2.0 and _p(smac)["downsample_costmap"] is False
    for d in (navfn, smac):
        # 실물 키트 c9defb04: 전역 발자국 실제 폭 11.2 cm + 0.01, 전역 지도 1 cm
        assert _g(d)["footprint"].replace(" ", "").startswith("[[0.056,0.056]")
        assert _g(d)["footprint_padding"] == 0.01
        assert _g(d)["plugins"] == ["static_layer", "inflation_layer"]
        assert _g(d)["filters"] == ["keepout_filter"]
        assert d["map_server"]["ros__parameters"]["yaml_filename"].endswith("arena_v7_a1.yaml")
        assert d["keepout_mask_server"]["ros__parameters"]["yaml_filename"].endswith("arena_v7_keepout.yaml")
    # 계획기 말고는 같다
    a, b = dict(navfn), dict(smac)
    a.pop("planner_server"), b.pop("planner_server")
    assert a == b


def test_an_unknown_variant_is_refused():
    with pytest.raises(ValueError):
        bp.build("lattice")


def test_the_real_a1_map_is_1_cm():
    centers, res = geo.occupied_cells(bp.MAP)
    assert res == 0.01 and len(centers) > 1000


# ---- 길 모양 값 ----
def test_pgm_rows_are_flipped_into_world_y(tmp_path):
    img = np.full((3, 4), 254, dtype=np.uint8)
    img[0, 1] = 0  # 그림 맨 위 = 세계 y가 가장 큰 줄
    (tmp_path / "m.pgm").write_bytes(b"P5\n# c\n4 3\n255\n" + img.tobytes())
    (tmp_path / "m.yaml").write_text("image: m.pgm\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\n"
                                     "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    centers, res = geo.occupied_cells(tmp_path / "m.yaml")
    assert res == 0.1
    assert np.allclose(centers, [[1.15, 2.25]])


def test_min_obstacle_distance_is_to_the_cell_edge():
    centers = np.array([[0.0, 0.0]])
    assert geo.min_obstacle_distance([[0.105, 0.0]], centers, 0.01) == pytest.approx(0.1)
    assert geo.min_obstacle_distance([[0.002, 0.003]], centers, 0.01) == 0.0
    assert geo.min_obstacle_distance([[0.0, 1.0], [0.0, 0.5]], centers, 0.01) == pytest.approx(0.495)
    assert geo.min_obstacle_distance([], centers, 0.01) == math.inf


def _line(a, b, n=50):
    return [[a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n] for i in range(n + 1)]


def test_interior_drops_10_cm_at_each_end_by_path_length():
    path = _line((0, 0), (1, 0), n=100)
    mid = geo.interior(path)
    assert min(p[0] for p in mid) == pytest.approx(0.10) and max(p[0] for p in mid) == pytest.approx(0.90)
    assert geo.interior(_line((0, 0), (0.15, 0))) == []


def test_a_straight_path_has_no_bends():
    assert geo.bends(_line((0, 0), (1, 0))) == (0, 0.0)


def test_one_right_angle_is_one_bend_of_90_degrees():
    path = _line((0, 0), (0.5, 0)) + _line((0.5, 0), (0.5, 0.5))[1:]
    n, deg = geo.bends(path)
    assert n == 1 and deg == pytest.approx(90.0, abs=0.5)


def test_a_smoothed_corner_split_over_close_vertices_counts_once():
    # 4 cm마다 22.5°씩 네 번(같은 쪽) = 꺾임 하나, 90°
    pts, x, y = [[0.0, 0.0]], 0.0, 0.0
    for step, h in [(0.3, 0.0), (0.04, 22.5), (0.04, 45.0), (0.04, 67.5), (0.3, 90.0)]:
        x, y = x + step * math.cos(math.radians(h)), y + step * math.sin(math.radians(h))
        pts.append([x, y])
    n, deg = geo.bends(pts)
    assert n == 1 and deg == pytest.approx(90.0, abs=0.5)


def test_a_zigzag_counts_each_side_change_and_small_wiggles_do_not_count():
    zig = [[0, 0], [0.2, 0.0], [0.4, 0.1], [0.6, 0.0], [0.8, 0.1]]
    n, deg = geo.bends(zig)
    assert n == 3 and deg > 3 * 40
    # 1 cm보다 작은 흔들림은 줄이기에서 사라진다
    wiggle = [[i * 0.05, 0.004 * (-1) ** i] for i in range(20)]
    assert geo.bends(wiggle) == (0, 0.0)


def test_a_lone_small_vertex_is_in_the_angle_sum_but_not_counted():
    path = [[0, 0], [0.5, 0.0], [1.0, 0.5 * math.tan(math.radians(10))]]
    n, deg = geo.bends(path)
    assert n == 0 and deg == pytest.approx(10.0, abs=0.1)


# ---- 요약과 판정 ----
def _write(folder, v, legs, rc=0):
    """legs: {다리: [(ok, ms, 점들), ...]}"""
    with open(folder / f"{v}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=pc.FIELDS)
        w.writeheader()
        with open(folder / f"{v}.paths.jsonl", "w", encoding="utf-8") as jp:
            for leg, calls in legs.items():
                for i, (ok, ms, pts) in enumerate(calls):
                    w.writerow({"label": v, "leg": leg, "start": "", "goal": "", "i": i, "ok": ok,
                                "error_code": 0 if ok else 205, "error_msg": "", "plan_ms": ms,
                                "wall_ms": ms, "length_m": pc.path_length([tuple(p) for p in pts]),
                                "poses": len(pts)})
                    jp.write(json.dumps({"leg": leg, "i": i, "ok": ok, "points": pts}) + "\n")
    if rc is not None:
        (folder / f"{v}.rc").write_text(f"{rc}\n")


# a1 지도에서 빈 곳(P-1 근처)의 짧은 길
FREE = _line((0.12, 0.10), (0.12, 0.40))


def test_smac2d_with_no_failed_leg_goes_on_and_values_are_shown(tmp_path):
    _write(tmp_path, "navfn", {"A->B": [(True, 5.0, FREE)] * 3})
    _write(tmp_path, "smac2d", {"A->B": [(True, 9.0, FREE)] * 3})
    text, code = sm.report(tmp_path)
    assert code == 0
    assert "Smac 2D 실패 다리 0" in text
    assert "| NavFn | 예 | 3 | 0 | 0 / 1 |" in text
    assert "| Smac 2D | 예 | 3 | 0 | 0 / 1 |" in text
    assert "판 뒤에 더한 기록" in text


def test_a_smac2d_leg_with_no_successful_call_stops(tmp_path):
    _write(tmp_path, "navfn", {"A->B": [(True, 5.0, FREE)], "B->A": [(True, 5.0, FREE)]})
    _write(tmp_path, "smac2d", {"A->B": [(True, 9.0, FREE)], "B->A": [(False, 0.0, [])] * 2})
    text, code = sm.report(tmp_path)
    assert code == 1 and "B->A" in text.split("헤드리스 판정")[1]


def test_a_navfn_failure_is_a_record_not_a_stop(tmp_path):
    _write(tmp_path, "navfn", {"A->B": [(False, 0.0, [])] * 2})
    _write(tmp_path, "smac2d", {"A->B": [(True, 9.0, FREE)]})
    text, code = sm.report(tmp_path)
    assert code == 0 and "| NavFn | 예 | 2 | 2 | 1 / 1 |" in text


@pytest.mark.parametrize("rc", [None, 3])
def test_a_variant_that_did_not_finish_makes_it_undecided(tmp_path, rc):
    _write(tmp_path, "navfn", {"A->B": [(True, 5.0, FREE)]})
    _write(tmp_path, "smac2d", {"A->B": [(True, 9.0, FREE)]}, rc=rc)
    text, code = sm.report(tmp_path)
    assert code == 2 and "판정 불가" in text


def test_a_missing_variant_makes_it_undecided(tmp_path):
    _write(tmp_path, "navfn", {"A->B": [(True, 5.0, FREE)]})
    text, code = sm.report(tmp_path)
    assert code == 2 and "| Smac 2D | 아니오(기록 없음) |" in text


def test_the_leg_values_are_medians_over_successful_calls(tmp_path):
    long = _line((0.12, 0.10), (0.12, 0.70))
    _write(tmp_path, "navfn", {"A->B": [(True, 1.0, FREE), (True, 2.0, FREE), (True, 3.0, long)]})
    _write(tmp_path, "smac2d", {"A->B": [(True, 1.0, FREE)]})
    rows, paths, _ = sm.load(tmp_path, "navfn")
    centers, res = geo.occupied_cells(bp.MAP)
    shapes = sm.leg_shapes(paths, centers, res)
    assert shapes["A->B"]["length_m"] == pytest.approx(0.30)
    assert shapes["A->B"]["calls"] == 3


def test_the_committed_gzipped_paths_give_the_same_summary(tmp_path):
    import gzip
    import shutil
    _write(tmp_path, "navfn", {"A->B": [(True, 5.0, FREE)] * 2})
    _write(tmp_path, "smac2d", {"A->B": [(True, 9.0, FREE)] * 2})
    plain, _ = sm.report(tmp_path)
    for v in ("navfn", "smac2d"):
        src = tmp_path / f"{v}.paths.jsonl"
        with open(src, "rb") as f, gzip.open(f"{src}.gz", "wb") as g:
            shutil.copyfileobj(f, g)
        src.unlink()
    zipped, _ = sm.report(tmp_path)
    assert zipped == plain


def test_the_committed_runs_reproduce_the_committed_summary():
    runs = HERE / "runs"
    text, code = sm.report(runs)
    assert code == 0
    assert text.strip() == (runs / "summary.md").read_text(encoding="utf-8").strip()


def test_the_real_legs_are_25():
    import yaml
    assert len(pc.legs(yaml.safe_load(pc.V7_MAP.read_text(encoding="utf-8")))) == 25


def test_the_scripts_parse():
    subprocess.run(["bash", "-n", str(HERE / "run.sh")], check=True)
