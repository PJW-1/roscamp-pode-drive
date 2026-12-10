"""analyze_gap4.py의 순수 셈과 판정 규칙(계획서 5절)을 만든 값으로 시험한다."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_gap4 as G  # noqa: E402

FOOT = [(0.04, 0.02), (0.04, -0.02), (-0.07, 0.056), (-0.07, -0.056)]


def test_protrusion_is_the_footprint_reach_toward_the_fitted_line():
    # 왼쪽(+y) 벽 직선: 몸 반폭 0.056이 나온다
    assert math.isclose(G.protrusion((-0.1, 0.1), (0.1, 0.1), FOOT), 0.056)
    assert math.isclose(G.protrusion((0.1, -0.1), (-0.1, -0.1), FOOT), 0.056)
    assert G.protrusion((0.1, 0.1), (0.1, 0.1), FOOT) is None


def test_ratio_counts_the_band_edges_in():
    assert G.ratio_in([0.033, 0.05, 0.0329, 0.0501], 0.033, 0.05) == 0.5
    assert G.ratio_in([], 0.0, 1.0) is None


def test_the_new_cell_counts_lidar_gaps_under_3_3_cm_as_out():
    lo, hi = G.CELLS["N"]["lidar_band"]
    assert (lo, hi) == (0.033, 0.050)
    assert G.ratio_in([0.0329], lo, hi) == 0.0 and G.ratio_in([0.033], lo, hi) == 1.0


def test_cells_keep_the_same_pick_margin_above_the_band():
    for c in G.CELLS.values():
        assert math.isclose(c["pick_m"] - (0.056 + c["band"][1]), 0.024)


@pytest.mark.parametrize("name, cell", [("1_O", "O"), ("10_N", "N")])
def test_cell_from_folder(name, cell):
    assert G.cell_of(name) == cell


def test_a_folder_without_a_cell_is_refused():
    with pytest.raises(ValueError):
        G.cell_of("1_on")


def test_near_reads_count_only_finite_values_from_range_min_to_0_0848():
    assert G.near_reads([0.04, 0.05, 0.0847, 0.0848, 0.2, math.inf, math.nan], 0.05) == 2


def test_spins_add_up_for_a_re_sent_leg():
    assert G.spins_by_leg([("edge 0", 1.0), ("edge 1", 0.5), ("edge 0", 2.5)]) == {"edge 0": 3.5, "edge 1": 0.5}


def test_a_leg_with_no_cmd_vel_is_not_measured():
    assert G.spins_by_leg([("edge 0", 1.0), ("edge 0", None), ("edge 1", 0.5)]) == {"edge 0": None, "edge 1": 0.5}
    assert G.spin_max({"edge 0": None, "edge 1": 0.5}) is None
    assert G.spin_max({"edge 0": 2.0, "edge 1": 0.5}) == 2.0
    assert G.spin_max({}) is None


@pytest.mark.parametrize("row, want", [({"rtf": 0.95, "contact": False}, "keep"),
                                       ({"rtf": 0.5, "contact": False}, "retry"),
                                       ({"rtf": None, "contact": False}, "retry"),
                                       ({"rtf": 0.5, "contact": True}, "keep"),
                                       ({"rtf": 0.5, "contact": None}, "keep"),
                                       ({"rtf": 0.5, "contact": False, "memstop": True}, "keep")])
def test_contact_and_memstop_runs_are_kept_even_when_rtf_is_low(row, want):
    assert G.disposition(row) == want


def test_rtf():
    assert G.rtf_of([(10.0, 0.0), (20.0, 9.5)]) == 0.95
    assert G.rtf_of([(10.0, 0.0)]) is None


def good(name, **kw):
    r = {"run": name, "cell": G.cell_of(name), "setting_ok": True, "filter_ok": True, "memstop": False,
         "rtf": 0.99, "edge_truth_in_band": 0.95, "edge_lidar_seen_frac": 0.9, "edge_lidar_in_band": 0.95,
         "far_line_shift_nonzero_frac": 0.0, "edge_spin_max_s": 1.5, "contact": False, "monitor_pass": True,
         "lap_skipped_none": True, "edge_skipped_none": True,
         "edge_legs_sent": ["edge 0", "edge 1", "edge 2", "edge 3"], "clean_stuck": 0,
         "criteria_sha256": G.CRITERIA_SHA256}
    r.update(kw)
    return r


FULL = ["1_O", "2_N", "3_N", "4_O", "5_O", "6_N", "7_N", "8_O", "9_O", "10_N"]


def full(**bad_by_run):
    return [good(n, **bad_by_run.get(n, {})) for n in FULL]


def test_all_good_runs_pass():
    out = G.judge(full())
    assert out["pass"] and all(out["items"].values())


def test_fewer_than_five_new_runs_fail():
    out = G.judge([good(n) for n in FULL if n != "10_N"])
    assert out["items"]["runs"] is False and not out["pass"]


def test_an_invalid_old_run_fails_validity():
    assert G.judge(full(**{"1_O": {"filter_ok": False}}))["items"]["valid"] is False


@pytest.mark.parametrize("bad, item", [({"edge_truth_in_band": 0.89}, "2a"),
                                       ({"edge_lidar_in_band": 0.899}, "2b"),
                                       ({"edge_lidar_seen_frac": 0.79}, "2b"),
                                       ({"edge_lidar_in_band": None}, "2b"),
                                       ({"far_line_shift_nonzero_frac": 0.051}, "3"),
                                       ({"edge_spin_max_s": 3.01}, "4"),
                                       ({"edge_spin_max_s": None}, "4"),
                                       ({"edge_skipped_none": False}, "lap"),
                                       ({"edge_legs_sent": ["edge 0"]}, "lap"),
                                       ({"clean_stuck": 6}, "lap"),
                                       ({"filter_ok": False}, "valid"),
                                       ({"setting_ok": False}, "valid"),
                                       ({"rtf": 0.89}, "valid")])
def test_one_bad_new_run_fails_its_item(bad, item):
    out = G.judge(full(**{"2_N": bad}))
    assert out["items"][item] is False and not out["pass"]


def test_the_old_cell_does_not_decide_the_band_items():
    out = G.judge(full(**{"1_O": {"edge_truth_in_band": 0.1, "edge_lidar_in_band": 0.1}}))
    assert out["items"]["2a"] and out["items"]["2b"] and out["pass"]


def test_contact_in_any_cell_fails():
    assert G.judge(full(**{"1_O": {"contact": True}}))["items"]["5"] is False


def test_stuck_mean_new_must_not_exceed_old():
    assert G.judge([good("1_O", clean_stuck=1), good("2_N", clean_stuck=1)])["items"]["1"]
    assert not G.judge([good("1_O", clean_stuck=0), good("2_N", clean_stuck=1)])["items"]["1"]
    assert not G.judge([good("2_N")])["items"]["1"]  # O 판이 없으면 못 채움


def test_stop_rules():
    assert G.stop_after([good("1_O"), good("2_N")]) == ""
    assert G.stop_after([good("1_O", contact=True)]) == "all"
    assert G.stop_after([good("2_N", edge_spin_max_s=4), good("3_N", edge_spin_max_s=5)]) == "all"
    assert G.stop_after([good("2_N", edge_spin_max_s=4), good("3_N", edge_truth_in_band=0.5)]) == ""
    assert G.stop_after([good("1_O", edge_truth_in_band=0.5), good("4_O", edge_truth_in_band=0.5)]) == "O"


# ---- 헤드리스 합격 셈(headless_check.py) ----
def _hrows(gap, legs=4, skipped="skipped []", end=True):
    rows = [{"out": "EventOut", "robot": "pode3", "code": "CLEAN_EDGE_DONE", "detail": f"4 edge legs, {skipped}"}]
    rows += [{"out": "MoveCmd", "robot": "pode3", "target_id": f"clean_edge_{k}",
              "path": [[0.5, 0.3, 0.0], [0.5, 0.056 + gap, 0.0], [0.9, 0.056 + gap, 0.0]]} for k in range(legs)]
    rows += [{"out": "MoveCmd", "robot": "pode3", "target_id": "clean_edge_back", "path": [[0.5, 0.01, 0.0]]}]
    if end:
        rows.append({"out": "EventOut", "robot": "pode3", "code": "CLEAN_LAPS_END", "detail": ""})
    return rows


def test_headless_check():
    import headless_check as H
    box = (0.0, 0.0, 2.0, 1.2)
    assert H.check(_hrows(0.04), 0.04, box)["pass"]
    assert not H.check(_hrows(0.03), 0.04, box)["pass"]
    assert not H.check(_hrows(0.04, legs=3), 0.04, box)["pass"]
    assert not H.check(_hrows(0.04, skipped="skipped [2]"), 0.04, box)["pass"]
    assert not H.check(_hrows(0.04, end=False), 0.04, box)["pass"]


def test_a_duplicated_new_run_does_not_count_twice():
    rows = [good(n) for n in FULL if n != "10_N"] + [good("2_N")]
    assert G.judge(rows)["items"]["runs"] is False


def test_no_runs_do_not_pass():
    out = G.judge([])
    assert not out["pass"] and out["items"]["runs"] is False and out["items"]["valid"] is False


def test_live_parameter_values_are_read_from_ros2_param_get_output():
    txt = "target_gap Double value is: 0.04 \nupdate_min_d Double value is: 0.05 \n"
    assert G.param_value(txt, "target_gap") == 0.04
    assert G.param_value(txt, "update_min_d") == 0.05
    assert G.param_value("target_gap Parameter not set. \n", "target_gap") is None
    assert G.param_value("", "target_gap") is None


# ---- 기준 값은 커밋한 기준 파일(criteria_gap4.json) 하나에서만 ----
def test_the_criteria_file_holds_the_plan_values():
    import json
    c = json.loads((Path(G.__file__).parent / "criteria_gap4.json").read_text(encoding="utf-8"))
    assert c["cells"] == {"O": {"band": [0.020, 0.040], "lidar_band": [0.031, 0.040], "pick_m": 0.12, "gap_m": 0.03},
                          "N": {"band": [0.030, 0.050], "lidar_band": [0.033, 0.050], "pick_m": 0.13, "gap_m": 0.04}}
    want = {"pick_deg": 15.0, "gap_ratio": 0.90, "seen_min": 0.80, "far_shift_max": 0.05, "spin_max_s": 3.0,
            "stuck_run_max": 5, "edge_legs": 4, "near_read_min": 0.0848, "rtf_min": 0.9, "n_runs": 5,
            "amcl_update_min_d": 0.05, "mem_min_mb": 1500, "watch_interval_s": 10, "run_timeout_min": 15,
            "rtf_retries": 2}
    assert {k: c[k] for k in want} == want


def test_the_judge_uses_the_criteria_file():
    assert G.CELLS["N"]["band"] == (0.030, 0.050) and G.CELLS["O"]["pick_m"] == 0.12
    assert (G.GAP_RATIO, G.SEEN_MIN, G.FAR_SHIFT_MAX, G.SPIN_MAX_S) == (0.90, 0.80, 0.05, 3.0)
    assert (G.STUCK_RUN_MAX, G.EDGE_LEGS, G.N_RUNS, G.RTF_MIN, G.NEAR_READ_MIN) == (5, 4, 5, 0.9, 0.0848)
    assert len(G.CRITERIA_SHA256) == 64


def test_a_run_without_its_watcher_is_kept_and_invalid():
    assert G.disposition({"rtf": 0.5, "contact": False, "watchstop": True}) == "keep"
    out = G.judge(full(**{"3_N": {"watchstop": True}}))
    assert out["items"]["valid"] is False and not out["pass"]
    assert G.stop_after([good("2_N", watchstop=True), good("3_N", watchstop=True)]) == "all"


def test_one_watchstop_stops_all_runs():
    assert G.stop_after([good("2_N", watchstop=True)]) == "all"
    assert G.stop_after([good("1_O", watchstop=True)]) == "all"


def test_runs_judged_with_other_criteria_are_invalid():
    out = G.judge(full(**{"2_N": {"criteria_sha256": "0" * 64}}))
    assert out["items"]["valid"] is False and not out["pass"]
    rows = full()
    del rows[0]["criteria_sha256"]
    assert G.judge(rows)["items"]["valid"] is False


def test_the_judge_refuses_criteria_that_differ_from_the_commit(monkeypatch):
    assert G.criteria_committed() is True
    assert G.criteria_committed(G._CRIT_BYTES.replace(b'"gap_ratio": 0.90', b'"gap_ratio": 0.50')) is False
    monkeypatch.setattr(G, "_CRIT_BYTES", G._CRIT_BYTES + b" ")
    for cmd in (["stop", "/nonexistent"], ["judge", "/nonexistent"], ["run", "/nonexistent"]):
        assert G.main(cmd) == 2
