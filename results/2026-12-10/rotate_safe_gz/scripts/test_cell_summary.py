"""cell_summary.py 합성 입력 시험(ROS 없이)."""
import cell_summary as cs


def row(run, verdict="pass", cover=0.89, gap=20.0, fails=(), guard=None, sw=None):
    scene, cell, _ = run.split("_")
    checks = {k: (False if k in fails else True) for k in cs.ITEMS}
    return {"facts": {"run": run, "scene": scene, "cell": cell, "coverage_truth": cover, "min_gap_mm": gap,
                      "rotate_guard": {"by_kind": guard or {}, "d_sum": 0.05}, "ahead_stops": {"E-1": 1},
                      "switches": sw or {}, "lap_time": 120.0, "n_shipped": 0},
            "checks": checks, "verdict": verdict}


def test_lap_new_needs_both_coverage_compares():
    rows = ([row(f"lap_new_{i}", cover=0.890) for i in range(1, 6)]
            + [row(f"lap_off_{i}", cover=0.893) for i in range(1, 4)]
            + [row(f"lap_main_{i}", cover=0.899) for i in range(1, 4)])
    v = cs.cell_verdicts(cs.cell_stats(rows))
    assert v["lap_new"][0] == "fail" and "vs lap_main" in v["lap_new"][1] and "short" in v["lap_new"][1]
    assert "vs lap_off: 0.8900 - 0.8930 = -0.0030 (ok" in v["lap_new"][1]
    assert v["lap_off"][0] == "pass"


def test_missing_reference_runs_make_lap_new_undetermined():
    rows = [row(f"lap_new_{i}") for i in range(1, 6)] + [row("lap_off_1")]
    v = cs.cell_verdicts(cs.cell_stats(rows))
    assert v["lap_new"][0] == "undetermined"


def test_invalid_runs_are_left_out_and_fails_and_stops_count():
    rows = [row("cartq_new_1"), row("cartq_new_2", verdict="invalid", gap=-5.0),
            row("cartq_new_3", verdict="fail", fails=("R1_contact_0",), gap=-3.0)]
    st = cs.cell_stats(rows)
    assert st["cartq_new"]["valid"] == 2 and st["cartq_new"]["min_gap_mm"] == -3.0
    assert cs.cell_verdicts(st)["cartq_new"][0] == "fail"
    ok = cs.cell_stats([row("cartw_new_1"), row("cartw_new_2"), row("cartw_new_3")])
    assert cs.cell_verdicts(ok)["cartw_new"][0] == "pass"
    assert cs.cell_verdicts(ok, {"cartw_new"})["cartw_new"][0] == "fail"
    few = cs.cell_stats([row("cartw_new_1"), row("cartw_new_2")])
    assert cs.cell_verdicts(few)["cartw_new"][0] == "undetermined"


def test_markdown_lists_guard_and_switch_sums():
    rows = [row("cartq_new_1", guard={"shift": 2}, sw={"nav_quit": 1}),
            row("cartq_new_2", guard={"shift": 1, "no_spot": 1}, sw={"nav_quit": 2, "line_nav": 1})]
    st = cs.cell_stats(rows)
    md = cs.markdown(st, cs.cell_verdicts(st))
    assert "{'shift': 3, 'no_spot': 1}" in md and "| 0.1 | 2 |" in md
    assert st["cartq_new"]["switches"] == {"nav_quit": 3, "line_nav": 1}
