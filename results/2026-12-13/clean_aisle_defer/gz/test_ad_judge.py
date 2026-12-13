"""ad_judge.py 시험: 한 판 판정과 끔 · 켬 종합."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import ad_judge as j  # noqa: E402

LAP = "lap 1 in {s} s: 14/14 lines, 0 deferrals, skipped [], 0 gaps"


def run_dir(tmp, name, mode, fronts=0, diff=None):
    d = tmp / name
    d.mkdir()
    rows = ["t,code,robot,detail"] + [f"{i},DOCK_FRONT,pode1,x" for i in range(fronts)] + ["1,DOCKED,pode1,y"]
    (d / "events.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    (d / "params_check.txt").write_text((diff or j.DIFF_LINE[mode]) + "\n", encoding="utf-8")
    return d


def raw(reasons=(), und=None, no_source=0):
    return {"reasons": list(reasons), "undetermined": und, "record": {"dock": {"no_source": no_source}}}


def stand(max_s=1.0, stuck=0, lap_s=350.0, skipped=(), skip_n=0, ship=330.0, same=True, lap=True):
    first = {"t": 400.0, "lap_s": lap_s, "lines_done": 14, "lines_total": 14, "skipped": list(skipped)} if lap else None
    return {"replay_same": same, "max_stand_in_region_s": max_s, "sum_stand_in_region_s": max_s,
            "clean_stuck": [{"t": 1}] * stuck, "first_lap_done": first, "line_skipped_count": skip_n,
            "line_deferred_aisle_count": 1, "shipped_count": 8, "last_shipped_t": ship}


def test_on_pass(tmp_path):
    out = j.judge_run("on", raw(), stand(), run_dir(tmp_path, "1_on", "on"))
    assert out["verdict"] == "PASS", out


def test_clean_stuck_item_and_d1_are_replaced(tmp_path):
    out = j.judge_run("on", raw(["h4:clean_stuck_sum_0", "dock:D1"]), stand(), run_dir(tmp_path, "1_on", "on"))
    assert out["verdict"] == "PASS"
    assert out["record"]["h4_clean_stuck_sum_0_raw"] is False and out["record"]["d1_raw"] is False


def test_other_h4_items_still_fail(tmp_path):
    out = j.judge_run("on", raw(["h4:orders_8_of_8", "dock:D2"]), stand(), run_dir(tmp_path, "1_on", "on"))
    assert out["verdict"] == "FAIL" and out["reasons"] == ["h4:orders_8_of_8", "dock:D2"]


def test_d1_replacement_parts(tmp_path):
    out = j.judge_run("off", raw(no_source=2), stand(), run_dir(tmp_path, "1_off", "off", fronts=1))
    assert "df0:dock_event_without_source" in out["reasons"] and "df0:dock_front_event_seen" in out["reasons"]


def test_wrong_params_diff_is_undetermined(tmp_path):
    out = j.judge_run("on", raw(), stand(), run_dir(tmp_path, "1_on", "on", diff=j.DIFF_LINE["off"]))
    assert out["verdict"] == "UNDETERMINED"


def test_stand_over_five_seconds_fails_on_only(tmp_path):
    on = j.judge_run("on", raw(), stand(max_s=5.0004), run_dir(tmp_path, "1_on", "on"))
    off = j.judge_run("off", raw(), stand(max_s=30.0), run_dir(tmp_path, "1_off", "off"))
    assert on["verdict"] == "FAIL" and off["verdict"] == "PASS"
    assert j.judge_run("on", raw(), stand(max_s=5.0), run_dir(tmp_path, "2_on", "on"))["verdict"] == "PASS"


def test_skipped_lines_and_no_lap_fail_on(tmp_path):
    assert "lines_skipped" in j.judge_run("on", raw(), stand(skipped=[12]), run_dir(tmp_path, "1_on", "on"))["reasons"]
    assert "lines_skipped" in j.judge_run("on", raw(), stand(skip_n=1), run_dir(tmp_path, "2_on", "on"))["reasons"]
    assert "first_lap_not_done" in j.judge_run("on", raw(), stand(lap=False), run_dir(tmp_path, "3_on", "on"))["reasons"]


def test_replay_not_same_is_undetermined(tmp_path):
    out = j.judge_run("on", raw(), stand(same=False), run_dir(tmp_path, "1_on", "on"))
    assert out["verdict"] == "UNDETERMINED"
    assert j.judge_run("on", raw(), None, run_dir(tmp_path, "2_on", "on"))["verdict"] == "UNDETERMINED"


def _write_final(tmp_path, offs, ons):
    root = tmp_path / "root"
    root.mkdir()
    for i, s in enumerate(offs, 1):
        d = run_dir(tmp_path, f"{i}_off", "off")
        (root / f"off_run{i}.json").write_text(json.dumps(j.judge_run("off", raw(), s, d)), encoding="utf-8")
    for i, s in enumerate(ons, 1):
        d = run_dir(tmp_path, f"{i}_on", "on")
        (root / f"on_run{i}.json").write_text(json.dumps(j.judge_run("on", raw(), s, d)), encoding="utf-8")
    return j.final(root)


def test_final_pass(tmp_path):
    res = _write_final(tmp_path, [stand(stuck=1, lap_s=350, ship=330)] * 3,
                       [stand(stuck=1, lap_s=410, ship=360)] * 5)
    assert res["verdict"] == "PASS", res


def test_final_lap_and_ship_limits_per_on_run(tmp_path):
    res = _write_final(tmp_path, [stand(lap_s=350, ship=330)] * 3,
                       [stand(lap_s=410.1, ship=330)] + [stand()] * 3 + [stand(ship=360.1)])
    assert res["verdict"] == "FAIL"
    assert [p["verdict"] for p in res["on"]] == ["FAIL", "PASS", "PASS", "PASS", "FAIL"]


def test_final_stuck_mean_must_not_grow(tmp_path):
    res = _write_final(tmp_path, [stand(stuck=1)] * 3, [stand(stuck=1)] * 4 + [stand(stuck=2)])
    assert res["verdict"] == "FAIL" and res["reasons"]


def test_final_needs_five_on_runs_and_an_off_baseline(tmp_path):
    assert _write_final(tmp_path, [stand()] * 3, [stand()] * 4)["verdict"] == "UNDETERMINED"
    res = _write_final(tmp_path / "b", [stand(same=False)] * 3, [stand()] * 5) if (tmp_path / "b").mkdir() is None else None
    assert res["verdict"] == "UNDETERMINED"


def test_final_off_runs_failing_h4_items_still_give_the_baseline(tmp_path):
    root = tmp_path / "root"
    root.mkdir()
    d = run_dir(tmp_path, "1_off", "off")
    (root / "off_run1.json").write_text(json.dumps(j.judge_run("off", raw(["h4:orders_8_of_8"]), stand(), d)),
                                        encoding="utf-8")
    for i in range(1, 6):
        d = run_dir(tmp_path, f"{i}_on", "on")
        (root / f"on_run{i}.json").write_text(json.dumps(j.judge_run("on", raw(), stand(), d)), encoding="utf-8")
    assert j.final(root)["verdict"] == "PASS"
