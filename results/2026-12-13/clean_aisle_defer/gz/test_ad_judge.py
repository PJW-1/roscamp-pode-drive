"""ad_judge.py 시험: 한 판 판정과 끔 · 켬 종합."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import ad_judge as j  # noqa: E402

PARAMS = "clean_max_laps: 1\ndock_front: false\nclean_aisle_defer: {v}\nclean_band_from_plan: true\n"


def run_dir(base, name, mode, fronts=0, diff=None, params=None):
    d = base / "h4" / name
    d.mkdir(parents=True)
    rows = ["time_s,level,source,code,detail"] + [f"{i},INFO,pode1,DOCK_FRONT,x" for i in range(fronts)] \
        + ["1,INFO,pode1,DOCKED,y"]
    (d / "events.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    (d / "params_check.txt").write_text((diff or j.DIFF_LINE[mode]) + "\n", encoding="utf-8")
    v = "true" if mode == "on" else "false"
    (d / "h4_fleet_params.yaml").write_text(params or PARAMS.format(v=v), encoding="utf-8")
    return d


def raw(reasons=(), und=None, no_source=0):
    return {"reasons": list(reasons), "undetermined": und, "record": {"dock": {"no_source": no_source}}}


def stand(max_s=1.0, stuck=0, lap_s=350.0, skipped=(), skip_n=0, ship=330.0, same=True, complete=True, lap=True,
          open_=False):
    first = {"t": 400.0, "lap_s": lap_s, "lines_done": 14, "lines_total": 14, "skipped": list(skipped)} if lap else None
    eps = [{"in_region": True, "open": open_, "duration": max_s}]
    return {"replay_same": same, "record_complete": complete, "max_stand_in_region_s": max_s,
            "sum_stand_in_region_s": max_s, "episodes": eps,
            "clean_stuck": [{"t": 1}] * stuck, "first_lap_done": first, "line_skipped_count": skip_n,
            "line_deferred_aisle_count": 1, "shipped_count": 8, "last_shipped_t": ship}


def one(tmp_path, mode="on", r=None, s=None, name=None, **kw):
    return j.judge_run(mode, raw() if r is None else r, stand() if s is None else s,
                       run_dir(tmp_path, name or f"1_{mode}", mode, **kw))


def test_on_pass(tmp_path):
    out = one(tmp_path)
    assert out["verdict"] == "PASS", out


def test_clean_stuck_item_and_d1_are_replaced(tmp_path):
    out = one(tmp_path, r=raw(["h4:clean_stuck_sum_0", "dock:D1"]))
    assert out["verdict"] == "PASS"
    assert out["record"]["h4_clean_stuck_sum_0_raw"] is False and out["record"]["d1_raw"] is False


def test_other_h4_items_still_fail(tmp_path):
    out = one(tmp_path, r=raw(["h4:orders_8_of_8", "dock:D2"]))
    assert out["verdict"] == "FAIL" and out["reasons"] == ["h4:orders_8_of_8", "dock:D2"]


def test_d1_replacement_parts(tmp_path):
    out = one(tmp_path, "off", r=raw(no_source=2), fronts=1)
    assert "df0:dock_event_without_source" in out["reasons"] and "df0:dock_front_event_seen" in out["reasons"]


def test_wrong_params_diff_is_undetermined(tmp_path):
    assert one(tmp_path, diff=j.DIFF_LINE["off"])["verdict"] == "UNDETERMINED"


def test_stand_over_five_seconds_fails_on_only(tmp_path):
    assert one(tmp_path, s=stand(max_s=5.0004))["verdict"] == "FAIL"
    assert one(tmp_path, "off", s=stand(max_s=30.0))["verdict"] == "PASS"
    assert one(tmp_path, s=stand(max_s=5.0), name="2_on")["verdict"] == "PASS"


def test_an_open_short_aisle_stand_is_undetermined_but_a_long_one_fails(tmp_path):
    assert one(tmp_path, s=stand(max_s=3.0, open_=True))["verdict"] == "UNDETERMINED"
    assert one(tmp_path, s=stand(max_s=6.0, open_=True), name="2_on")["verdict"] == "FAIL"


def test_skipped_lines_and_no_lap_fail_on(tmp_path):
    assert "lines_skipped" in one(tmp_path, s=stand(skipped=[12]), name="1_on")["reasons"]
    assert "lines_skipped" in one(tmp_path, s=stand(skip_n=1), name="2_on")["reasons"]
    assert "first_lap_not_done" in one(tmp_path, s=stand(lap=False), name="3_on")["reasons"]


def test_replay_not_same_or_record_incomplete_is_undetermined(tmp_path):
    assert one(tmp_path, s=stand(same=False), name="1_on")["verdict"] == "UNDETERMINED"
    assert one(tmp_path, s=stand(complete=False), name="2_on")["verdict"] == "UNDETERMINED"
    assert one(tmp_path, s={}, name="3_on")["verdict"] == "UNDETERMINED"
    assert j.judge_run("on", raw(), None, run_dir(tmp_path, "4_on", "on"))["verdict"] == "UNDETERMINED"
    # 재생이 달라도 S가 아닌 불합격 까닭은 불합격이다
    assert one(tmp_path, r=raw(["h4:contact_0_in_meetings"]), s=stand(same=False), name="5_on")["verdict"] == "FAIL"


def test_missing_or_bad_values_are_never_a_pass(tmp_path):
    s = stand()
    del s["line_skipped_count"]
    assert one(tmp_path, s=s, name="1_on")["verdict"] == "UNDETERMINED"
    s = stand()
    s["max_stand_in_region_s"] = float("nan")
    assert one(tmp_path, s=s, name="2_on")["verdict"] == "UNDETERMINED"
    s = stand()
    del s["clean_stuck"]
    assert one(tmp_path, s=s, name="3_on")["verdict"] == "UNDETERMINED"
    s = stand()
    s["replay_same"] = 1
    assert one(tmp_path, s=s, name="4_on")["verdict"] == "UNDETERMINED"
    assert one(tmp_path, r={"record": {"dock": {"no_source": 0}}}, name="5_on")["verdict"] == "UNDETERMINED"
    assert one(tmp_path, r=raw(no_source=True), name="6_on")["verdict"] == "UNDETERMINED"


def test_events_without_rows_or_code_column_is_undetermined(tmp_path):
    d = run_dir(tmp_path, "1_on", "on")
    (d / "events.csv").write_text("time_s,level,source,code,detail\n", encoding="utf-8")
    assert j.judge_run("on", raw(), stand(), d)["verdict"] == "UNDETERMINED"
    (d / "events.csv").write_text("a,b\n1,2\n", encoding="utf-8")
    assert j.judge_run("on", raw(), stand(), d)["verdict"] == "UNDETERMINED"


def _write_final(tmp_path, offs, ons, off_raws=None, on_params=None):
    root = tmp_path / "root"
    root.mkdir()
    for i, s in enumerate(offs, 1):
        d = run_dir(root, f"{i}_off", "off")
        r = (off_raws or {}).get(i, raw())
        (root / f"off_run{i}.raw.json").write_text(json.dumps(r), encoding="utf-8")
        (root / f"off_run{i}.json").write_text(json.dumps(j.judge_run("off", r, s, d)), encoding="utf-8")
    for i, s in enumerate(ons, 1):
        d = run_dir(root, f"{i}_on", "on", params=(on_params or {}).get(i))
        (root / f"on_run{i}.raw.json").write_text(json.dumps(raw()), encoding="utf-8")
        (root / f"on_run{i}.json").write_text(json.dumps(j.judge_run("on", raw(), s, d)), encoding="utf-8")
    return j.final(root)


def test_final_pass_and_raw_files_are_not_read_as_judgements(tmp_path):
    res = _write_final(tmp_path, [stand(stuck=1, lap_s=350, ship=330)] * 3,
                       [stand(stuck=1, lap_s=410, ship=360)] * 5)
    assert res["verdict"] == "PASS", res
    assert res["on_runs"] == 5 and res["off_runs"] == 3


def test_final_lap_and_ship_limits_per_on_run(tmp_path):
    res = _write_final(tmp_path, [stand(lap_s=350, ship=330)] * 3,
                       [stand(lap_s=410.1, ship=330)] + [stand()] * 3 + [stand(ship=360.1)])
    assert res["verdict"] == "FAIL"
    assert [p["verdict"] for p in res["on"]] == ["FAIL", "PASS", "PASS", "PASS", "FAIL"]


def test_final_stuck_mean_must_not_grow(tmp_path):
    res = _write_final(tmp_path, [stand(stuck=1)] * 3, [stand(stuck=1)] * 4 + [stand(stuck=2)])
    assert res["verdict"] == "FAIL" and res["reasons"]


def test_final_needs_five_on_and_three_off(tmp_path):
    assert _write_final(tmp_path, [stand()] * 3, [stand()] * 4)["verdict"] == "UNDETERMINED"


def test_final_baseline_needs_two_usable_off_runs(tmp_path):
    res = _write_final(tmp_path, [stand(same=False), stand(same=False), stand()], [stand()] * 5)
    assert res["verdict"] == "UNDETERMINED" and res["off_used"] == ["3_off"]


def test_final_baseline_skips_an_off_run_that_did_not_ship_all(tmp_path):
    # 출고 8/8을 어긴 끔 판(마지막 출고가 이르다)은 바탕에서 빠진다: 남은 두 판 평균 330 + 30을 넘으면 불합격
    res = _write_final(tmp_path, [stand(ship=100), stand(ship=330), stand(ship=330)], [stand(ship=361)] * 5,
                       off_raws={1: raw(["h4:orders_8_of_8"])})
    assert res["off_used"] == ["2_off", "3_off"] and res["verdict"] == "FAIL"


def test_final_off_runs_failing_other_h4_items_still_give_the_baseline(tmp_path):
    res = _write_final(tmp_path, [stand()] * 3, [stand()] * 5, off_raws={1: raw(["h4:contact_0_in_meetings"])})
    assert res["verdict"] == "PASS" and len(res["off_used"]) == 3


def test_final_params_copies_must_differ_only_in_the_switch(tmp_path):
    other = PARAMS.format(v="true").replace("clean_band_from_plan: true", "clean_band_from_plan: false")
    res = _write_final(tmp_path, [stand()] * 3, [stand()] * 5, on_params={3: other})
    assert res["verdict"] == "UNDETERMINED"


def test_final_malformed_judgement_is_undetermined(tmp_path):
    root = tmp_path / "x"
    root.mkdir()
    res = _write_final(root, [stand()] * 3, [stand()] * 5)
    assert res["verdict"] == "PASS"
    (root / "root" / "on_run5.json").write_text('{"verdict": "PASS"}', encoding="utf-8")
    assert j.final(root / "root")["verdict"] == "UNDETERMINED"


def test_no_lap_in_an_incomplete_record_is_undetermined(tmp_path):
    out = one(tmp_path, s=stand(lap=False, complete=False))
    assert out["verdict"] == "UNDETERMINED" and "first_lap_not_done" not in out["reasons"]


def test_final_baseline_skips_an_off_run_that_failed_and_was_undetermined(tmp_path):
    # 재생이 다르고(판정 못 함) 접촉으로 불합격인 끔 판은 FAIL이지만 바탕에 쓰지 않는다
    res = _write_final(tmp_path, [stand(same=False, ship=100), stand(ship=330), stand(ship=330)], [stand(ship=361)] * 5,
                       off_raws={1: raw(["h4:contact_0_in_meetings"])})
    assert res["off_used"] == ["2_off", "3_off"] and res["verdict"] == "FAIL"


def test_final_a_stored_undetermined_without_its_reason_is_malformed(tmp_path):
    root = tmp_path / "x"
    root.mkdir()
    assert _write_final(root, [stand()] * 3, [stand()] * 5)["verdict"] == "PASS"
    p = root / "root" / "on_run2.json"
    r = json.loads(p.read_text(encoding="utf-8"))
    r["verdict"] = "UNDETERMINED"
    p.write_text(json.dumps(r), encoding="utf-8")
    assert j.final(root / "root")["verdict"] == "UNDETERMINED"
    del r["undetermined"]
    p.write_text(json.dumps(r), encoding="utf-8")
    assert j.final(root / "root")["verdict"] == "UNDETERMINED"


def test_no_lap_with_a_replay_that_differs_is_undetermined(tmp_path):
    out = one(tmp_path, s=stand(lap=False, same=False))
    assert out["verdict"] == "UNDETERMINED" and "first_lap_not_done" not in out["reasons"]


def test_final_rejects_a_stored_fail_without_reasons_and_rechecks_the_stand(tmp_path):
    root = tmp_path / "x"
    root.mkdir()
    assert _write_final(root, [stand()] * 3, [stand()] * 5)["verdict"] == "PASS"
    p = root / "root" / "off_run1.json"
    r = json.loads(p.read_text(encoding="utf-8"))
    r["verdict"] = "FAIL"
    p.write_text(json.dumps(r), encoding="utf-8")
    res = j.final(root / "root")
    assert res["verdict"] == "UNDETERMINED" and res["off_runs"] == 2
    r["verdict"] = "PASS"
    p.write_text(json.dumps(r), encoding="utf-8")
    p = root / "root" / "on_run1.json"
    r = json.loads(p.read_text(encoding="utf-8"))
    r["record"] = {k: r["record"][k] for k in ("lap_s", "last_shipped_t", "clean_stuck")}
    p.write_text(json.dumps(r), encoding="utf-8")
    assert j.final(root / "root")["verdict"] == "UNDETERMINED"
    r["record"].update({"replay_valid": True, "max_stand_in_region_s": 9.0})
    p.write_text(json.dumps(r), encoding="utf-8")
    assert j.final(root / "root")["verdict"] == "FAIL"
