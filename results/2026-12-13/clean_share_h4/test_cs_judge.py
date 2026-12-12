"""cs_judge.py 시험(ROS 없이): 종합 판정 논리와, 옛 H4 판 폴더 꼴을 흉내 낸 작은 판 폴더에서 판정 흐름 전체.
python3 -m pytest -q test_cs_judge.py
옛 판 폴더 그대로 돌리는 시험은 test_old_run.py(ROS · 설치본 환경, OLD_H4_RUN이 있을 때만)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import cs_judge as cj  # noqa: E402
import h4_judge  # noqa: E402 - cs_judge가 경로를 넣는다
from test_side_pass import scene, yld  # noqa: E402

GOOD = {k: True for k in cj.EIGHT}
DOCK = {"D1": True, "D2": True, "D3": True}


def run(name, status="valid", feature=True, **kw):
    r = {"run": name, "status": status, "invalid_why": [] if status == "valid" else ["MEMSTOP"],
         "items": dict(GOOD) if status == "valid" else {}, "dock": dict(DOCK) if status == "valid" else {},
         "blocked": False if status == "valid" else None, "time_record": {},
         "side_pass_n": (1 if feature else 0) if status == "valid" else None,
         "feature": feature if status == "valid" else None, "undetermined": []}
    r.update(kw)
    return r


def three(n=3, **items):
    return {"summary": True, "runs": n, "items": {**GOOD, **items}}


def test_eight_items_are_the_gate_items_without_the_time_item():
    assert len(cj.EIGHT) == 8 and "cleaner_o_in_sum_le_274.5" not in cj.EIGHT
    assert set(cj.EIGHT) == {"orders_8_of_8", "clean_stuck_sum_0", "wall_shelf_gap_over_0", "whole_run_touch_0",
                             "contact_0_in_meetings", "meeting_gap_over_0.034", "all_robots_idle",
                             "pode_fsm_deaths_0"}


def test_pass_with_two_feature_runs_and_names_the_run_without_it():
    v = cj.verdict([run("run1"), run("run2", feature=False), run("run3")], three())
    assert v["verdict"] == "pass" and v["no_feature"] == ["run2"] and v["feature_runs"] == 2


def test_fail_when_only_one_run_shows_the_feature():
    v = cj.verdict([run("run1"), run("run2", feature=False), run("run3", feature=False)], three())
    assert v["verdict"] == "fail" and "feature seen in 1 of 3" in v["fail"][0]


def test_a_failed_item_fails_even_with_an_invalid_run():
    v = cj.verdict([run("run1", items={**GOOD, "orders_8_of_8": False}), run("run2", status="invalid"),
                    run("run3")], three(n=2, orders_8_of_8=False))
    assert v["verdict"] == "fail" and v["rerun"] == ["run2"]


def test_invalid_run_without_failures_is_undecidable_and_asks_for_a_rerun():
    v = cj.verdict([run("run1"), run("run2", status="invalid"), run("run3")], three(n=2))
    assert v["verdict"] == "undecidable" and v["rerun"] == ["run2"]


def test_missing_run_is_undecidable():
    v = cj.verdict([run("run1"), run("run2"), run("run3", status="missing")], three(n=2))
    assert v["verdict"] == "undecidable" and v["rerun"] == ["run3"]


def test_blocked_at_o_in_fails():
    v = cj.verdict([run("run1", blocked=True), run("run2"), run("run3")], three())
    assert v["verdict"] == "fail" and cj.BLOCKED in v["fail"][0]


def test_dock_false_fails_and_dock_unknown_is_undecidable():
    assert cj.verdict([run("run1", dock={**DOCK, "D2": False}), run("run2"), run("run3")], three())["verdict"] == "fail"
    v = cj.verdict([run("run1", dock={"D1": True}), run("run2"), run("run3")], three())
    assert v["verdict"] == "undecidable"


def test_unknown_side_pass_or_item_is_undecidable():
    # 기능을 본 판이 하나뿐이고 하나를 모르면 판정 못 함(둘을 이미 봤으면 합격, 다른 시험)
    assert cj.verdict([run("run1", feature=None), run("run2", feature=False), run("run3")],
                      three())["verdict"] == "undecidable"
    assert cj.verdict([run("run1", items={**GOOD, "whole_run_touch_0": None}), run("run2"), run("run3")],
                      three())["verdict"] == "undecidable"


def test_three_run_item_false_fails_and_missing_summary_is_undecidable():
    assert cj.verdict([run("run1"), run("run2"), run("run3")], three(clean_stuck_sum_0=False))["verdict"] == "fail"
    assert cj.verdict([run("run1"), run("run2"), run("run3")], None)["verdict"] == "undecidable"


def test_time_items_do_not_fail():
    v = cj.verdict([run("run1"), run("run2"), run("run3")], three(**{"cleaner_o_in_sum_le_274.5": False}))
    assert v["verdict"] == "pass"


# ---- 작은 판 폴더(옛 H4 판 폴더 꼴: DONE, run_meta.txt, fleet_check.json, fleet_record.jsonl, events.csv) ----

def events_csv(n=8):
    rows = ["time_s,level,source,code,detail"]
    t = 10.0
    for i in range(n):
        robot = ("pode1", "pode2")[i % 2]
        for at, front, dock in (("WORK", "W_F", "W"), ("OUTBOUND", "O_F", "O")):
            rows.append(f'{t},INFO,{robot},DOCK_FRONT,"faces the marker at {front}, docks into {dock}"')
            rows.append(f'{t + 1},INFO,{robot},DOCKED,"at {at}: x 0.4 cm"')
            t += 2
    return "\n".join(rows) + "\n"


def make_run(d: Path, rtf=0.95, done=True, domain=95):
    d.mkdir(parents=True)
    (d / "run_meta.txt").write_text(
        f"[{d.name}] start 2026-12-13T01:00:00+09:00 clean_share build=/x domain={domain} partition=p slot=s\n"
        f"[{d.name}] launch exit 0 after 400s 2026-12-13T01:06:40+09:00\n", encoding="utf-8")
    (d / "fleet_check.json").write_text(json.dumps({"real_time_factor": rtf}), encoding="utf-8")
    rec = [{"recorded": True, "robots": ["pode1", "pode2", "pode3"], "cleaners": ["pode3"]},
           yld(30.0, "goes for pode2 to (0.438, 0.537): pode2 waits")]
    (d / "fleet_record.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rec), encoding="utf-8")
    (d / "events.csv").write_text(events_csv(), encoding="utf-8")
    (d / "cs_meta.json").write_text(json.dumps({"domain": domain}), encoding="utf-8")
    if done:
        (d / "DONE").write_text("2026-12-13T01:07:00+09:00\n", encoding="utf-8")


def found(name, o_in_s=80.0):
    """analyze_h4.analyze()가 내는 판 값 가운데 h4_judge.run_row가 읽는 것(합격 값)."""
    pair = {"touch_n": 0, "gap_m": 0.05}
    return {"run": name, "record_last_t": 380.0, "orders_shipped": 8, "clean_stuck": [],
            "encounter": {"met": True, "order_t": 200.0}, "q2_window_gap": pair,
            "truth_gaps": {"wall": {"gap_m": 0.02}, "shelf": {"gap_m": 0.03}},
            "fleet_check": {"real_time_factor": 0.95}, "truth_samples": {"pode1": 9000, "pode2": 9000, "pode3": 9000},
            "o_in_wait": {"cleaner_s": o_in_s, "transport_s": 10.0}, "o_in_stops_over_10s": [],
            "whole_run_touch": {k: pair for k in h4_judge.TOUCH_PAIRS}, "clean_yield": {"all": 1}}


class FakeAnalysis:
    """analyze_h4 · bag 대신: 판 이름마다 정한 값과 참 자세를 낸다."""

    def __init__(self, truths, o_in=None):
        self.truths, self.o_in = truths, o_in or {}

    def __call__(self, d: Path):
        row = {**h4_judge.run_row(found(d.name, self.o_in.get(d.name, 80.0))),
               "g4": {"all_robots_idle": True, "pode_fsm_deaths_0": True, "contact_0_safety": True, "safety": {}}}
        rec = [json.loads(x) for x in (d / "fleet_record.jsonl").read_text(encoding="utf-8").splitlines()]
        return row, self.truths[d.name], rec


def test_fixture_runs_pass_and_files_are_written(tmp_path):
    for i in (1, 2, 3):
        make_run(tmp_path / f"run{i}")
    res, runs, tot = cj.judge(tmp_path, FakeAnalysis({"run1": scene(), "run2": scene(cleaner_v=0.0), "run3": scene()}))
    assert res["verdict"] == "pass", res
    assert [r["side_pass_n"] for r in runs] == [1, 0, 1] and res["no_feature"] == ["run2"]
    assert all(r["dock"] == DOCK for r in runs) and tot["runs"] == 3
    for f in ("judge_one.jsonl", "dock.json", "g4_run.json", "side_pass.json"):
        assert (tmp_path / "run1" / f).is_file()
    g4 = json.loads((tmp_path / "run1" / "g4_run.json").read_text(encoding="utf-8"))
    assert g4 == {"reasons": [], "undetermined": None, "cleaner_o_in_s": 80.0}
    assert (tmp_path / "h4_judge_all.jsonl").is_file()


def test_fixture_low_rtf_run_is_invalid_and_blocked_run_fails(tmp_path):
    make_run(tmp_path / "run1")
    make_run(tmp_path / "run2", rtf=0.5)
    make_run(tmp_path / "run3")
    fa = FakeAnalysis({f"run{i}": scene() for i in (1, 2, 3)}, o_in={"run3": 200.0})
    res, runs, _ = cj.judge(tmp_path, fa)
    assert runs[1]["status"] == "invalid" and "real-time factor" in runs[1]["invalid_why"][0]
    assert runs[2]["blocked"] is True and runs[2]["time_record"]["time_reasons"] == ["time:cleaner_o_in_s>95.8"]
    assert res["verdict"] == "fail" and res["rerun"] == ["run2"]


def test_fixture_run_marked_invalid_by_the_runner_is_invalid(tmp_path):
    make_run(tmp_path / "run1", done=False)
    (tmp_path / "run1" / "INVALID").write_text('{"invalid": ["MEMSTOP"]}\n', encoding="utf-8")
    r = cj.judge_run(tmp_path / "run1", FakeAnalysis({}))
    assert r["status"] == "invalid" and r["invalid_why"] == ['{"invalid": ["MEMSTOP"]}']


def test_fail_is_certain_when_the_unknown_run_cannot_reach_two_feature_runs():
    v = cj.verdict([run("run1", feature=False), run("run2", feature=False),
                    run("run3", feature=None, side_pass_n=None)], three())
    assert v["verdict"] == "fail" and "at most 1 of 3" in v["fail"][0]
    # 두 판이 모를 때는 아직 판정 못 함이다
    v = cj.verdict([run("run1", feature=False), run("run2", feature=None, side_pass_n=None),
                    run("run3", status="invalid")], three(n=2))
    assert v["verdict"] == "undecidable"


def test_blocked_from_the_analysed_time_even_when_g4_judge_could_not_judge():
    over = cj.g4_judge.H4_O_IN_BLOCKED + 0.1
    assert cj.blocked_of(over, {"reasons": [], "undetermined": "domain mismatch"}) is True
    assert cj.blocked_of(80.0, {"reasons": [], "undetermined": "domain mismatch"}) is None
    assert cj.blocked_of(80.0, {"reasons": []}) is False
    assert cj.blocked_of(None, {"reasons": [cj.BLOCKED]}) is True
    assert cj.blocked_of(None, {"reasons": []}) is None


def test_a_tool_error_in_one_run_leaves_the_others_judged(tmp_path, monkeypatch):
    real = cj.judge_run

    def flaky(d, analysis):
        if d.name == "run2":
            raise RuntimeError("dock_check broke")
        return {**run(d.name), "items": {**GOOD, "orders_8_of_8": False}} if d.name == "run1" else run(d.name)
    monkeypatch.setattr(cj, "judge_run", flaky)
    try:
        v, runs, _ = cj.judge(tmp_path, analysis=object())
    finally:
        monkeypatch.setattr(cj, "judge_run", real)
    assert runs[1]["undetermined"] == ["tool error: RuntimeError('dock_check broke')"]
    assert v["verdict"] == "fail" and "run1: orders_8_of_8" in v["fail"]


def test_fixture_run_with_a_truth_gap_and_no_event_is_undecidable_not_without_feature(tmp_path):
    for i in (1, 2, 3):
        make_run(tmp_path / f"run{i}")
    gap = scene()
    gap["pode1"] = [p for p in gap["pode1"] if not (10.0 < p[0] < 11.0)]
    res, runs, _ = cj.judge(tmp_path, FakeAnalysis({"run1": scene(), "run2": gap, "run3": scene(cleaner_v=0.0)}))
    assert runs[1]["feature"] is None and runs[1]["side_pass_n"] == 0
    assert res["verdict"] == "undecidable" and res["no_feature"] == ["run3"]


def test_an_unknown_third_run_does_not_hold_back_a_pass_seen_in_two_runs():
    v = cj.verdict([run("run1"), run("run2"),
                    run("run3", feature=None, side_pass_n=0,
                        undetermined=["side pass: none seen but carrier truth missing 0.80 s while the cleaner "
                                      "was on a wide line"])], three())
    assert v["verdict"] == "pass" and v["feature_runs"] == 2
    # 기능 말고 다른 것을 모르면 여전히 판정 못 함이다
    v = cj.verdict([run("run1"), run("run2"), run("run3", dock={**DOCK, "D2": None})], three())
    assert v["verdict"] == "undecidable"
