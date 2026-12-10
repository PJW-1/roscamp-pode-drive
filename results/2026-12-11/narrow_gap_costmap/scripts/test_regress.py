"""regress.py 시험(criteria.md 1 · 2절). python3 -m pytest -q test_regress.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import regress  # noqa: E402


def put(root: Path, rel: str, rows: list[dict]) -> None:
    """판 이름이 없는 판 줄에는 차례대로 이름을 붙인다(실제 판정 도구는 늘 run을 적는다)."""
    rows = [r if r.get("summary") or "run" in r or "facts" in r else {**r, "run": f"r{i}"} for i, r in enumerate(rows)]
    p = root / rel
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")


def g4_row(verdict="PASS", t=220.0):
    return {"verdict": verdict, "record": {"orders": {"duration_s": t}}}


LAP_N = iter(range(10 ** 6))


def lap_row(verdict="pass", done=130.0, cover=0.895, run=None):
    """rs_judge.py --json 한 줄: 판 이름은 facts.run에 있다."""
    run = run or f"lap_main_{next(LAP_N)}"
    return {"verdict": verdict, "facts": {"run": run, "lap_done": done, "coverage_truth": cover}}


def cart_rows(verdict="통과", times=(12.5, 12.6, 12.7), valid=True):
    rows = [{"valid": valid, "time_s": t} for t in times]
    return rows + [{"summary": True, "verdict": verdict}]


def h4_rows(verdict="pass", o_in=(84.0, 85.0, 86.0)):
    return [{"run": f"{i}_on", "cleaner_o_in_s": v} for i, v in enumerate(o_in, 1)] + [
        {"summary": True, "verdict": verdict}]


def test_all_good_passes(tmp_path):
    put(tmp_path, "g4/judge.jsonl", [g4_row()] * 3)
    put(tmp_path, "lap/analysis_lap_main.jsonl", [lap_row() for _ in range(3)])
    put(tmp_path, "cart/judge.jsonl", cart_rows())
    put(tmp_path, "h4/judge.jsonl", h4_rows())
    assert regress.main([str(tmp_path)]) == 0


def test_a_missing_value_in_a_valid_run_is_undetermined(tmp_path):
    put(tmp_path, "g4/judge.jsonl", [g4_row(), g4_row(), g4_row(t=None)])
    assert regress.judge("g4", tmp_path, None)["result"] == "undetermined"
    put(tmp_path, "lap/analysis_lap_main.jsonl", [lap_row(), lap_row(), lap_row(cover=None)])
    assert regress.judge("lap", tmp_path, None)["result"] == "undetermined"
    put(tmp_path, "h4/judge.jsonl", h4_rows(o_in=(84.0, None, 86.0)))
    assert regress.judge("h4", tmp_path, None)["result"] == "undetermined"
    put(tmp_path, "cart/judge.jsonl", cart_rows(times=(12.5, None, 12.7)))
    assert regress.judge("cart", tmp_path, None)["result"] == "undetermined"


def test_cart_needs_three_valid_runs(tmp_path):
    put(tmp_path, "cart/judge.jsonl", cart_rows(times=(12.5,)))
    assert regress.judge("cart", tmp_path, None)["result"] == "undetermined"


def test_an_undetermined_lap_run_makes_the_scene_undetermined(tmp_path):
    put(tmp_path, "lap/analysis_lap_main.jsonl", [lap_row() for _ in range(3)] + [lap_row(verdict="undetermined")])
    assert regress.judge("lap", tmp_path, None)["result"] == "undetermined"


def test_bounds_use_the_stricter_of_table_and_product(tmp_path):
    # 표 13.5 s < 12.9 × 1.05 = 13.545 s: 13.52는 넘는다
    put(tmp_path, "cart/judge.jsonl", cart_rows(times=(13.52, 13.52, 13.52)))
    assert regress.judge("cart", tmp_path, None)["result"] == "fail_bound"
    # 표 235.8 s < 224.6 × 1.05 = 235.83 s
    put(tmp_path, "g4/judge.jsonl", [g4_row(t=235.82)] * 3)
    assert regress.judge("g4", tmp_path, None)["result"] == "fail_bound"
    # 91.2 × 1.05 = 95.76 s < 표 95.8 s
    put(tmp_path, "h4/judge.jsonl", h4_rows(o_in=(95.78, 80.0, 80.0)))
    assert regress.judge("h4", tmp_path, None)["result"] == "fail_bound"


def test_base_needs_three_valid_runs_to_rescue(tmp_path):
    new, base = tmp_path / "new", tmp_path / "base"
    put(new, "cart/judge.jsonl", cart_rows(times=(14.0, 14.0, 14.0)))
    put(base, "cart/judge.jsonl", cart_rows(times=(14.0,)))
    r = regress.judge("cart", new, base)
    assert r["result"] == "undetermined"
    put(base, "cart/judge.jsonl", cart_rows(times=(14.0, 13.9, 14.0)))
    assert regress.judge("cart", new, base)["result"] == "pass"


def test_base_with_a_missing_value_cannot_rescue(tmp_path):
    new, base = tmp_path / "new", tmp_path / "base"
    put(new, "g4/judge.jsonl", [g4_row(t=240.0)] * 3)
    put(base, "g4/judge.jsonl", [g4_row(t=239.0), g4_row(t=239.0), g4_row(t=None)])
    assert regress.judge("g4", new, base)["result"] == "undetermined"


def test_original_failure_is_not_rescued(tmp_path):
    put(tmp_path, "g4/judge.jsonl", [g4_row(), g4_row(verdict="FAIL"), g4_row()])
    assert regress.judge("g4", tmp_path, None)["result"] == "fail_original"
    assert regress.main([str(tmp_path), "--scene", "g4"]) == 4


def test_a_broken_input_is_undetermined_not_a_crash(tmp_path):
    p = tmp_path / "g4" / "judge.jsonl"
    p.parent.mkdir(parents=True)
    p.write_text("{not json\n", encoding="utf-8")
    assert regress.main([str(tmp_path), "--scene", "g4"]) == 3


def test_an_undetermined_base_cannot_rescue(tmp_path):
    new, base = tmp_path / "new", tmp_path / "base"
    put(new, "lap/analysis_lap_main.jsonl", [lap_row(done=140.0) for _ in range(3)])
    put(base, "lap/analysis_lap_main.jsonl", [lap_row(done=139.0) for _ in range(3)] + [lap_row(verdict="undetermined")])
    assert regress.judge("lap", new, base)["result"] == "undetermined"
    put(new, "h4/judge.jsonl", h4_rows(o_in=(97.0, 80.0, 80.0)))
    put(base, "h4/judge.jsonl", h4_rows(o_in=(96.0, 80.0, 80.0))[:-1])  # 종합 줄 없음
    assert regress.judge("h4", new, base)["result"] == "undetermined"


def test_a_lap_row_without_a_known_verdict_is_undetermined(tmp_path):
    put(tmp_path, "lap/analysis_lap_main.jsonl", [lap_row() for _ in range(3)] + [{"facts": {}}])
    assert regress.judge("lap", tmp_path, None)["result"] == "undetermined"
    put(tmp_path, "lap/analysis_lap_main.jsonl", [lap_row() for _ in range(3)] + [lap_row(verdict="odd")])
    assert regress.judge("lap", tmp_path, None)["result"] == "undetermined"


def test_a_non_finite_value_is_undetermined(tmp_path):
    p = tmp_path / "g4" / "judge.jsonl"
    p.parent.mkdir(parents=True)
    p.write_text('{"verdict": "PASS", "record": {"orders": {"duration_s": 220.0}}}\n' * 2
                 + '{"verdict": "PASS", "record": {"orders": {"duration_s": NaN}}}\n', encoding="utf-8")
    assert regress.judge("g4", tmp_path, None)["result"] == "undetermined"


def test_a_g4_row_without_a_known_verdict_is_undetermined(tmp_path):
    put(tmp_path, "g4/judge.jsonl", [g4_row()] * 3 + [{"record": {}}])
    assert regress.judge("g4", tmp_path, None)["result"] == "undetermined"


def test_a_boolean_is_not_a_number(tmp_path):
    put(tmp_path, "g4/judge.jsonl", [dict(g4_row(), run=f"run{i}", record={"orders": {"duration_s": False}})
                                     for i in range(3)])
    assert regress.judge("g4", tmp_path, None)["result"] == "undetermined"


def test_the_same_run_twice_is_undetermined(tmp_path):
    put(tmp_path, "g4/judge.jsonl", [dict(g4_row(), run="run1")] * 3)
    assert regress.judge("g4", tmp_path, None)["result"] == "undetermined"
    put(tmp_path, "g4/judge.jsonl", [dict(g4_row(), run=f"run{i}") for i in range(3)])
    assert regress.judge("g4", tmp_path, None)["result"] == "pass"


def test_no_scene_is_a_usage_error(tmp_path):
    import pytest
    with pytest.raises(SystemExit) as e:
        regress.main([str(tmp_path), "--scene"])
    assert e.value.code != 0


def test_the_same_lap_run_twice_is_undetermined(tmp_path):
    put(tmp_path, "lap/analysis_lap_main.jsonl", [lap_row(run="lap_main_1") for _ in range(3)])
    assert regress.judge("lap", tmp_path, None)["result"] == "undetermined"
