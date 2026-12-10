"""사람 모형 Gazebo 판 도구: 같은 실패 두 번으로 멈춘 칸의 비정상 종료 모서리."""
import json
import re
import subprocess

from test_person_model_gz import BASE_MEAN, TOOL, make, pj


def put(folder, *recs):
    folder.mkdir(parents=True, exist_ok=True)
    for i, rec in enumerate(recs):
        (folder / f"trial_{i}.json").write_text(json.dumps(rec), encoding="utf-8")


def test_the_verdict_counts_failures_of_an_aborted_attempt(tmp_path):
    put(tmp_path / "aborted_p_stay_rpp_190000", make(plan_gap=0.5))
    put(tmp_path / "p_stay_rpp", make(plan_gap=0.5))
    cell = pj.judge_root(tmp_path)["cells"]["p_stay_rpp"]
    assert cell["early_stop"].startswith("same failure twice G4")
    assert len(cell["prior"]) == 1 and cell["prior"][0]["file"].endswith("trial_0.json")
    assert cell["prior_fails"]["G4"] == 1
    assert cell["judged"] == 1  # 통과 판정은 이번 시도만 본다


def test_a_cell_with_only_aborted_records_is_still_judged(tmp_path):
    put(tmp_path / "aborted_p_stay_rpp_190000", make(plan_gap=0.5), make(plan_gap=0.5))
    (tmp_path / "p_stay_rpp").mkdir()
    result = pj.judge_root(tmp_path)
    assert result["cells"]["p_stay_rpp"]["early_stop"].startswith("same failure twice G4")
    assert "p_stay_rpp" in result["missing"]  # 이번 시도 기록이 없으면 전처럼 빠진 칸(검토 뒤 되돌림)


def test_the_prior_attempts_alone_stop_before_a_trial(tmp_path):
    put(tmp_path / "aborted_p_stay_rpp_190000", make(plan_gap=0.5), make(plan_gap=0.5))
    prior, _ = pj.prior_split(pj.prior_records(tmp_path, "p_stay_rpp"), BASE_MEAN)
    why = pj.early_stop([], 0, (), prior)
    assert why.startswith("same failure twice G4")
    cell = tmp_path / "p_stay_rpp"
    cell.mkdir()
    assert pj.record_early_stop(cell, why) == 6
    assert (cell / "EARLY_STOP").read_text().splitlines()[0] == why
    assert pj.record_early_stop(cell, "contact") == 3


def test_the_loop_checks_the_stop_before_the_first_trial():
    src = (TOOL / "person_run.py").read_text(encoding="utf-8")
    body = src[src.index("def loop("):]
    probe = "pj.early_stop([], len(prior_dropped), prior_dropped, prior)"
    assert probe in body
    pre = body.index(probe)
    assert pre < body.index("while len(verdicts) < want") < body.index("self.trial(k, params)")
    assert re.search(r"if why:\n\s+return pj\.record_early_stop", body[pre:])


def test_a_refused_rerun_still_writes_the_verdict(tmp_path):
    put(tmp_path / "aborted_p_stay_rpp_190000", make(plan_gap=0.5))
    put(tmp_path / "p_stay_rpp", make(plan_gap=0.5))
    (tmp_path / "p_stay_rpp" / "EARLY_STOP").write_text("same failure twice G4\nloadavg 1\n",
                                                        encoding="utf-8")
    out = subprocess.run(["bash", str(TOOL / "run_person_gz.sh"), "--domain", "98",
                          "--out", str(tmp_path)], capture_output=True, text=True, timeout=120)
    assert out.returncode == 6
    verdict = json.loads((tmp_path / "verdict.json").read_text(encoding="utf-8"))
    assert verdict["cells"]["p_stay_rpp"]["early_stop"].startswith("same failure twice G4")


# ---- 검토(12-10 20:40) 뒤 더함 ----
def _mppi(rec, rtf, contact=False):
    rec = dict(rec, ctl="mppi", rtf=rtf)
    if contact:
        rec["min_clearance"] = 0.0
    return rec


def test_a_discarded_prior_trial_with_contact_still_stops_the_cell(tmp_path):
    hit = make("p_stay")
    v = pj.judge_trial(hit, BASE_MEAN)
    hit = dict(hit, ctl="mppi", rtf=0.5)
    put(tmp_path / "aborted_p_stay_mppi_190000", hit)
    recs = pj.prior_records(tmp_path, "p_stay_mppi")
    kept, dropped = pj.prior_split(recs, BASE_MEAN)
    assert kept == [] and len(dropped) == 1
    dropped[0]["contact"] = [None, True]  # 버린 판에서 접촉이 나온 경우
    assert pj.early_stop([], len(dropped), dropped, kept) == "contact"
    assert v  # make 기록이 판정되는지만 확인


def test_discarded_trials_of_earlier_attempts_count_toward_the_discard_limit(tmp_path):
    put(tmp_path / "aborted_p_stay_mppi_190000", *[dict(make("p_stay"), ctl="mppi", rtf=0.5)
                                                   for _ in range(4)])
    kept, dropped = pj.prior_split(pj.prior_records(tmp_path, "p_stay_mppi"), BASE_MEAN)
    assert pj.early_stop([], len(dropped), dropped, kept) == "more than 3 discarded (RTF)"
    cell = pj.judge_root(tmp_path)["cells"]["p_stay_mppi"]
    assert cell["early_stop"] == "more than 3 discarded (RTF)"


def test_an_unreadable_trial_file_counts_as_g0_and_does_not_stop_the_report(tmp_path):
    put(tmp_path / "p_stay_rpp", make())
    (tmp_path / "p_stay_rpp" / "trial_1.json").write_text('{"cell": "p_st', encoding="utf-8")
    put(tmp_path / "aborted_p_stay_rpp_190000")
    (tmp_path / "aborted_p_stay_rpp_190000" / "trial_0.json").write_text("", encoding="utf-8")
    cell = pj.judge_root(tmp_path)["cells"]["p_stay_rpp"]
    assert cell["criteria"]["G0"]["fails"] == 1
    assert cell["prior_fails"].get("G0") == 1


def test_a_reference_cell_with_only_earlier_attempts_stays_missing(tmp_path):
    put(tmp_path / "aborted_ref_off_rpp_190000", make("p_stay"))
    result = pj.judge_root(tmp_path)
    assert "ref_off_rpp" in result["missing"]


def test_the_chain_runs_the_crash_tests_too():
    text = (TOOL / "go.sh").read_text(encoding="utf-8")
    assert "test_person_model_gz_crash.py" in text
