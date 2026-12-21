"""person_vel_judge.py on fake evaluation folders. Run: python -m pytest learning/store_arena -q"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import d_stage_judge as J  # noqa: E402
import person_vel_judge as P  # noqa: E402
from test_d_stage_judge import N, outcomes, write_eval  # noqa: E402


def make(tmp_path, person=None, success=None, unpaired=()):
    """Runs r0, r0v (control dir) and r0vp (new dir); person[(run, seed)] = x_cross person collision prob."""
    person, success = person or {}, success or {}
    new, ctrl = str(tmp_path / "new"), str(tmp_path / "d12")
    for i, run in enumerate(("r0", "r0v", "r0vp")):
        root = new if run == "r0vp" else ctrl
        for k in J.SEEDS:
            for c in J.CELLS:
                rng = np.random.default_rng(1000 * k + 10 * J.CELLS.index(c) + i)
                pp = person.get((run, k), 0.4) if c == "xcross" else 0.0
                ps = success.get((run, k, c), 0.25 if c == "xcross" else 0.6)
                code, hit = outcomes(rng, pp, ps)
                scene = np.array([f"x{j}" for j in range(N)]) if (run, k) in unpaired else None
                write_eval(J.eval_dir(root, f"{run}_s{k}", c), code, hit, scene=scene)
    return new, ctrl


def test_missing_evaluations_are_listed(tmp_path):
    res = P.judge(str(tmp_path / "a"), str(tmp_path / "b"))
    assert not res["complete"] and len(res["missing"]) == 3 * 2 * 3


def test_same_runs_fail(tmp_path):
    res = P.judge(*make(tmp_path))
    assert res["complete"] and not res["pass"]
    assert len(res["rows"]) == 2 * 3 * 2  # controls x conditions x seeds
    assert all(r["paired"] for r in res["rows"])


def test_passes_when_collisions_drop_against_both_controls_and_success_holds(tmp_path):
    person = {("r0vp", 1): 0.15, ("r0vp", 2): 0.15}
    res = P.judge(*make(tmp_path, person=person))
    assert res["pass"], [r for r in res["rows"] if not r["met"]]
    assert {r["control"] for r in res["rows"]} == {"r0", "r0v"}


def test_one_control_not_beaten_fails(tmp_path):
    person = {("r0vp", 1): 0.15, ("r0vp", 2): 0.15, ("r0v", 1): 0.15, ("r0v", 2): 0.15}
    res = P.judge(*make(tmp_path, person=person))
    assert not res["pass"]
    bad = [r for r in res["rows"] if not r["met"]]
    assert bad and all(r["control"] == "r0v" and r["cond"] == 1 for r in bad)


def test_success_drop_fails(tmp_path):
    person = {("r0vp", 1): 0.15, ("r0vp", 2): 0.15}
    success = {("r0vp", 2, "aisle"): 0.45}
    res = P.judge(*make(tmp_path, person=person, success=success))
    assert not res["pass"]
    assert any(r["cell"] == "aisle" and r["seed"] == 2 and not r["met"] for r in res["rows"])


def test_timeouts_and_flips_do_not_decide(tmp_path):
    person = {("r0vp", 1): 0.15, ("r0vp", 2): 0.15}
    res = P.judge(*make(tmp_path, person=person))
    assert {r["metric"] for r in res["reference_rows"]} == {"timeout", "flips"}
    assert res["pass"]


def test_unpaired_runs_use_independent_se_and_are_noted(tmp_path):
    res = P.judge(*make(tmp_path, unpaired={("r0vp", 1)}))
    assert any(not r["paired"] for r in res["rows"])
    assert any("not paired" in n for n in res["notes"])


def test_command_line_writes_both_files(tmp_path):
    new, ctrl = make(tmp_path)
    js, md = str(tmp_path / "j.json"), str(tmp_path / "j.md")
    assert P.main(["x", new, ctrl, js, md]) == 0
    assert os.path.isfile(js) and "Verdict: FAIL" in open(md, encoding="utf-8").read()
