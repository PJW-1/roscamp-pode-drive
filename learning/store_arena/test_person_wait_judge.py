"""person_wait_judge.py on fake evaluation folders. Run: python -m pytest learning/store_arena -q"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import d_stage_judge as J  # noqa: E402
import person_wait_judge as W  # noqa: E402
from test_d_stage_judge import N, outcomes, write_eval  # noqa: E402


def write(root, run, cell, person, success, i=0, extra=None, done=True):
    rng = np.random.default_rng(100 * J.CELLS.index(cell) + i)
    d = J.eval_dir(root, run, cell)
    write_eval(d, *outcomes(rng, person, success))
    if done:
        open(os.path.join(d, ".done"), "w").close()
    if extra:
        z = dict(np.load(os.path.join(d, "episodes.npz")))
        np.savez_compressed(os.path.join(d, "episodes.npz"), **z, **extra)


def r3_roots(tmp_path, person, success=None):
    """person[(cand, seed)] = x_cross person collision probability; the control has 0.39."""
    new, ctrl = str(tmp_path / "new"), str(tmp_path / "pv21")
    success = success or {}
    for i, run in enumerate((W.CTRL, *W.CANDS)):
        for k in W.SEEDS:
            for c in W.CELLS:
                pp = person.get((run, k), 0.39) if c == "xcross" else 0.0
                ps = success.get((run, k, c), 0.5 if c == "xcross" else 0.7)
                write(ctrl if run == W.CTRL else new, f"{run}_s{k}", c, pp, ps, 10 * i + k)
    return new, ctrl


def test_each_candidate_is_judged_alone(tmp_path):
    res = W.judge_r3(*r3_roots(tmp_path, {("r3b", 1): 0.25, ("r3b", 2): 0.30}))
    assert res["complete"]
    assert not res["candidates"]["r3a"]["pass"] and res["candidates"]["r3b"]["pass"]


def test_one_seed_at_or_over_the_limit_fails(tmp_path):
    res = W.judge_r3(*r3_roots(tmp_path, {("r3a", 1): 0.20, ("r3a", 2): 0.42}))
    c = res["candidates"]["r3a"]
    assert c["cond1_by_seed"] == {1: True, 2: False} and not c["pass"]


def test_success_drop_in_another_scene_fails(tmp_path):
    person = {("r3a", 1): 0.2, ("r3a", 2): 0.2}
    res = W.judge_r3(*r3_roots(tmp_path, person, {("r3a", 2, "aisle"): 0.55}))
    c = res["candidates"]["r3a"]
    assert all(c["cond1_by_seed"].values()) and not c["pass"]
    assert [(r["cell"], r["seed"]) for r in c["rows"] if not r["met"]] == [("aisle", 2)]


def test_one_finished_candidate_is_still_judged(tmp_path):
    new, ctrl = r3_roots(tmp_path, {("r3a", 1): 0.2, ("r3a", 2): 0.2})
    os.remove(os.path.join(J.eval_dir(new, "r3b_s2", "demo1"), "episodes.npz"))
    res = W.judge_r3(new, ctrl)
    assert not res["complete"] and res["candidates"]["r3a"]["pass"] and "r3b" not in res["candidates"]
    assert res["chosen"] is None  # the other candidate may still win the comparison


def test_an_evaluation_that_did_not_finish_is_not_judged(tmp_path):
    """play.py can fail after episodes.npz: only the queue's .done says that the step succeeded."""
    new, ctrl = r3_roots(tmp_path, {("r3a", 1): 0.2, ("r3a", 2): 0.2})
    os.remove(os.path.join(J.eval_dir(new, "r3a_s1", "aisle"), ".done"))
    res = W.judge_r3(new, ctrl)
    assert not res["complete"] and "r3a" not in res["candidates"] and res["chosen"] is None


@pytest.mark.parametrize("a, b, want", [
    ((0.20, 0.24), (0.10, 0.12), ("r3b", 1)),  # means differ by more than either seed spread
    ((0.20, 0.30), (0.18, 0.26), ("r3a", 1)),  # within the larger spread: the smaller change of the reward
    ((0.10, 0.12), (0.30, 0.24), ("r3a", 1)),
])
def test_choice_between_two_passing_candidates(a, b, want):
    c = {n: {"pass": True, "person_collision_xcross": dict(zip(W.SEEDS, r))} for n, r in (("r3a", a), ("r3b", b))}
    got = W.choose(c)
    assert (got["candidate"], got["seed"]) == want


def test_choice_skips_a_failed_candidate():
    c = {"r3a": {"pass": False, "person_collision_xcross": {1: 0.1, 2: 0.4}},
         "r3b": {"pass": True, "person_collision_xcross": {1: 0.3, 2: 0.2}}}
    assert W.choose(c) == {"candidate": "r3b", "seed": 2}
    c["r3b"]["pass"] = False
    assert W.choose(c) is None


def diag_roots(tmp_path):
    new, ctrl = str(tmp_path / "diag"), str(tmp_path / "pv21")
    d = np.linspace(0.4, 1.0, N)
    for k in W.SEEDS:
        write(ctrl, f"{W.CTRL}_s{k}", "xcross", 0.4, 0.5, k)
        for run, pp in (("vel0", 0.4), ("rule", 0.1)):
            write(new, f"{run}_s{k}", "xcross", pp, 0.5, k, {"splus_d": d, "splus_waiting": d < 0.65})
    write(new, "same_s1", "xcross", 0.4, 0.5, 1, {"splus_d": d, "splus_waiting": d < 0.0})
    return new, ctrl


def test_diagnosis_splits_by_start_distance_and_counts_the_avoided_share(tmp_path):
    res = W.judge_diag(*diag_roots(tmp_path))
    rule = res["runs"]["rule_s1"]
    assert rule["d_far"]["episodes"] + rule["d_near"]["episodes"] == rule["all"]["episodes"] == N
    assert rule["d_far"]["episodes"] == pytest.approx(N / 2, abs=1)
    assert rule["all"]["avoided_share"] == pytest.approx(0.75, abs=0.05)
    assert rule["d_far"]["timeout_person_never_started"] == 0.0 < rule["d_near"]["timeout_person_never_started"]
    assert res["runs"]["same_s1"]["all"]["delta"] == 0.0 and res["runs"]["same_s1"]["all"]["se"] == 0.0


def test_command_line(tmp_path):
    new, ctrl = diag_roots(tmp_path)
    js, md = str(tmp_path / "j.json"), str(tmp_path / "j.md")
    assert W.main(["x", "diag", new, ctrl, js, md]) == 0
    assert "avoided share" in open(md, encoding="utf-8").read()
    assert W.main(["x", "r3", str(tmp_path / "none"), ctrl, js, md]) == 1
