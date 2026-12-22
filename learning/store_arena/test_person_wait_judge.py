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


BAND = {"band_end": np.tile([1.0, 1.0, 0.0, 0.0, 0.0, 2.5, 0.1], (N, 1)),
        "band_names": np.array(("has", "known", "inside", "going", "hold", "held_s", "left_m"))}


def r3_roots(tmp_path, person, success=None, cands=W.CANDS):
    """person[(cand, seed)] = x_cross person collision probability; the control has 0.39."""
    new, ctrl = str(tmp_path / "new"), str(tmp_path / "pv21")
    success = success or {}
    for i, run in enumerate((W.CTRL, *cands)):
        for k in W.SEEDS:
            for c in W.CELLS:
                pp = person.get((run, k), 0.39) if c == "xcross" else 0.0
                ps = success.get((run, k, c), 0.5 if c == "xcross" else 0.7)
                write(ctrl if run == W.CTRL else new, f"{run}_s{k}", c, pp, ps, 10 * i + k,
                      extra=BAND if run.startswith(("rule", "im")) else None)
            if run != W.CTRL and not run.startswith("rule"):
                os.makedirs(os.path.join(new, f"t_{run}_s{k}"))
                open(os.path.join(new, f"t_{run}_s{k}", ".done"), "w").close()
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


def test_other_candidates_by_name_and_a_tie_goes_to_the_first(tmp_path):
    names = ("r3b600", "r3b900")
    person = {(n, k): 0.2 for n in names for k in W.SEEDS}
    new, ctrl = r3_roots(tmp_path, person, cands=names)
    res = W.judge_r3(new, ctrl, names)
    assert list(res["candidates"]) == list(names) and all(c["pass"] for c in res["candidates"].values())
    assert W.choose({n: {"pass": True, "person_collision_xcross": {1: 0.20, 2: 0.30}} for n in names[::-1]})["candidate"] == "r3b600"


def test_a_candidate_without_finished_training_is_not_judged(tmp_path):
    new, ctrl = r3_roots(tmp_path, {}, cands=("r3b600", "ruleT"))
    os.remove(os.path.join(new, "t_r3b600_s2", ".done"))
    res = W.judge_r3(new, ctrl, ("r3b600", "ruleT"))
    assert not res["complete"] and list(res["candidates"]) == ["ruleT"]  # a rule has no training of its own
    assert res["missing"] == [os.path.join(new, "t_r3b600_s2")]


def test_rules_are_judged_alone_and_say_when_collisions_only_became_timeouts(tmp_path):
    names = ("ruleT", "ruleN")
    person = {(n, k): 0.10 for n in names for k in W.SEEDS}
    new, ctrl = r3_roots(tmp_path, person, {("ruleT", k, "xcross"): 0.80 for k in W.SEEDS}, cands=names)
    res = W.judge_r3(new, ctrl, names)
    assert res["complete"] and res["chosen"] is None  # both answer their own question, nothing to export
    assert res["candidates"]["ruleT"]["xcross_success_rose"] and not res["candidates"]["ruleN"]["xcross_success_rose"]
    assert res["candidates"]["ruleT"]["held_s"][("xcross", 1)] == {"median": 2.5, "p90": 2.5}
    text = W.md_r3(res)
    assert "ruleN" in text and "became timeouts" in text


def write_timeouts(root, run, share):
    """run 의 x_cross 에피소드 가운데 앞의 share 를 시간 초과로, 나머지를 도착으로 바꿈."""
    f = os.path.join(J.eval_dir(root, run, "xcross"), "episodes.npz")
    z = dict(np.load(f))
    keys = [str(k) for k in z["keys"]]
    z["code"] = np.where(np.arange(N) < share * N, keys.index("timeout"), keys.index("success"))
    np.savez_compressed(f, **z)


def test_teacher_and_students_must_arrive_more_and_not_wait_out_the_clock(tmp_path):
    names = ("ruleR", "ruleQ", "imA", "imB", "imC")
    person = {(n, k): 0.10 for n in names for k in W.SEEDS}
    rose = {(n, k, "xcross"): 0.88 for n in ("ruleR", "ruleQ", "imB", "imC") for k in W.SEEDS}
    worse = {(n, 1, "aisle"): 0.55 for n in ("ruleQ", "imC")}
    new, ctrl = r3_roots(tmp_path, person, {**rose, **worse}, cands=names)
    write_timeouts(new, "imB_s2", 0.30)  # 70 % 도착: 성공률은 올랐지만 30 % 는 서 있다 끝남
    res = W.judge_r3(new, ctrl, names, strict=True)["candidates"]
    assert res["ruleR"]["pass"] and not res["ruleR"]["ppo_next"]
    assert not res["imA"]["pass"] and not any(res["imA"]["rose_by_seed"].values())
    assert not res["imB"]["pass"] and res["imB"]["timeout_ok_by_seed"] == {1: True, 2: False} and not res["imB"]["ppo_next"]
    assert not res["imC"]["pass"] and res["imC"]["ppo_next"]  # x_cross 셋은 맞고 aisle 만 틀림: 3번으로 감
    assert not res["ruleQ"]["pass"] and not res["ruleQ"]["ppo_next"]  # 선생이 떨어지면 학습은 없음
    assert "unseen_inside" in res["imB"] and "unseen_inside" not in res["ruleR"]
    loose = W.judge_r3(new, ctrl, names)["candidates"]
    assert loose["imA"]["pass"] and loose["imB"]["pass"] and "ppo_next" not in loose["imB"]
    text = W.md_r3(W.judge_r3(new, ctrl, names, strict=True))
    assert "## imB: FAIL" in text and "timeouts" in text and "## ruleR: PASS" in text


def watched(root, run, code, hit, inside, known, has=1.0):
    """--person_band watch 로 남긴 x_cross 평가: 끝난 때 띠 안이었는지, 정책이 사람을 봤는지."""
    z = np.zeros((len(code), 7))
    z[:, 0], z[:, 1], z[:, 2] = has, known, inside
    d = J.eval_dir(root, run, "xcross")
    write_eval(d, code, hit)
    f = os.path.join(d, "episodes.npz")
    old = dict(np.load(f))
    np.savez_compressed(f, **old, band_end=z, band_names=BAND["band_names"])


def test_the_share_of_unseen_collisions_inside_the_strip_pools_the_seeds(tmp_path):
    root = str(tmp_path)
    code, hit = np.zeros(N, int), np.zeros(N, int)
    code[:50], hit[:40] = 1, 2  # 사람 충돌 40, 다른 충돌 10
    k = np.arange(N)
    watched(root, "ia_s1", code, hit, k < 30, (k >= 10) & (k < 30))  # 띠 안에서 못 본 사람 충돌 10 (0 ~ 9)
    code2, hit2 = np.zeros(N, int), np.zeros(N, int)
    code2[:10], hit2[:10] = 1, 2
    watched(root, "ia_s2", code2, hit2, np.ones(N), np.zeros(N))  # 10 가운데 10
    got = W.unseen_inside(root, "ia")
    assert (got["collisions"], got["unseen_inside"], got["share"], got["memory_next"]) == (50, 20, 0.4, False)
    watched(root, "ia_s1", code2, hit2, np.ones(N), np.zeros(N))
    assert W.unseen_inside(root, "ia")["memory_next"]
    watched(root, "ia_s2", code2, hit2, np.ones(N), np.zeros(N), has=0.0)  # 걷는 사람을 모르면 띠도 없음
    assert W.unseen_inside(root, "ia")["share"] == 0.5
    watched(root, "ia_s2", code2, hit2, np.zeros(N), np.zeros(N))
    assert W.unseen_inside(root, "ia")["share"] == 0.5 and not W.unseen_inside(root, "ia")["memory_next"]  # 절반은 절반 넘게가 아님


@pytest.mark.parametrize("aisle, rose, ppo, memory", [(0.7, 0.88, False, False), (0.55, 0.88, True, False), (0.7, 0.5, False, True)])
def test_the_memory_step_is_only_for_a_failed_policy_without_a_ppo_step(tmp_path, monkeypatch, aisle, rose, ppo, memory):
    monkeypatch.setattr(W, "unseen_inside", lambda *a: {"collisions": 9, "unseen_inside": 8, "share": 0.9, "memory_next": True})
    ok = {("im", k, c): v for k in W.SEEDS for c, v in (("aisle", aisle), ("xcross", rose))}
    c = W.judge_r3(*r3_roots(tmp_path, {("im", k): 0.1 for k in W.SEEDS}, ok, cands=("im",)), ("im",), strict=True)["candidates"]["im"]
    assert (c["ppo_next"], c["unseen_inside"]["memory_next"]) == (ppo, memory)


def test_the_short_runs_choose_huber_only_when_it_clearly_arrives_more(tmp_path):
    for name, fails in (("mem", 40), ("H", 40), ("r0vp", 60)):
        code = (np.arange(N) < fails).astype(int)
        watched(str(tmp_path), name, code, 2 * code, code, np.zeros(N))
    for fails, huber in ((39, 0), (10, 0.05), (90, 0)):  # 한 판 차이는 폭 안, 서른 판은 폭 밖, 나쁘면 제곱
        code = (np.arange(N) < fails).astype(int)
        watched(str(tmp_path), "memH", code, 2 * code, code, np.zeros(N))
        res = W.pick_loss(str(tmp_path))
        assert res["huber"] == huber and res["runs"]["memH"]["unseen_inside_share"] == 1.0
    js = str(tmp_path / "p.json")
    assert W.main(["x", "pick", str(tmp_path), js]) == 0 and '"huber": 0' in open(js, encoding="utf-8").read()


def test_time_taken_compares_the_scenes_both_finish(tmp_path):
    new, ctrl = str(tmp_path / "new"), str(tmp_path / "pv21")
    code = np.zeros(N, dtype=int)
    code[:4] = 1  # the candidate fails four scenes that the control finishes: not compared
    write_eval(J.eval_dir(new, "x_s1", "aisle"), code, np.zeros(N, int), length=np.full(N, 33.0))
    write_eval(J.eval_dir(ctrl, "r0vp_s1", "aisle"), np.zeros(N, int), np.zeros(N, int), length=np.full(N, 30.0))
    a, b = (J.load(J.eval_dir(r, n, "aisle")) for r, n in ((new, "x_s1"), (ctrl, "r0vp_s1")))
    t = W.time_taken(a, b)
    assert (t["both"], t["median"], t["ctrl_median"], t["diff_median"], t["share_over_2s"]) == (N - 4, 33.0, 30.0, 3.0, 1.0)


def test_command_line(tmp_path):
    new, ctrl = diag_roots(tmp_path)
    js, md = str(tmp_path / "j.json"), str(tmp_path / "j.md")
    assert W.main(["x", "diag", new, ctrl, js, md]) == 0
    assert "avoided share" in open(md, encoding="utf-8").read()
    assert W.main(["x", "r3", str(tmp_path / "none"), ctrl, js, md]) == 3
    names = ("ruleT", "ruleN")
    new, ctrl = r3_roots(tmp_path / "r", {}, cands=names)
    assert W.main(["x", "r3", new, ctrl, js, md, *names]) == 0
    text = open(md, encoding="utf-8").read()
    assert "## ruleT: FAIL" in text and "Time taken" in text
