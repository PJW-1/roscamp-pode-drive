"""D단계 판정 (d_stage_judge.py) 시험: 가짜 평가 폴더로. 실행: python -m pytest learning/store_arena -q"""

import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import d_stage_judge as J  # noqa: E402

KEYS = ("success", "collision", "oob", "timeout")
KINDS = ("wall_shelf", "box", "mover", "robot")
N = 2000


def write_eval(d, codes, hits, flips=None, length=None, scene=None, env=None):
    os.makedirs(d, exist_ok=True)
    n = len(codes)
    env = np.arange(n) if env is None else env
    np.savez_compressed(
        os.path.join(d, "episodes.npz"),
        env=env, code=np.asarray(codes), keys=np.array(KEYS), hit_kind=np.asarray(hits),
        hit_kinds=np.array(KINDS),
        flips=np.zeros(n) if flips is None else flips,
        length_s=np.full(n, 30.0) if length is None else length,
        env_scene_hash=np.array([f"h{i}" for i in range(n)]) if scene is None else scene,
    )


def outcomes(rng, p_person=0.0, p_success=0.6, p_timeout=0.05):
    """에피소드별 (결과, 충돌 원인): 사람 충돌, 성공, 시간 초과, 나머지는 벽 충돌."""
    u = rng.random(N)
    code = np.full(N, 1)
    hit = np.zeros(N, dtype=int)
    hit[u < p_person] = 2
    code[(u >= p_person) & (u < p_person + p_success)] = 0
    code[(u >= p_person + p_success) & (u < p_person + p_success + p_timeout)] = 3
    return code, hit


def make_root(tmp_path, person=None, success=None, flips=None, unpaired=()):
    """person[(보상, V, seed)] = x_cross 사람 충돌 확률. 나머지 칸은 같은 분포."""
    person = person or {}
    success = success or {}
    flips = flips or {}
    root = str(tmp_path)
    for r in J.REWARDS:
        for v in (False, True):
            for k in J.SEEDS:
                run = J.run_name(r, v, k)
                for c in J.CELLS:
                    # 판마다 다른 난수 (같은 분포): 실제 판처럼 SE 와 S 가 0 이 아니다
                    idx = 2 * J.REWARDS.index(r) + int(v)
                    rng = np.random.default_rng(1000 * k + 10 * J.CELLS.index(c) + idx)
                    pp = person.get((r, v, k), 0.7) if c == "xcross" else 0.0
                    ps = success.get((r, v, k, c), 0.25 if c == "xcross" else 0.6)
                    code, hit = outcomes(rng, pp, ps)
                    fl = rng.poisson(flips.get((r, v, k, c), 10.0), N).astype(float)
                    scene = None
                    if (r, v, k) in unpaired:
                        scene = np.array([f"x{i}" for i in range(N)])
                    write_eval(J.eval_dir(root, run, c), code, hit, flips=fl, scene=scene)
    return root


def test_all_equal_runs_fail_condition_1_and_keep_r0(tmp_path):
    res = J.judge(make_root(tmp_path))
    assert res["complete"] and not res["reward"]["pass"] and res["chosen_reward"] == "R0"
    rows = res["reward"]["rows"]
    assert len(rows) == 2 * len(J.CONDITIONS)
    assert all(r["paired"] for r in rows)
    one = [r for r in rows if r["cond"] == 1]
    assert all(abs(r["delta"]) < 0.05 and not r["met"] for r in one)


def test_r2_passes_when_person_collisions_drop_on_both_seeds(tmp_path):
    person = {("r2", False, 1): 0.4, ("r2", False, 2): 0.4}
    res = J.judge(make_root(tmp_path, person=person))
    assert res["reward"]["pass"] and res["chosen_reward"] == "R2"
    assert res["vision"]["compare"] == "R2+V vs R2"
    assert any("rand" in n for n in res["notes"])


def test_one_seed_only_is_not_a_pass_and_allows_seed_3(tmp_path):
    person = {("r2", False, 1): 0.4}
    res = J.judge(make_root(tmp_path, person=person))
    assert not res["reward"]["pass"] and res["reward"]["seed3_allowed"]
    assert res["reward"]["cond1_by_seed"] == {1: True, 2: False}


def test_a_worse_success_rate_blocks_the_pass(tmp_path):
    person = {("r2", False, 1): 0.4, ("r2", False, 2): 0.4}
    success = {("r2", False, 2, "demo1"): 0.45}
    res = J.judge(make_root(tmp_path, person=person, success=success))
    assert not res["reward"]["pass"]
    bad = [r for r in res["reward"]["rows"] if not r["met"]]
    assert {(r["cond"], r["cell"], r["seed"]) for r in bad} == {(2, "demo1", 2)}


def test_more_w_flips_block_the_pass(tmp_path):
    person = {("r2", False, 1): 0.4, ("r2", False, 2): 0.4}
    flips = {("r2", False, 1, "aisle"): 12.0}
    res = J.judge(make_root(tmp_path, person=person, flips=flips))
    bad = [r for r in res["reward"]["rows"] if not r["met"]]
    assert [(r["cond"], r["cell"], r["seed"]) for r in bad] == [(4, "aisle", 1)]


def test_threshold_is_the_larger_of_two_se_and_the_seed_spread(tmp_path):
    # 대조 두 판의 사람 충돌이 0.7 과 0.5: S = 0.2 가 2 SE 보다 큼
    person = {("r0", False, 2): 0.5, ("r2", False, 1): 0.6, ("r2", False, 2): 0.4}
    res = J.judge(make_root(tmp_path, person=person))
    one = {r["seed"]: r for r in res["reward"]["rows"] if r["cond"] == 1}
    assert one[1]["S"] == pytest.approx(0.2, abs=0.03)
    assert one[1]["T"] == one[1]["S"] > 2 * one[1]["se"]
    assert not one[1]["met"]  # Δ 약 -0.1 은 S 안


def test_vision_uses_the_chosen_reward_and_its_own_spread(tmp_path):
    person = {("r0", True, 1): 0.4, ("r0", True, 2): 0.4}  # R0 에서만 V 가 도움
    res = J.judge(make_root(tmp_path, person=person))
    assert res["chosen_reward"] == "R0" and res["vision"]["compare"] == "R0+V vs R0"
    assert res["vision"]["pass"]
    assert not res["vision_reference_other_reward"]["pass"]


def test_different_scenes_fall_back_to_independent_se(tmp_path):
    root = make_root(tmp_path, unpaired=(("r2", False, 1),))
    res = J.judge(root)
    rows = [r for r in res["reward"]["rows"] if r["seed"] == 1]
    assert not any(r["paired"] for r in rows)
    a = J.load(J.eval_dir(root, "r2_s1", "xcross"))
    b = J.load(J.eval_dir(root, "r0_s1", "xcross"))
    _, se_ind = J.compare(a, b, "person_collision", False)
    assert rows[0]["se"] == pytest.approx(se_ind)


def test_paired_se_is_the_se_of_episode_differences():
    a = {"person_collision": np.array([1.0, 0.0, 1.0, 1.0]), "env": np.arange(4)}
    b = {"person_collision": np.array([1.0, 1.0, 0.0, 0.0]), "env": np.arange(4)}
    d, se = J.compare(a, b, "person_collision", True)
    diff = a["person_collision"] - b["person_collision"]
    assert d == pytest.approx(0.25) and se == pytest.approx(np.std(diff, ddof=1) / 2)


def test_identical_values_with_zero_threshold_meet_nothing():
    """계획의 엄격한 부등호 그대로: Δ = 0, T = 0 이면 어느 조건도 못 채운다 (사용자 확인 사항)."""
    assert not J.met(0.0, 0.0, "lt_pos") and not J.met(0.0, 0.0, "gt_neg")
    assert not J.met(0.0, 0.0, "lt_neg")
    assert not J.met(1e-9, 0.0, "lt_pos") and not J.met(-1e-9, 0.0, "gt_neg")
    assert J.met(0.01, 0.02, "lt_pos") and not J.met(0.02, 0.02, "lt_pos")


def test_missing_evaluations_give_no_verdict(tmp_path):
    root = make_root(tmp_path)
    os.remove(os.path.join(J.eval_dir(root, "r2v_s2", "aisle"), "episodes.npz"))
    res = J.judge(root)
    assert not res["complete"] and len(res["missing"]) == 1
    assert "판정하지 않았다" in J.to_md(res)


def test_first50_reads_value_loss_and_success(tmp_path):
    d = tmp_path / "t_r0_s1"
    d.mkdir()
    (d / "stdout.log").write_text(
        "".join(f"Learning iteration {i}\n   Mean value loss: {i * 0.5}\n" for i in range(60)),
        encoding="utf-8")
    rows = "wall_s,iteration,success_rate\n" + "".join(f"1,{i},{i / 100}\n" for i in range(60))
    (d / "metrics.csv").write_text(rows, encoding="utf-8")
    out = J.first50(str(d))
    assert len(out["value_loss"]) == 50 and out["value_loss"][3] == 1.5
    assert len(out["success_rate"]) == 50 and out["success_rate"][49] == 0.49


def test_cli_writes_json_and_md(tmp_path):
    root = make_root(tmp_path)
    out_j, out_m = tmp_path / "j.json", tmp_path / "j.md"
    assert J.main(["x", "judge", root, str(out_j), str(out_m)]) == 0
    res = json.loads(out_j.read_text(encoding="utf-8"))
    assert res["chosen_reward"] == "R0" and "first50" in res
    assert "## 보상" in out_m.read_text(encoding="utf-8")
