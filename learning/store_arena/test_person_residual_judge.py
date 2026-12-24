"""docs/rl_person_residual_2026-12-24/judge.py 의 판정 시험."""

import importlib.util
import json
import os

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("residual_judge", os.path.join(HERE, "../../docs/rl_person_residual_2026-12-24/judge.py"))
R = importlib.util.module_from_spec(spec)
spec.loader.exec_module(R)
N = 2048


def run(person, wall=0.0, timeout=0.0):
    """앞에서부터 그 비율만큼 부딪힌 판."""
    k = np.arange(N) / N
    out = {"person": k < person, "wall": (k >= person) & (k < person + wall), "timeout": k >= 1 - timeout}
    out = {a: b.astype(float) for a, b in out.items()}
    return out | {"success": 1.0 - out["person"] - out["wall"] - out["timeout"], "scene": np.arange(N)}


def data(along=0.10, cross=0.05, wall=0.01, late=0.01, bad_seed=None):
    d = {}
    for s in (11, 12):
        for r in R.ROBOTS:
            good = s != bad_seed
            d[f"{r}_along", "table", s], d[f"{r}_xcross", "table", s] = run(0.24), run(0.05, 0.01, 0.01)
            d[f"{r}_along", "res", s] = run(along if good else 0.24)
            d[f"{r}_xcross", "res", s] = run(cross, wall, late)
    return d


def ok(d, robot="carry"):
    return all(row[-1] for row in R.verdict(d, robot))


def test_fewer_hits_ahead_and_no_loss_elsewhere_passes():
    assert ok(data()) and ok(data(), "clean") and len(R.verdict(data(), "carry")) == 8


@pytest.mark.parametrize("change", [{"along": 0.24}, {"along": 0.239}, {"cross": 0.07}, {"wall": 0.03}, {"late": 0.03}, {"bad_seed": 12}])
def test_any_missed_condition_in_either_seed_fails(change):
    assert not ok(data(**change))


def test_a_loss_within_half_a_point_is_allowed():
    assert ok(data(cross=0.054, wall=0.013, late=0.013))


def test_the_untrained_correction_must_add_nothing_and_end_like_the_rule():
    d = data() | {(c, "zero", 11): run(0.24) if "along" in c else run(0.05, 0.01, 0.01) for c in R.CELLS}
    used = {c: {"steps": 9.0, "abs_v": 0.0, "abs_w": 0.0} for c in R.CELLS}
    assert all(row[-1] and row[2] == 1.0 for row in R.zero_rows(d, used))
    assert [row[-1] for row in R.zero_rows(d, used | {"carry_along": {"steps": 9.0, "abs_v": 0.1, "abs_w": 0.0}})] == [False, True, True, True]
    assert not R.zero_rows(d, used | {"carry_along": {"steps": 0.0, "abs_v": 0.0, "abs_w": 0.0}})[0][-1]
    d["clean_along", "zero", 11] = run(0.20)
    assert [row[-1] for row in R.zero_rows(d, used)] == [True, False, True, True]


def test_a_few_runs_that_end_differently_both_ways_are_still_the_same():
    """반올림 차이로 몇 % 판이 다르게 끝나는 것은 받는다 (어느 한쪽으로 쏠리지 않을 때)."""
    d = data() | {(c, "zero", 11): run(0.24) if "along" in c else run(0.05, 0.01, 0.01) for c in R.CELLS}
    p = d["carry_along", "zero", 11]
    p["person"][:40], p["success"][:40] = 0.0, 1.0
    p["person"][-40:], p["success"][-40:] = 1.0, 0.0
    used = {c: {"steps": 9.0, "abs_v": 0.0, "abs_w": 0.0} for c in R.CELLS}
    assert R.zero_rows(d, used)[0][-1] and R.zero_rows(d, used)[0][2] < 0.97
    # 결과가 같은 판의 비율은 적기만 한다(사용자 결정 12-24 22:16): 많이 뒤바뀌어도 비율의 차이가 한도 안이면 막지 않는다
    for k in ("person", "wall", "success", "timeout"):
        p[k] = p[k][::-1].copy()
    row = R.zero_rows(d, used)[0]
    assert row[2] < 0.9 and row[-1]


def test_the_settings_of_a_run_are_checked(tmp_path):
    root = str(tmp_path)
    ev = {"num_envs": N, "episodes": N, "policy": "net", "person_residual": {"step": [0.06, 0.5]}, "person_table": None,
          "person_path_stop": None, "checkpoint": root + "\\res_s1\\model_499.pt", "spec_overrides": R.OBS | {"fusion_obs": 1},
          "arena_overrides": R.SCENE | {"mover_along_prob": 1.0, "person_residual": 1}}
    assert R.wrong(root, "carry_along_res_s11", ev) == ""
    for name in ("carry_along_res_s12", "carry_along_zero_s11", "clean_along_res_s11", "carry_xcross_res_s11"):
        assert R.wrong(root, name, ev)
    for change in ({"person_residual": None}, {"checkpoint": root + "/res_s1/model_450.pt"}, {"checkpoint": "D:/other/res_s1/model_499.pt"},
                   {"spec_overrides": R.OBS | {"fusion_obs": 1, "speed_cap_range": [0.08, 0.16]}}, {"arena_overrides": ev["arena_overrides"] | {"mover_kinds": "cart"}}):
        assert R.wrong(root, "carry_along_res_s11", ev | change)
    assert R.wrong(root, "clean_xcross_zero_s11", ev | {"checkpoint": root + "/chk/model_0.pt", "arena_overrides": R.SCENE | {"ego_cleaner": 1, "person_residual": 1}}) == ""


@pytest.mark.parametrize("change", [{}, {"seed": 2}, {"num_envs": 2048}, {"max_iterations": 300}, {"init": "x.pt"}, {"mover_along_prob": 0.0}, {"w_collision": -10.0}, {"w_progress": 0.0}])
def test_the_training_behind_a_run_is_checked(tmp_path, change):
    d = tmp_path / "res_s1"
    d.mkdir()
    (d / ".done").write_text("src=abc")
    top = {k: v for k, v in change.items() if k in R.TRAIN or k == "seed"}
    over = R.MIX | {k: v for k, v in change.items() if k not in top}
    (d / "run.json").write_text(json.dumps(R.TRAIN | {"seed": 1, "arena_overrides": over, "spec_overrides": {}} | top))
    src, no = R.wrong_train(str(tmp_path), 1)
    assert src == "src=abc" and bool(no) == bool(change)
