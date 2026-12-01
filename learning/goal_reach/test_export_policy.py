"""export_policy.py 의 policy_spec 내용 테스트. 실행: python -m pytest learning/goal_reach"""

import dataclasses
import hashlib
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
pytest.importorskip("onnxruntime")
import export_policy as ep  # noqa: E402
import task_spec as ts  # noqa: E402

GOAL = {"rule": "path_end"}


def test_default_spec_is_format_2():
    out = ep.make_spec({}, GOAL)
    assert out["format"] == 2 and "obs_blocks" not in out and out["obs_dim"] == 41


def test_blocks_give_format_3_with_their_entries():
    spec = dataclasses.replace(
        ts.SPEC, prev_action_obs=1, lidar_frames=3, speed_cap_obs=1, speed_cap_range=(0.08, 0.16)
    )
    out = ep.make_spec({}, GOAL, spec)
    assert out["format"] == 3
    assert out["obs_blocks"] == ["prev_action", "lidar_history", "speed_cap"]
    assert out["prev_action"] == {"v_scale": 0.12, "w_scale": 1.0}
    assert out["lidar_history"] == {"frames": 3, "stride_steps": 4}
    assert out["speed_cap"] == {"min": 0.08, "max": 0.16, "obs_scale": 0.12}
    assert len(out["obs_layout"]) == out["obs_dim"] == 41 + 2 + 72 + 1


def test_a_cap_other_than_the_top_speed_without_its_block_is_refused():
    spec = dataclasses.replace(ts.SPEC, speed_cap_range=(0.08, 0.08))
    with pytest.raises(ValueError):
        ep.make_spec({}, GOAL, spec)


def _write(folder, name, data):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / name).write_text(json.dumps(data), encoding="utf-8")


def test_provenance_comes_from_run_config_with_its_sha256(tmp_path):
    cfg = {
        "format": 1,
        "max_iterations": 300,
        "seed": 5,
        "init": "D:/runs/a/model_1745.pt",
        "resume": "",
        "map": {"layout": "v7", "yaml": "x.yaml", "yaml_sha256": "ab"},
    }
    _write(tmp_path / "t", "run_config.json", cfg)
    _write(tmp_path / "t", "run.json", {"max_iterations": 1, "seed": 1})
    raw = (tmp_path / "t" / "run_config.json").read_bytes()
    out = ep.run_provenance(str(tmp_path / "t" / "model_2044.pt"), 2044)
    assert out == {
        "parent_checkpoint": "D:/runs/a/model_1745.pt",
        "iterations_this_run": 300,
        "iterations_total": 2044,
        "seed": 5,
        "map_layout": "v7",
        "run_config_sha256": hashlib.sha256(raw).hexdigest(),
    }


def test_provenance_follows_resume_chunks_back_to_the_first_init(tmp_path):
    c1, c2 = tmp_path / "c1", tmp_path / "c2"
    _write(c1, "run.json", {"max_iterations": 250, "seed": 3, "init": r"D:\r\init.pt", "resume": ""})
    _write(c2, "run.json", {"max_iterations": 250, "seed": 3, "init": "", "resume": str(c1 / "m.pt")})
    out = ep.run_provenance(str(c2 / "model_1496.pt"), 1496)
    assert out["parent_checkpoint"] == "D:/r/init.pt"
    assert out["iterations_this_run"] == 500 and out["seed"] == 3
    assert out["map_layout"] == "" and out["run_config_sha256"] == ""


def test_provenance_from_scratch_has_no_parent(tmp_path):
    _write(tmp_path, "run.json", {"max_iterations": 500, "seed": 42, "resume": ""})
    out = ep.run_provenance(str(tmp_path / "model_499.pt"), 499)
    assert out["parent_checkpoint"] == "" and out["iterations_this_run"] == 500


def test_provenance_stops_at_a_resume_whose_folder_has_no_record(tmp_path):
    _write(tmp_path / "c2", "run.json", {"max_iterations": 300, "seed": 1, "resume": "/gone/c1/m.pt"})
    out = ep.run_provenance(str(tmp_path / "c2" / "model_598.pt"), 598)
    assert out["parent_checkpoint"] == "/gone/c1/m.pt" and out["iterations_this_run"] == 300


def test_provenance_without_a_run_file_is_empty(tmp_path):
    out = ep.run_provenance(str(tmp_path / "model_1.pt"), 1)
    assert out == {
        "parent_checkpoint": "",
        "iterations_this_run": None,
        "iterations_total": 1,
        "seed": None,
        "map_layout": "",
        "run_config_sha256": "",
    }


def test_a_checkpoint_before_the_last_save_counts_only_its_own_iterations(tmp_path):
    _write(tmp_path, "run.json", {"max_iterations": 300, "seed": 1, "resume": ""})
    for n in (0, 150, 299):
        (tmp_path / f"model_{n}.pt").write_bytes(b"")
    assert ep.run_provenance(str(tmp_path / "model_150.pt"), 150)["iterations_this_run"] == 151
    assert ep.run_provenance(str(tmp_path / "model_299.pt"), 299)["iterations_this_run"] == 300


def test_a_chunk_without_max_iterations_still_gives_the_first_init(tmp_path):
    c1, c2 = tmp_path / "c1", tmp_path / "c2"
    _write(c1, "run.json", {"seed": 3, "init": "D:/r/init.pt", "resume": ""})
    _write(c2, "run.json", {"max_iterations": 250, "seed": 3, "resume": str(c1 / "m.pt")})
    out = ep.run_provenance(str(c2 / "model_1496.pt"), 1496)
    assert out["parent_checkpoint"] == "D:/r/init.pt" and out["iterations_this_run"] is None


def test_a_resume_from_a_mid_chunk_checkpoint_counts_only_up_to_it(tmp_path):
    c1, c2 = tmp_path / "c1", tmp_path / "c2"
    _write(c1, "run.json", {"max_iterations": 300, "seed": 1, "init": "", "resume": ""})
    for n in (150, 299):
        (c1 / f"model_{n}.pt").write_bytes(b"")
    _write(c2, "run.json", {"max_iterations": 100, "seed": 1, "resume": str(c1 / "model_150.pt")})
    out = ep.run_provenance(str(c2 / "model_249.pt"), 249)
    assert out["iterations_this_run"] == 151 + 100 and out["parent_checkpoint"] == ""


# ---- 비전 블록 V: policy_spec 항목과 obs_cases 의 "vision" 키 (C++ parity 가 읽음) ----
def vision_spec():
    return ts.make_spec(dict(prev_action_obs=1, lidar_frames=3, speed_cap_obs=1,
                             speed_cap_range=(0.08, 0.16), vision_obs=1))


def test_vision_block_has_its_spec_entry():
    out = ep.make_spec({}, GOAL, vision_spec())
    assert out["format"] == 3
    assert out["obs_blocks"] == ["prev_action", "lidar_history", "speed_cap", "vision"]
    assert out["vision"] == {
        "dim": 8,
        "names": list(ts.VISION_NAMES),
        "kinds": ["person", "cart", "amr_pode"],
        "dist_scale_m": 2.0,
        "max_age_s": 0.5,
    }
    assert out["obs_layout"][-8:] == list(ts.VISION_NAMES)
    assert len(out["obs_layout"]) == out["obs_dim"] == 116 + 8


def test_obs_cases_carry_the_vision_input_and_its_expected_entries():
    import numpy as np
    import torch

    spec = vision_spec()
    cases = ep.obs_cases(np.random.default_rng(7), spec)
    keys = {"has_target", "kind", "distance_m", "bearing_rad", "age_s"}
    seen = set()
    for c in cases:
        v = c["vision"]
        assert set(v) == keys
        kind = ts.VISION_KINDS.index(v["kind"]) if v["kind"] is not None else 0
        want = ts.vision_block(
            torch.tensor([v["has_target"]]), torch.tensor([kind]),
            torch.tensor([v["distance_m"]], dtype=torch.float64),
            torch.tensor([v["bearing_rad"]], dtype=torch.float64),
            torch.tensor([v["age_s"]], dtype=torch.float64),
        )[0]
        assert c["obs"][-8:] == pytest.approx(want.tolist(), abs=1e-6)
        assert len(c["obs"]) == ts.obs_dim(spec)
        if not v["has_target"]:
            seen.add("none")
        elif v["age_s"] > ts.VISION_MAX_AGE_S:
            seen.add("expired")
        else:
            seen.add("target")
            assert c["obs"][-8] == 1.0
    assert seen == {"target", "none", "expired"}


def test_obs_cases_without_vision_have_no_vision_key():
    import numpy as np

    spec = ts.make_spec(dict(prev_action_obs=1, lidar_frames=3))
    assert all("vision" not in c for c in ep.obs_cases(np.random.default_rng(7), spec))


def test_inference_obs_fills_the_vision_columns():
    import numpy as np

    spec = vision_spec()
    obs = ep.inference_obs(np.random.default_rng(7), 32, spec)
    assert obs.shape == (32, ts.obs_dim(spec))
    v = obs[:-4, -8:]
    assert set(np.unique(v[:, 0])) <= {0.0, 1.0} and (v[:, 0] == 1.0).any() and (v[:, 0] == 0.0).any()