"""비전 관측 블록 V (8칸) 조립과 거울 시험. Python 과 C++ 이 함께 쓰는 사례 파일을 읽는다.
실행: python -m pytest learning/goal_reach -q"""

import json
import math
import os
import sys

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import symmetry as sym  # noqa: E402
import task_spec as ts  # noqa: E402

CASES = os.path.join(
    HERE, "..", "..", "pode", "pode_rl_controller", "test", "fixtures", "vision", "vision_cases.json"
)
if not os.path.exists(CASES):  # 플러그인 V 가 없는 트리 (integ/real-1218 위): 같은 파일의 사본
    CASES = os.path.join(HERE, "fixtures", "vision_cases.json")


def load_cases():
    with open(CASES, encoding="utf-8") as f:
        return json.load(f)


def held(case):
    """사례 하나의 붙잡은 목표를 vision_block 입력 (텐서 하나씩) 으로."""
    kind = ts.VISION_KINDS.index(case["kind"]) if case["kind"] is not None else 0
    return (
        torch.tensor([bool(case["has_target"])]),
        torch.tensor([kind]),
        torch.tensor([case["distance_m"]], dtype=torch.float64),
        torch.tensor([case["bearing_rad"]], dtype=torch.float64),
        torch.tensor([case["age_s"]], dtype=torch.float64),
    )


def vision_spec():
    return ts.make_spec(dict(prev_action_obs=1, lidar_frames=3, speed_cap_obs=1, vision_obs=1))


def test_the_shared_file_matches_the_block_names_and_scales():
    data = load_cases()
    assert data["block"] == "vision" and data["dim"] == ts.VISION_DIM == 8
    assert data["names"] == list(ts.VISION_NAMES)
    assert data["dist_scale_m"] == ts.VISION_DIST_SCALE_M
    assert data["max_age_s"] == ts.VISION_MAX_AGE_S
    assert len(data["cases"]) == 6


@pytest.mark.parametrize("case", load_cases()["cases"], ids=lambda c: c["name"])
def test_block_gives_the_shared_cases(case):
    tol = load_cases()["tolerance"]
    got = ts.vision_block(*held(case))[0]
    assert got.tolist() == pytest.approx(case["expected"], abs=tol)


@pytest.mark.parametrize("case", load_cases()["cases"], ids=lambda c: c["name"])
def test_mirrored_observation_gives_the_mirrored_cases(case):
    """V 를 끝에 둔 관측 전체를 symmetry.mirror_obs 로 뒤집으면 V 칸이 expected_mirrored 다."""
    tol = load_cases()["tolerance"]
    spec = vision_spec()
    v = ts.vision_block(*held(case)).float()
    obs = ts.build_observation(
        torch.rand(1, spec.lidar_rays) * 3, torch.rand(1), torch.rand(1), torch.rand(1, 2), spec,
        vision=v,
    )
    assert obs[0, -8:].tolist() == pytest.approx(case["expected"], abs=tol)
    mir = sym.mirror_obs(obs, spec)
    assert mir[0, -8:].tolist() == pytest.approx(case["expected_mirrored"], abs=tol)


def test_layout_puts_vision_after_intent_and_names_it():
    spec = ts.make_spec(dict(prev_action_obs=1, speed_cap_obs=1, intent_robots=2, vision_obs=1))
    assert ts.obs_blocks(spec) == ["prev_action", "speed_cap", "intent", "vision"]
    names = ts.obs_names(spec)
    assert names[-8:] == list(ts.VISION_NAMES)
    assert ts.obs_dim(spec) == ts.obs_dim(ts.make_spec(dict(
        prev_action_obs=1, speed_cap_obs=1, intent_robots=2))) + 8 == len(names)


def test_without_input_the_block_is_zero_and_without_the_field_it_is_absent():
    spec = vision_spec()
    obs = ts.build_observation(
        torch.rand(2, spec.lidar_rays), torch.rand(2), torch.rand(2), torch.rand(2, 2), spec
    )
    assert torch.equal(obs[:, -8:], torch.zeros(2, 8))
    base = ts.make_spec(dict(prev_action_obs=1, lidar_frames=3, speed_cap_obs=1))
    assert "vision" not in ts.obs_blocks(base) and ts.obs_dim(spec) == ts.obs_dim(base) + 8


def test_only_vision_sin_flips_in_the_mirror():
    spec = vision_spec()
    perm, sign = sym.mirror_table(spec)
    names = ts.obs_names(spec)
    for i in range(len(names) - 8, len(names)):
        assert names[perm[i]] == names[i]
        assert (sign[i] == -1.0) == (names[i] == "vision_sin")


def test_block_rules_on_a_batch():
    """나이 0.5 s 는 유효, 그보다 크면 0, 목표 없음은 0, 거리는 [0, 1] 로 자름."""
    has = torch.tensor([True, True, True, False])
    kind = torch.tensor([2, 0, 1, 1])
    dist = torch.tensor([3.0, 0.5, -0.1, 0.4])
    bearing = torch.tensor([math.pi / 2, 0.0, 0.0, 0.3])
    age = torch.tensor([0.5, 0.50001, 0.0, 0.0])
    out = ts.vision_block(has, kind, dist, bearing, age)
    assert out[0].tolist() == pytest.approx([1, 0, 0, 1, 1.0, 1.0, 0.0, 1.0], abs=1e-6)
    assert torch.equal(out[1], torch.zeros(8)) and torch.equal(out[3], torch.zeros(8))
    assert out[2, 4] == 0.0
