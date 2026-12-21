"""xcross_diag 테스트(시뮬 없이): 사람 레이 거리, 섹터 최솟값 판정, critic 값, R 추정, 창."""

import math
import os
import sys

import numpy as np
import pytest
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import xcross_diag as X  # noqa: E402


def test_person_ray_ranges_hits_the_ray_pointing_at_the_person():
    origin = torch.zeros(1, 2)
    rp = X.person_ray_ranges(origin, torch.zeros(1), torch.tensor([[1.0, 0.0]]), 0.04, 360)
    assert rp[0, 180].item() == pytest.approx(0.96, abs=1e-5)  # 레이 180 = 정면
    assert math.isinf(rp[0, 0].item())  # 뒤
    # yaw 90 도: 정면 사람은 레이 90 (base -90 deg) 에
    rp = X.person_ray_ranges(origin, torch.tensor([math.pi / 2]), torch.tensor([[1.0, 0.0]]), 0.04, 360)
    assert rp[0, 90].item() == pytest.approx(0.96, abs=1e-5)


def test_sector_min_from_person_only_when_nothing_nearer_in_that_sector():
    n_rays, sectors = 360, 36
    rp = torch.full((2, n_rays), math.inf)
    rp[:, 180] = 0.96
    ranges = torch.full((2, n_rays), math.inf)
    ranges[:, 180] = 0.96  # 둘 다 사람이 보임
    ranges[1, 185] = 0.50  # env 1: 같은 섹터 (180..189) 에 더 가까운 벽
    got = X.person_is_sector_min(ranges, rp, sectors, 2.0)
    assert got.tolist() == [True, False]
    # 사람이 벽에 가려 레이가 사람보다 짧으면 맞힘이 아님
    hidden = torch.full((1, n_rays), math.inf)
    hidden[0, 180] = 0.6
    assert not X.person_is_sector_min(hidden, rp[:1], sectors, 2.0).item()
    # 관측 최대 거리 너머는 안 잡힘
    far = rp[:1].clone()
    far[0, 180] = 2.5
    r = torch.full((1, n_rays), math.inf)
    r[0, 180] = 2.5
    assert not X.person_is_sector_min(r, far, sectors, 2.0).item()


def test_critic_value_matches_a_plain_mlp():
    torch.manual_seed(0)
    lin = [torch.nn.Linear(4, 8), torch.nn.Linear(8, 8), torch.nn.Linear(8, 1)]
    sd = {"obs_normalizer._mean": torch.randn(1, 4), "obs_normalizer._std": torch.rand(1, 4) + 0.5}
    for k, layer in zip((0, 2, 4), lin, strict=True):
        sd[f"mlp.{k}.weight"], sd[f"mlp.{k}.bias"] = layer.weight.data, layer.bias.data
    x = torch.randn(5, 4)
    h = (x - sd["obs_normalizer._mean"]) / (sd["obs_normalizer._std"] + 1e-2)
    want = lin[2](torch.nn.functional.elu(lin[1](torch.nn.functional.elu(lin[0](h)))))[:, 0]
    assert torch.allclose(X.critic_value(sd, x), want, atol=1e-6)


def test_r_hat_reproduces_the_plan_estimate():
    # 계획 1-3절: V 약 92 이면 R 약 6 (|C| 10, 시간 0.05, gamma 0.99)
    assert X.r_hat(92.0, 10.0, 0.05, 0.99) == pytest.approx(102 / (92 * (1 - 0.99**20) + 1), rel=1e-9)
    assert 5.5 < X.r_hat(92.0, 10.0, 0.05, 0.99) < 6.5


def test_before_encounter_index_and_last_window():
    gap = np.array([[0.5, 0.5, 0.1], [0.3, 0.5, 0.1], [0.1, 0.4, 0.1], [0.0, 0.4, 0.1]])
    length = np.array([4, 4, 3])
    assert X.before_encounter_index(gap, length).tolist() == [1, -1, -1]
    arr = np.arange(12).reshape(4, 3).astype(float)
    w = X.last_window(arr, length, 3)
    assert w[0].tolist() == [3.0, 6.0, 9.0]
    assert w[2].tolist() == [2.0, 5.0, 8.0]
    w5 = X.last_window(arr, length, 5)
    assert np.isnan(w5[0, 0]) and w5[0, 1:].tolist() == [0.0, 3.0, 6.0, 9.0]
