"""넓힌 체크포인트가 옛 출력을 그대로 내는지. 실행: python -m pytest learning/store_arena"""

import dataclasses
import os
import subprocess
import sys

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))
import mover_spec as ms  # noqa: E402
import task_spec as ts  # noqa: E402
import widen_checkpoint as wc  # noqa: E402

PPO_K = "D:/isaac/runs/store_arena/ppo_k/c2/model_998.pt"
EPS = 1e-2  # rsl_rl EmpiricalNormalization 기본값


def forward(sd: dict, x: torch.Tensor) -> torch.Tensor:
    """관측 정규화가 있는 rsl_rl MLPModel: 정규화, Linear-ELU-Linear-ELU-Linear."""
    sd = {k: v.to(x.dtype) if v.is_floating_point() else v for k, v in sd.items()}
    x = (x - sd["obs_normalizer._mean"]) / (sd["obs_normalizer._std"] + EPS)
    x = torch.nn.functional.elu(x @ sd["mlp.0.weight"].T + sd["mlp.0.bias"])
    x = torch.nn.functional.elu(x @ sd["mlp.2.weight"].T + sd["mlp.2.bias"])
    return x @ sd["mlp.4.weight"].T + sd["mlp.4.bias"]


def fake_checkpoint(dim=41, seed=0) -> dict:
    g = torch.Generator().manual_seed(seed)

    def model(out):
        var = 0.01 + torch.rand(1, dim, generator=g)
        return {
            "obs_normalizer._mean": torch.randn(1, dim, generator=g),
            "obs_normalizer._var": var,
            "obs_normalizer._std": var.sqrt(),
            "obs_normalizer.count": torch.tensor(10**8),
            "mlp.0.weight": torch.randn(128, dim, generator=g) * 0.3,
            "mlp.0.bias": torch.randn(128, generator=g) * 0.1,
            "mlp.2.weight": torch.randn(128, 128, generator=g) * 0.1,
            "mlp.2.bias": torch.randn(128, generator=g) * 0.1,
            "mlp.4.weight": torch.randn(out, 128, generator=g) * 0.1,
            "mlp.4.bias": torch.randn(out, generator=g) * 0.1,
        }

    actor = model(2)
    actor["distribution.std_param"] = torch.tensor([0.1, 0.15])
    return {
        "actor_state_dict": actor,
        "critic_state_dict": model(1),
        "iter": 998,
        "optimizer_state_dict": {"state": {}},
        "infos": None,
    }


SPECS = {
    "control": {},
    "a_prev_action": {"prev_action_obs": 1},
    "b_lidar_history": {"lidar_frames": 3},
    "c_privileged": {"critic_privileged": 1},
    "d_speed_cap": {"speed_cap_obs": 1, "speed_cap_range": (0.08, 0.16)},
    "all": {
        "prev_action_obs": 1,
        "lidar_frames": 3,
        "critic_privileged": 1,
        "speed_cap_obs": 1,
        "speed_cap_range": (0.08, 0.16),
    },
}


def check_same_outputs(ck: dict, over: dict):
    spec = dataclasses.replace(ts.SPEC, **over)
    n_obj = wc.N_MOVERS + 2
    new = wc.widen_checkpoint(ck, spec, n_obj)
    a_dim = ts.obs_dim(spec)
    c_dim = a_dim + (ts.PRIV_PER_OBJECT * n_obj if spec.critic_privileged else 0)
    assert new["actor_state_dict"]["mlp.0.weight"].shape[1] == a_dim
    assert new["critic_state_dict"]["mlp.0.weight"].shape[1] == c_dim
    assert "optimizer_state_dict" not in new
    g = torch.Generator().manual_seed(1)
    x = torch.rand(4096, c_dim, generator=g, dtype=torch.float64) * 4 - 2  # 새 항목 포함
    # float64 에서는 정확히 같음 (0 가중치는 정확한 0 을 더함)
    # float32 는 넓은 행렬곱의 합산 순서가 달라 끝자리가 다를 수 있음
    old_a = forward(ck["actor_state_dict"], x[:, :41])
    old_c = forward(ck["critic_state_dict"], x[:, :41])
    assert torch.equal(forward(new["actor_state_dict"], x[:, :a_dim]), old_a)
    assert torch.equal(forward(new["critic_state_dict"], x), old_c)
    x32 = x.float()
    new_a32 = forward(new["actor_state_dict"], x32[:, :a_dim])
    assert torch.allclose(
        new_a32, forward(ck["actor_state_dict"], x32[:, :41]), rtol=1e-5, atol=1e-5
    )
    for key in ("mlp.2.weight", "mlp.4.weight", "mlp.4.bias"):
        assert torch.equal(new["actor_state_dict"][key], ck["actor_state_dict"][key])
    sd = new["actor_state_dict"]
    assert torch.equal(
        sd["distribution.std_param"], ck["actor_state_dict"]["distribution.std_param"]
    )
    assert torch.isfinite(sd["obs_normalizer._std"]).all() and (sd["obs_normalizer._std"] > 0).all()


@pytest.mark.parametrize("name", list(SPECS))
def test_widened_fake_checkpoint_gives_the_same_outputs(name):
    check_same_outputs(fake_checkpoint(), SPECS[name])


@pytest.mark.skipif(not os.path.exists(PPO_K), reason="ppo_k checkpoint is on this PC's D: only")
@pytest.mark.parametrize("name", list(SPECS))
def test_widened_ppo_k_gives_the_same_outputs(name):
    check_same_outputs(torch.load(PPO_K, map_location="cpu", weights_only=False), SPECS[name])


def test_new_entries_take_the_stats_of_the_entries_they_repeat():
    ck = fake_checkpoint()
    spec = dataclasses.replace(ts.SPEC, prev_action_obs=1, lidar_frames=3)
    sd = wc.widen_checkpoint(ck, spec)["actor_state_dict"]
    old = ck["actor_state_dict"]["obs_normalizer._mean"][0]
    m = sd["obs_normalizer._mean"][0]
    assert torch.equal(m[41:43], old[39:41])  # 직전 v, w 는 v, w 를 따름
    assert torch.equal(m[43:79], old[:36]) and torch.equal(m[79:115], old[:36])


def test_the_privileged_object_count_matches_the_movers():
    assert wc.N_MOVERS == len(ms.MOVERS)


@pytest.mark.parametrize("prio", [0, 1])
@pytest.mark.parametrize("privileged", [0, 1])
def test_adding_intent_to_a_recipe_checkpoint_keeps_the_outputs(prio, privileged):
    recipe = {"prev_action_obs": 1, "lidar_frames": 3, "critic_privileged": privileged}
    spec0 = dataclasses.replace(ts.SPEC, **recipe)
    ck = wc.widen_checkpoint(fake_checkpoint(), spec0, wc.N_MOVERS + 2)
    g0 = torch.Generator().manual_seed(5)
    for key in ("actor_state_dict", "critic_state_dict"):  # 학습됨: 모든 열이 0 아님
        w = ck[key]["mlp.0.weight"]
        ck[key]["mlp.0.weight"] = torch.randn(w.shape, generator=g0) * 0.3
    spec = dataclasses.replace(spec0, intent_robots=2, intent_priority=prio)
    new = wc.add_intent(ck, spec)
    at, a_dim = ts.obs_dim(spec0), ts.obs_dim(spec)
    n_priv = ts.PRIV_PER_OBJECT * (wc.N_MOVERS + 2) if privileged else 0
    assert new["actor_state_dict"]["mlp.0.weight"].shape[1] == a_dim
    assert new["critic_state_dict"]["mlp.0.weight"].shape[1] == a_dim + n_priv
    g = torch.Generator().manual_seed(2)
    x = torch.rand(2048, a_dim + n_priv, generator=g, dtype=torch.float64) * 4 - 2
    keep = torch.cat((torch.arange(at), torch.arange(a_dim, a_dim + n_priv)))
    old_a = forward(ck["actor_state_dict"], x[:, :at])
    old_c = forward(ck["critic_state_dict"], x[:, keep])
    assert torch.equal(forward(new["actor_state_dict"], x[:, :a_dim]), old_a)
    assert torch.equal(forward(new["critic_state_dict"], x), old_c)


@pytest.mark.parametrize("privileged", [0, 1])
def test_adding_lidar_history_to_a_recipe_checkpoint_keeps_the_outputs(privileged):
    recipe = {"prev_action_obs": 1, "speed_cap_obs": 1, "critic_privileged": privileged}
    spec0 = dataclasses.replace(ts.SPEC, **recipe)
    ck = wc.widen_checkpoint(fake_checkpoint(), spec0, wc.N_MOVERS + 2)
    g0 = torch.Generator().manual_seed(5)
    for key in ("actor_state_dict", "critic_state_dict"):  # 학습됨: 모든 열이 0 아님
        w = ck[key]["mlp.0.weight"]
        ck[key]["mlp.0.weight"] = torch.randn(w.shape, generator=g0) * 0.3
    spec = dataclasses.replace(spec0, lidar_frames=3)
    new = wc.add_lidar_history(ck, spec)
    a0, a_dim = ts.obs_dim(spec0), ts.obs_dim(spec)
    k, at = a_dim - a0, ts.BASE_DIM + 2  # 직전 행동 뒤, 속도 상한 앞
    n_priv = ts.PRIV_PER_OBJECT * (wc.N_MOVERS + 2) if privileged else 0
    assert k == 2 * ts.OBS_LIDAR
    assert new["actor_state_dict"]["mlp.0.weight"].shape[1] == a_dim
    assert new["critic_state_dict"]["mlp.0.weight"].shape[1] == a_dim + n_priv
    assert "optimizer_state_dict" not in new
    g = torch.Generator().manual_seed(2)
    x = torch.rand(2048, a_dim + n_priv, generator=g, dtype=torch.float64) * 4 - 2
    keep_a = torch.cat((torch.arange(at), torch.arange(at + k, a_dim)))
    keep_c = torch.cat((torch.arange(at), torch.arange(at + k, a_dim + n_priv)))
    old_a = forward(ck["actor_state_dict"], x[:, keep_a])
    old_c = forward(ck["critic_state_dict"], x[:, keep_c])
    assert torch.allclose(forward(new["actor_state_dict"], x[:, :a_dim]), old_a, rtol=0, atol=1e-12)
    assert torch.allclose(forward(new["critic_state_dict"], x), old_c, rtol=0, atol=1e-12)
    # 새 칸의 통계는 지금 프레임의 섹터 값을 따르고, 속도 상한 칸은 뒤로 밀린다
    m, old = new["actor_state_dict"]["obs_normalizer._mean"][0], ck["actor_state_dict"]["obs_normalizer._mean"][0]
    lid = ts.OBS_LIDAR
    assert torch.equal(m[at : at + lid], old[:lid]) and torch.equal(m[at + lid : at + k], old[:lid])
    assert torch.equal(m[at + k], old[at])


def test_adding_lidar_history_refuses_a_checkpoint_of_another_layout():
    spec = dataclasses.replace(ts.SPEC, prev_action_obs=1, speed_cap_obs=1, lidar_frames=3)
    with pytest.raises(ValueError, match="takes 41"):
        wc.add_lidar_history(fake_checkpoint(), spec)  # 기본 배치(41칸)는 직전 행동·속도 상한 칸이 없다
    with pytest.raises(ValueError, match="no lidar history"):
        wc.add_lidar_history(fake_checkpoint(), ts.SPEC)


# ---- 비전 블록 V (계획 6-4): actor 끝, critic 특권 항목 앞 ----
DEMOHISTSYM = os.path.join(HERE, "checkpoints", "store_arena_demohistsym", "model_2044.pt")
RECIPE = {
    "prev_action_obs": 1,
    "lidar_frames": 3,
    "speed_cap_obs": 1,
    "speed_cap_range": (0.08, 0.16),
    "critic_privileged": 1,
}


def trained_recipe_checkpoint():
    spec0 = dataclasses.replace(ts.SPEC, **RECIPE)
    ck = wc.widen_checkpoint(fake_checkpoint(), spec0, wc.N_MOVERS + 2)
    g0 = torch.Generator().manual_seed(5)
    for key in ("actor_state_dict", "critic_state_dict"):  # 학습됨: 모든 열이 0 아님
        w = ck[key]["mlp.0.weight"]
        ck[key]["mlp.0.weight"] = torch.randn(w.shape, generator=g0) * 0.3
    return ck, spec0


def check_vision_keeps_outputs(ck: dict, spec0):
    spec = dataclasses.replace(spec0, vision_obs=1)
    new = wc.add_vision(ck, spec)
    at, a_dim = ts.obs_dim(spec0), ts.obs_dim(spec)
    n_priv = ck["critic_state_dict"]["mlp.0.weight"].shape[1] - at
    assert a_dim - at == ts.VISION_DIM == 8
    assert new["actor_state_dict"]["mlp.0.weight"].shape[1] == a_dim
    assert new["critic_state_dict"]["mlp.0.weight"].shape[1] == a_dim + n_priv
    assert "optimizer_state_dict" not in new
    for key in ("actor_state_dict", "critic_state_dict"):
        sd = new[key]
        assert torch.equal(sd["mlp.0.weight"][:, at:a_dim], torch.zeros_like(sd["mlp.0.weight"][:, at:a_dim]))
        assert torch.equal(sd["obs_normalizer._mean"][0, at:a_dim], torch.zeros(8))
        assert torch.equal(sd["obs_normalizer._var"][0, at:a_dim], torch.ones(8))
        assert torch.equal(sd["obs_normalizer._std"][0, at:a_dim], torch.ones(8))
    g = torch.Generator().manual_seed(2)
    x = torch.rand(2048, a_dim + n_priv, generator=g, dtype=torch.float64) * 4 - 2
    keep = torch.cat((torch.arange(at), torch.arange(a_dim, a_dim + n_priv)))
    old_a = forward(ck["actor_state_dict"], x[:, :at])
    old_c = forward(ck["critic_state_dict"], x[:, keep])
    assert torch.equal(forward(new["actor_state_dict"], x[:, :a_dim]), old_a)
    assert torch.equal(forward(new["critic_state_dict"], x), old_c)
    # V 입력을 바꿔도 행동이 같다 (실제 V 값 범위와 그 밖)
    for v in (torch.zeros(8), torch.ones(8), torch.tensor([1, 0, 1, 0, 0.3, -0.5, 0.8, 0.9]) * 7):
        y = x.clone()
        y[:, at:a_dim] = v.double()
        assert torch.equal(forward(new["actor_state_dict"], y[:, :a_dim]), old_a)
    return new


def test_adding_vision_to_a_recipe_checkpoint_keeps_the_outputs():
    check_vision_keeps_outputs(*trained_recipe_checkpoint())


def test_adding_vision_to_demohistsym_keeps_the_actions():
    ck = torch.load(DEMOHISTSYM, map_location="cpu", weights_only=False)
    spec0 = dataclasses.replace(ts.SPEC, **RECIPE)
    assert ck["actor_state_dict"]["mlp.0.weight"].shape[1] == ts.obs_dim(spec0) == 116
    new = check_vision_keeps_outputs(ck, spec0)
    assert new["critic_state_dict"]["mlp.0.weight"].shape[1] == 124 + 20


def test_adding_vision_refuses_a_checkpoint_of_another_layout():
    spec = dataclasses.replace(ts.SPEC, **RECIPE, vision_obs=1)
    with pytest.raises(ValueError, match="takes 41"):
        wc.add_vision(fake_checkpoint(), spec)
    with pytest.raises(ValueError, match="no vision"):
        wc.add_vision(fake_checkpoint(), ts.SPEC)


def test_full_widening_gives_vision_the_neutral_stats():
    """기본 41칸에서 한 번에 넓힐 때도 V 칸은 평균 0, 분산 1 이고 출력이 그대로."""
    over = dict(RECIPE, vision_obs=1)
    check_same_outputs(fake_checkpoint(), over)
    spec = dataclasses.replace(ts.SPEC, **over)
    sd = wc.widen_checkpoint(fake_checkpoint(), spec, wc.N_MOVERS + 2)["actor_state_dict"]
    a_dim = ts.obs_dim(spec)
    assert torch.equal(sd["obs_normalizer._mean"][0, a_dim - 8 : a_dim], torch.zeros(8))
    assert torch.equal(sd["obs_normalizer._var"][0, a_dim - 8 : a_dim], torch.ones(8))


def test_the_command_line_adds_vision(tmp_path):
    ck, _ = trained_recipe_checkpoint()
    src, out = tmp_path / "in.pt", tmp_path / "out.pt"
    torch.save(ck, src)
    sets = ["prev_action_obs=1", "lidar_frames=3", "speed_cap_obs=1", "speed_cap_range=0.08,0.16",
            "critic_privileged=1", "vision_obs=1"]
    args = [sys.executable, os.path.join(HERE, "widen_checkpoint.py"), str(src), str(out), "--add_vision"]
    for s in sets:
        args += ["--set", s]
    subprocess.run(args, check=True, capture_output=True)
    new = torch.load(out, map_location="cpu", weights_only=False)
    assert new["actor_state_dict"]["mlp.0.weight"].shape[1] == 124
    assert new["widened_spec"]["vision_obs"] == 1
    bad = subprocess.run(args[:-12] + ["--add_vision", "--add_intent"] + args[-12:], capture_output=True)
    assert bad.returncode != 0


def test_adding_intent_to_a_vision_checkpoint_is_refused():
    """V 는 intent 뒤라 V 가 있는 체크포인트 끝에 intent 를 붙이면 순서가 어긋난다."""
    spec = dataclasses.replace(ts.SPEC, **RECIPE, intent_robots=2, vision_obs=1)
    ck, _ = trained_recipe_checkpoint()
    with pytest.raises(ValueError, match="vision"):
        wc.add_intent(ck, spec)

def test_the_fused_track_block_is_added_without_changing_the_outputs():
    base = {"prev_action_obs": 1, "vision_obs": 1, "person_vel_obs": 1}
    old, new = ts.make_spec(base), ts.make_spec({**base, "fusion_obs": 1})
    at, k = ts.obs_dim(old), ts.FUSION_DIM
    ck = fake_checkpoint(at)
    ck["critic_state_dict"] = fake_checkpoint(at + 20, 1)["critic_state_dict"]
    out = wc.add_fusion(ck, new)
    x, add = torch.randn(32, at + 20), 5 * torch.randn(32, k)
    wide = torch.cat((x[:, :at], add, x[:, at:]), 1)
    for key, n, w in (("actor_state_dict", at, at + k), ("critic_state_dict", at + 20, at + 20 + k)):
        assert torch.allclose(forward(out[key], wide[:, :w]), forward(ck[key], x[:, :n]), atol=1e-6)
    with pytest.raises(ValueError):
        wc.add_fusion(ck, old)
    with pytest.raises(ValueError):
        wc.add_vision(ck, new)
