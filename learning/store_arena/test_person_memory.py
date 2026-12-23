"""마지막으로 본 사람 블록 (person_memory.py, task_spec.person_mem_block) 시험.
Run: python -m pytest learning/store_arena/test_person_memory.py -q (no Isaac)."""

import dataclasses
import inspect
import math
import os
import re
import subprocess
import sys

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))
import person_band as pb  # noqa: E402
import person_memory as pm  # noqa: E402
import symmetry as sym  # noqa: E402
import task_spec as ts  # noqa: E402
import vision_sim as vsim  # noqa: E402
import widen_checkpoint as wc  # noqa: E402
from test_person_velocity import RECIPE, forward, trained_recipe_checkpoint  # noqa: E402

DT = 0.05
FULL = {**RECIPE, "vision_obs": 1, "person_vel_obs": 1, "person_mem_obs": 1}
SPEC = dataclasses.replace(ts.SPEC, **FULL)
OLD = dataclasses.replace(SPEC, person_mem_obs=0)


def run(m, k, xy, yaw, det=False, src=0, dist=0.0, bearing=0.0, person=True):
    n = len(m.at)
    one = lambda v, t: torch.full((n,), v, dtype=t)  # noqa: E731
    return m.step(one(k, torch.long), torch.tensor([xy] * n, dtype=torch.float32), one(yaw, torch.float32),
                  one(det, torch.bool), one(person, torch.bool), one(src, torch.long), one(dist, torch.float32),
                  one(bearing, torch.float32))


@pytest.fixture
def one_is_enough(monkeypatch):
    monkeypatch.setattr(pm, "VOTE_N", 1)  # 자리 계산만 보는 시험: 탐지 하나로도 기억함


def test_the_place_stays_put_in_the_world_while_the_robot_moves_and_turns(one_is_enough):
    m = pm.PersonMemory(1, DT, 9, "cpu")
    assert torch.equal(run(m, 0, (0.0, 0.0), 0.0), torch.zeros(1, 4))  # 본 적 없음
    out = run(m, 1, (0.0, 0.0), 0.0, True, 1, 0.36, 0.0)  # 앞 0.36 m 표면 + 반지름 0.04 = 0.40
    assert torch.allclose(out, torch.tensor([[0.8, 0.0, 0.0, 1.0]]))
    out = run(m, 5, (0.3, 0.0), 0.0)  # 0.3 m 다가감: 앞 0.10 m, 0.2 s 지남
    assert torch.allclose(out, torch.tensor([[0.2, 0.0, 0.02, 1.0]]), atol=1e-6)
    out = run(m, 6, (0.5, 0.0), 0.0)  # 지나침: 뒤 0.10 m
    assert out[0, 0].item() == pytest.approx(-0.2, abs=1e-6)
    out = run(m, 7, (0.4, -0.1), math.pi / 2)  # 왼쪽으로 돌면 북쪽의 사람은 앞
    assert torch.allclose(out[:, :2], torch.tensor([[0.2, 0.0]]), atol=1e-6)


def test_a_late_frame_uses_the_pose_when_it_was_taken(one_is_enough):
    m = pm.PersonMemory(1, DT, 9, "cpu")
    for k in range(6):
        run(m, k, (0.02 * k, 0.0), 0.0)
    out = run(m, 6, (0.12, 0.0), 0.0, True, 2, 0.26, 0.0)  # 스텝 2 (x 0.04) 에서 찍음: 사람 x = 0.34
    assert torch.allclose(out, torch.tensor([[(0.34 - 0.12) / 0.5, 0.0, 0.2 / 10, 1.0]]), atol=1e-6)
    again = run(m, 7, (0.12, 0.0), 0.0, True, 1, 0.9, 0.0)  # 더 오래된 프레임은 버림
    assert again[0, 0].item() == pytest.approx(0.44, abs=1e-6)


def test_it_is_forgotten_after_the_limit_and_at_a_reset(one_is_enough):
    m = pm.PersonMemory(2, DT, 9, "cpu")
    run(m, 0, (0.0, 0.0), 0.0, True, 0, 0.3, 0.0)
    last = round(ts.PERSON_MEM_MAX_S / DT)
    assert (run(m, last, (0.0, 0.0), 0.0)[:, 3] == 1).all()
    assert torch.equal(run(m, last + 1, (0.0, 0.0), 0.0), torch.zeros(2, 4))
    run(m, last + 2, (0.0, 0.0), 0.0, True, last + 2, 0.3, 0.0)
    m.reset(torch.tensor([1]))
    out = run(m, 0, (0.0, 0.0), 0.0)
    assert out[1].abs().sum() == 0
    out = run(m, 1, (0.0, 0.0), 0.0, True, 1, 0.3, 0.0)  # 새 에피소드의 이른 프레임도 받음
    assert out[1, 3] == 1


def test_the_kind_is_decided_by_most_of_the_last_frames_at_the_same_place():
    m = pm.PersonMemory(1, DT, 9, "cpu")
    for k in range(5):
        assert run(m, k, (0.0, 0.0), 0.0, True, k, 0.5)[0, 3] == 0  # 여섯째 탐지부터 믿음
    assert run(m, 5, (0.0, 0.0), 0.0, True, 5, 0.5)[0, 3] == 1
    for k in range(6, 26):  # 사람이 안 보이고 더 가까운 상자가 다섯 프레임에 한 번 사람으로 잘못 불림
        out = run(m, k, (0.0, 0.0), 0.0, True, k, 0.2, 0.6, person=k % 5 == 0)
    assert out[0, 0].item() == pytest.approx(1.08, abs=1e-5) and out[0, 1] == 0  # 앞 0.54 m 그대로
    m.reset(torch.tensor([0]))
    for k in range(5):
        assert run(m, k, (0.0, 0.0), 0.0, True, k, 0.5)[0, 3] == 0  # 지난 에피소드의 표는 세지 않음


def test_reset_works_after_a_step_in_inference_mode(one_is_enough):
    m = pm.PersonMemory(2, DT, 9, "cpu")
    with torch.inference_mode():
        run(m, 0, (0.0, 0.0), 0.0, True, 0, 0.3, 0.0)
    m.reset(torch.tensor([0]))
    assert m.at.tolist() == [-1, 0]


def test_it_follows_the_noisy_vision_model_to_a_few_centimeters():
    """정책이 받는 탐지 모델로: 서 있는 사람에게 다가가 0.15 m 안에서 안 보이게 된 뒤에도 자리가 맞음."""
    n, person = 256, torch.tensor([0.9, 0.0])
    vm = vsim.VisionModel(n, 1, DT, "cpu", seed=5)
    vm.reset(torch.arange(n))
    m = pm.PersonMemory(n, DT, vm.slots, "cpu")
    lidar, zero = torch.full((n, 360), 5.0), torch.zeros(n, 1)
    x = torch.zeros(n)
    for k in range(200):
        x = torch.clamp(x + 0.1 * DT, max=0.8)
        xy, yaw = torch.stack((x, torch.zeros(n)), -1), torch.zeros(n)
        dist, bearing, vis = vsim.candidate_truth(xy, yaw, person.expand(n, 1, 2), zero, torch.zeros(n, 1, 2), zero + 0.04,
                                                  torch.ones(n, 1, dtype=torch.bool), lidar, vm.fov_half)
        step = torch.full((n,), k)
        vm.step(step, dist, bearing, vis, torch.zeros(n, 1, dtype=torch.long))
        out = m.step(step, xy, yaw, vm.last_det, vm.kind == vsim.PERSON, vm.stamp_step, vm.dist, vm.bearing)
    assert not vis.any() and (out[:, 3] == 1).all()
    err = out[:, :2] * ts.PERSON_MEM_SCALE_M - torch.tensor([0.1, 0.0])
    assert err.abs().quantile(0.95) < 0.03 and err.mean(0).abs().max() < 0.005
    assert (out[:, 2] > 0.1).all()  # 1 s 넘게 못 봄


def test_a_box_that_is_sometimes_called_a_person_does_not_replace_the_person():
    """Isaac 점검(12-23 09:10)에서 틀린 자리의 까닭: 사람이 안 보이는 동안 상자가 프레임의 5 ~ 15 % 에서 사람으로 불림."""
    n = 256
    vm = vsim.VisionModel(n, 2, DT, "cpu", seed=5)
    vm.reset(torch.arange(n))
    m = pm.PersonMemory(n, DT, vm.slots, "cpu")
    lidar, two = torch.full((n, 360), 5.0), torch.zeros(n, 2)
    on, radius = torch.ones(n, 2, dtype=torch.bool), torch.tensor([0.04, 0.07]).expand(n, 2)
    xy, yaw = torch.zeros(n, 2), torch.zeros(n)
    kind = torch.tensor([vsim.PERSON, vsim.CART]).expand(n, 2)
    wrong = 0.0
    for k in range(400):
        side = 0.0 if k < 60 else 1.0  # 3 s 보인 뒤 옆으로 나가 안 보임
        cen = torch.tensor([[0.5, side], [0.9, 0.1]]).expand(n, 2, 2)
        dist, bearing, vis = vsim.candidate_truth(xy, yaw, cen, two, torch.zeros(n, 2, 2), radius, on, lidar, vm.fov_half)
        step = torch.full((n,), k)
        vm.step(step, dist, bearing, vis, kind)
        out = m.step(step, xy, yaw, vm.last_det, vm.kind == vsim.PERSON, vm.stamp_step, vm.dist, vm.bearing)
        if k == 60:
            assert (out[:, 3] == 1).float().mean() > 0.99
        if k > 80:
            wrong += ((out[:, :2] * ts.PERSON_MEM_SCALE_M - torch.tensor([0.5, 0.0])).norm(dim=-1) > 0.15).float().mean().item() / 319
    assert wrong < 0.03


def test_layout_block_and_mirror():
    assert ts.obs_dim(OLD) == 127 and ts.obs_dim(SPEC) == 131
    assert ts.obs_names(SPEC)[:127] == ts.obs_names(OLD) and ts.obs_names(SPEC)[127:] == list(ts.PERSON_MEM_NAMES)
    assert ts.obs_blocks(SPEC)[-3:] == ["vision", "person_vel", "person_mem"]
    assert ts.SPEC.person_mem_obs == 0
    with pytest.raises(ValueError, match="needs vision_obs"):
        ts.make_spec({"person_mem_obs": 1})
    out = ts.person_mem_block(torch.tensor([5.0, 0.1]), torch.tensor([-5.0, 0.1]), torch.tensor([20.0, 1.0]), torch.tensor([True, False]))
    assert torch.equal(out, torch.tensor([[2.0, -2.0, 2.0, 1.0], [0.0, 0.0, 0.0, 0.0]]))
    a = (torch.ones(2, 360), torch.ones(2), torch.zeros(2), torch.zeros(2, 2), SPEC)
    assert torch.equal(ts.build_observation(*a, person_mem=out)[:, 127:], out)
    assert torch.equal(ts.build_observation(*a)[:, 127:], torch.zeros(2, 4))
    perm, sign = sym.mirror_table(SPEC)
    assert perm[127:] == (127, 128, 129, 130) and sign[127:] == (1.0, -1.0, 1.0, 1.0)


def test_the_person_radius_is_the_rules():
    assert pm.PERSON_R == pb.BandSpec().person_r


def widened(ck0, spec0):
    return wc.add_vision(ck0, dataclasses.replace(spec0, vision_obs=1, person_vel_obs=1))


def test_the_widened_policy_answers_as_before():
    old = widened(*trained_recipe_checkpoint())
    new = wc.add_person_mem(old, SPEC)
    x = torch.rand(512, 131 + 20, generator=torch.Generator().manual_seed(1), dtype=torch.float64) * 4 - 2
    n_priv = old["critic_state_dict"]["mlp.0.weight"].shape[1] - 127
    x = x[:, : 131 + n_priv]
    keep = torch.cat((torch.arange(127), torch.arange(131, 131 + n_priv)))
    assert torch.equal(forward(new["actor_state_dict"], x[:, :131]), forward(old["actor_state_dict"], x[:, :127]))
    assert torch.equal(forward(new["critic_state_dict"], x), forward(old["critic_state_dict"], x[:, keep]))
    assert "optimizer_state_dict" not in new
    with pytest.raises(ValueError, match="not 127"):
        wc.add_person_mem(new, SPEC)
    with pytest.raises(ValueError, match="separately"):
        wc.add_vision(old, SPEC)


def test_the_command_line_adds_only_the_memory_cells(tmp_path):
    src, out = tmp_path / "in.pt", tmp_path / "out.pt"
    torch.save(widened(*trained_recipe_checkpoint()), src)
    args = [sys.executable, os.path.join(HERE, "widen_checkpoint.py"), str(src), str(out), "--add_person_mem"]
    for s in ("prev_action_obs=1", "lidar_frames=3", "speed_cap_obs=1", "speed_cap_range=0.08,0.16", "critic_privileged=1",
              "vision_obs=1", "person_vel_obs=1", "person_mem_obs=1"):
        args += ["--set", s]
    subprocess.run(args, check=True, capture_output=True)
    assert torch.load(out, map_location="cpu", weights_only=False)["actor_state_dict"]["mlp.0.weight"].shape[1] == 131


def test_no_robot_export_until_it_passes():
    pytest.importorskip("onnx")
    pytest.importorskip("onnxruntime")
    import export_policy as ep

    with pytest.raises(ValueError, match="no policy_spec entry"):
        ep.block_entries(SPEC)


def test_the_environment_feeds_resets_and_shows_the_block():
    """store_arena_env 는 Isaac 없이 불러올 수 없어 연결만 글로 확인."""
    with open(os.path.join(HERE, "store_arena_env.py"), encoding="utf-8") as f:
        s = f.read()
    assert re.search(r"if self\.person_mem is not None:\n\s+self\.person_mem\.reset\(env_ids\)", s)
    call = s[s.index("self.person_mem_out = self.person_mem.step(") :]
    names = re.findall(r"[\w.]+", call[call.index("step(") + 5 : call.index(")")])
    assert names == ["self.episode_length_buf", "xy", "yaw", "vm.last_det", "vm.kind", "vsim.PERSON", "vm.stamp_step", "vm.dist",
                     "vm.bearing"]
    assert list(inspect.signature(pm.PersonMemory.step).parameters)[1:] == ["step", "xy", "yaw", "det", "person", "src", "dist", "bearing"]
    assert "person_mem=self.person_mem_out if self.person_mem is not None else None" in s
