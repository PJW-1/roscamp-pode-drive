"""policy_live: 로봇 한 대의 관측이 Isaac env 의 규칙 (vision_sim · person_velocity_torch · lidar_history) 과 같은 값인지."""

import math
import os
import sys

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import person_pilot as pp  # noqa: E402
import person_table as pt  # noqa: E402
import person_velocity_torch as pvt  # noqa: E402
import pilot_live as pl  # noqa: E402
import policy_live as pol  # noqa: E402
import task_spec as ts  # noqa: E402
import vision_sim as vsim  # noqa: E402
from test_person_pilot import fake_env  # noqa: E402

DT = 0.05


@pytest.fixture
def ckpt(tmp_path):
    torch.manual_seed(0)
    n = ts.obs_dim(ts.make_spec(pol.OBS))
    sd = {"obs_normalizer._mean": torch.zeros(1, n), "obs_normalizer._std": torch.ones(1, n), "mlp.0.weight": torch.randn(8, n) / 10, "mlp.0.bias": torch.zeros(8),
          "mlp.2.weight": torch.randn(2, 8), "mlp.2.bias": torch.zeros(2)}
    torch.save({"actor_state_dict": sd}, tmp_path / "m.pt")
    return str(tmp_path / "m.pt")


def test_the_vision_blocks_equal_the_training_ones(ckpt):
    """시뮬의 비전 모델 (잡음 끔) 이 고른 물체와 사람 속도를, 같은 프레임을 메시지로 받은 정책이 그대로 만든다."""
    cam, vel, live = vsim.VisionModel(1, 2, DT, "cpu", 0), pvt.PersonVelocityBatch(1, DT, 9, "cpu"), pol.LivePolicy(ckpt, DT)
    cam.miss[:], cam.p_person_cart[:], cam.p_robot_cart, cam.bearing_sigma, cam.dist_sigma = 0.0, 0.0, 0.0, 0.0, 0.0
    cam.rate[:], cam.delay_steps[:], cam.fov_half[:] = 10.0, 3, math.radians(30)
    kind, seen, poses, shots = torch.tensor([[vsim.PERSON, vsim.CART]]), 0, [], []
    for k in range(200):
        t = k * DT
        xy, yaw = torch.tensor([[0.1 * t, 0.0]]), torch.tensor([0.15 * math.sin(0.8 * t)])
        obj = torch.tensor([[[1.5 - 0.05 * t, 0.35 * math.sin(0.5 * t)], [1.6, 0.3]]])
        rel = obj[0] - xy
        d = rel.norm(dim=-1)[None]
        b = (torch.atan2(rel[:, 1], rel[:, 0]) - yaw)[None]
        vis = (b.abs() <= math.radians(30)) & (d >= 0.15) & (d <= 1.5)
        pose = (*xy[0].tolist(), float(yaw))
        poses.append(pose)
        shots.append([(n, float(d[0, i] * torch.cos(b[0, i])), float(d[0, i] * torch.sin(b[0, i]))) for i, n in enumerate(("person", "object")) if vis[0, i]])
        ep = torch.tensor([k])
        has, kk, dd, bb, age = cam.step(ep, d, b, vis, kind)
        vel.record_pose(ep, xy, yaw)
        vel.received(cam.last_got, ep)
        vel.add(cam.last_det & (cam.kind == vsim.PERSON), cam.stamp_step, cam.dist, cam.bearing)
        f, left, ok = vel.heading_velocity(ep, ep, yaw)
        if bool(cam.last_got[0]):
            live.det((k - 3) * DT, t, poses[k - 3], shots[k - 3])
        torch.testing.assert_close(live._vision(t), ts.vision_block(has, kk, dd, bb, age), atol=1e-4, rtol=0)
        torch.testing.assert_close(live._person_vel(t, float(yaw)), ts.person_vel_block(f.float(), left.float(), ok), atol=1e-3, rtol=0)
        seen += int(has[0]) + int(ok[0])
    assert seen > 200


def test_an_empty_frame_is_a_miss_while_the_target_should_be_in_view(ckpt):
    """학습의 카메라는 놓친 프레임에서 물체를 붙들고 나이만 늘린다. 메시지로는 놓침도 빈 프레임이므로 자리로 가른다."""
    live, here = pol.LivePolicy(ckpt, DT), (0.0, 0.0, 0.0)
    live.det(0.0, 0.2, here, [("person", 0.6, 0.1)])
    live.det(0.1, 0.3, here, [])
    assert live.held is not None and live._vision(0.3)[0, 0] == 1 and live.got == 0.2  # 놓친 프레임은 받은 것으로 치지 않는다
    live.det(0.2, 0.4, here, [("person", 0.6, 0.12)])
    for k in range(pol.MISSES + 1):  # 이어서 놓칠 일은 드물다: 정말 없어진 것
        assert live.held is not None
        live.det(0.3 + 0.1 * k, 0.5 + 0.1 * k, here, [])
    assert live.held is None
    live.det(1.0, 1.2, here, [("person", 0.6, 0.1)])
    live.det(1.1, 1.3, (0.0, 0.0, math.radians(-60)), [])  # 로봇이 돌아 시야 밖: 바로 버린다
    assert live.held is None and live.got == 1.3


def test_the_observation_has_the_trained_layout_and_history(ckpt):
    live = pol.LivePolicy(ckpt, DT)
    cap, dist, ang = torch.tensor([0.12]), torch.tensor([0.4]), torch.tensor([0.1])
    fusion = torch.arange(ts.FUSION_DIM, dtype=torch.float32)[None] / 100
    out = []
    for k in range(12):
        live.scan(torch.full((360,), 0.1 * (k + 1)))
        prev = live.prev.clone()
        out.append(live.step(k * DT, 0.0, (0.05, 0.2), cap, dist, ang, fusion))
    obs = live.obs[0]
    assert live.obs.shape == (1, 143)
    assert obs[:36] == pytest.approx([1.2 / 2] * 36, abs=1e-5)  # 지금 섹터
    assert obs[36:41].tolist() == pytest.approx([0.4 / 3, math.sin(0.1), math.cos(0.1), 0.05 / 0.12, 0.2], abs=1e-5)
    assert obs[41:43].tolist() == pytest.approx([float(prev[0, 0]) / 0.12, float(prev[0, 1])], abs=1e-5)
    assert obs[43:79] == pytest.approx([0.8 / 2] * 36, abs=1e-5) and obs[79:115] == pytest.approx([0.4 / 2] * 36, abs=1e-5)  # 4 · 8 스텝 전
    assert float(obs[115]) == pytest.approx(1.0) and obs[-16:].tolist() == pytest.approx(fusion[0].tolist())
    assert all(-0.05 - 1e-6 <= float(o[0, 0]) <= 0.12 + 1e-6 and abs(float(o[0, 1])) <= 1.0 for o in out)
    live.reset()
    live.scan(torch.full((360,), 0.5))
    live.step(9.0, 0.0, (0.0, 0.0), cap, dist, ang, fusion)
    assert live.obs[0, 43:115] == pytest.approx([0.25] * 72, abs=1e-5) and live.obs[0, 41:43].abs().max() == 0


def test_the_pilot_gives_the_policy_the_same_fused_cells_as_the_env(ckpt):
    """서 있는 로봇 앞을 사람이 지나감: 같은 추적 값을 넣으면 env 의 features() 와 관문의 융합 칸이 같다."""
    e = fake_env(n=1)
    e.robot_objs = [None, None]
    rob = torch.tensor([[[0.9, 0.3], [0.5, -0.4]]])
    e.robot_state = lambda: [(rob[:, k], torch.zeros(1), torch.ones(1, dtype=torch.bool)) for k in range(2)]
    env = pp.PersonPilot(e, "track", pt.TableCfg())
    env.sense.sigma[:] = 0.0
    env.reset(torch.tensor([0]))
    env.sense.rob[:], env.sense.rob_on[:] = rob, True
    live = pl.LivePilot(boxes=e.static_rects, bounds=(-1.0, -1.0, 3.0, 1.0), policy=ckpt)
    live.path([[0.0, 0.0], [1.975, 0.0]])
    live.robots = rob
    env.table.band.crossing[:] = live.table.band.crossing[:] = True
    for k in range(160):
        x, y = 0.6, -0.4 + 0.1 * k * DT
        p = (torch.tensor([[x, y]]), torch.tensor([[0.0, 0.1]]), torch.tensor([k > 5]), torch.tensor([0.05 * (k % 9)]))
        env.sense.person = lambda p=p: p
        live.follow.fitted = lambda now, p=p: p
        env.due = False
        want = env.features()
        env.step(torch.tensor([[0.1, 0.0]]))
        out = live.step(k * DT, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0))
        torch.testing.assert_close(live.policy.obs[:, -ts.FUSION_DIM :], want, atol=1e-5, rtol=0)
        assert -0.05 <= out["pv"] <= 0.12 and abs(out["pw"]) <= 1.0
    assert (want[0, :1] == 1).all() and want[0, -6].item() == 1 and want[0, 6:9].abs().max() > 0  # 띠를 본 때의 값까지 견줬다


def test_without_a_policy_nothing_is_added():
    live = pl.LivePilot()
    live.path([[0.3, 0.55], [1.5, 0.55]])
    assert "pv" not in live.step(0.0, (0.3, 0.55, 0.0), (0.3, 0.55, 0.0))
