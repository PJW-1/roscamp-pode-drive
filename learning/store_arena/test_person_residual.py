"""규칙 위의 보정 (person_residual), 마주 걸어오는 사람 (mover_spec.along_*), 보정을 배우는 PPO 시험 (Isaac 없이)."""

import math
import os
import sys
import types

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import mover_spec as ms  # noqa: E402
import person_residual as res  # noqa: E402
import person_table as pt  # noqa: E402

FAR = 50.0


def gen(seed=1):
    return torch.Generator().manual_seed(seed)


# ---- 보정 ----
def call(action, rule=(0.0, 0.0), wall_y=None, wall_x=None, known=True, yaw=0.0, cap=0.12):
    """로봇은 원점, 벽은 y = wall_y 또는 x = wall_x 의 점들."""
    t = pt.PersonTable(1, 0.05, "cpu", torch.zeros(1, 4) + FAR)
    pts = torch.full((1, 360, 2), FAR)
    s = torch.linspace(-0.6, 0.6, 360)
    if wall_y is not None:
        pts[0] = torch.stack((s, torch.full_like(s, wall_y)), -1)
    if wall_x is not None:
        pts[0] = torch.stack((torch.full_like(s, wall_x), s), -1)
    out, tried, dropped = res.add(t, torch.tensor([rule]), torch.tensor([action]), torch.tensor([cap]), pts, torch.zeros(1, 2),
                                  torch.tensor([yaw]), torch.tensor([[0.5, 0.0]]), torch.tensor([known]))
    return out[0].tolist(), bool(tried), bool(dropped)


def test_no_action_or_no_person_leaves_the_rule_alone():
    for rule in ((0.0, 0.0), (0.12, -0.4), (-0.10, 1.0)):
        assert call((0.0, 0.0), rule) == (pytest.approx(rule), False, False)
        assert call((1.0, 1.0), rule, known=False) == (pytest.approx(rule), False, False)


def test_a_full_action_moves_the_command_by_half_the_limits():
    assert call((1.0, -1.0))[0] == pytest.approx((0.06, -0.5))
    assert call((-3.0, 3.0))[0] == pytest.approx((-0.06, 0.5))  # 한도 밖의 행동은 자른다


def test_the_sum_stays_inside_the_speed_limits():
    assert call((1.0, 1.0), (0.12, 0.9))[0] == pytest.approx((0.12, 1.0))
    assert call((1.0, 0.0), (0.05, 0.0), cap=0.08)[0] == pytest.approx((0.08, 0.0))
    assert call((-1.0, 0.0), (-0.08, 0.0))[0] == pytest.approx((-0.10, 0.0))  # 후진은 규칙과 같은 0.10 m/s 까지


@pytest.mark.parametrize("wall", [{"wall_x": 0.10}, {"wall_y": 0.075}, {"wall_x": -0.12}])
def test_a_correction_that_would_reach_a_wall_is_dropped(wall):
    side = -1.0 if wall.get("wall_x", 0) < 0 else 1.0
    out, tried, dropped = call((side, 1.0), (0.05 * side, 0.0), **wall)
    assert out == pytest.approx((0.05 * side, 0.0)) and tried and dropped
    assert not call((-side, 0.0), (0.0, 0.0), **wall)[2]  # 벽에서 멀어지는 보정은 그대로


def test_too_close_already_means_no_closer():
    near = {"wall_y": 0.047 + 0.01}  # 벽까지 1 cm
    assert call((1.0, 0.0), **near)[0] == pytest.approx((0.06, 0.0))  # 나란히 가는 것은 된다
    assert call((1.0, 1.0), **near)[2] and call((1.0, 1.0), wall_y=None)[2] is False


def test_the_pilot_adds_the_action_and_reports_the_command_it_sent(monkeypatch):
    rule = torch.tensor([[0.0, 0.0], [0.05, 0.1], [0.12, 0.0]])
    monkeypatch.setattr(res.person_pilot.PersonPilot, "step", lambda self, target: (rule.clone(), None))
    known = torch.tensor([True, False, True])
    p = object.__new__(res.ResidualPilot)
    p.env = types.SimpleNamespace(robot_pose=lambda: (torch.zeros(3, 2), torch.zeros(3)), cap_active=False, v_cap=torch.full((3,), 0.12))
    p.sense = types.SimpleNamespace(person=lambda: (torch.ones(3, 2), None, known, None), points=torch.full((3, 360, 2), FAR))
    p.table = pt.PersonTable(3, 0.05, "cpu", torch.zeros(1, 4) + FAR)
    p.stats, p.action = torch.zeros(4), torch.tensor([[1.0, 0.0], [1.0, 1.0], [0.0, -1.0]])
    out, _ = p.step(torch.full((3, 2), 0.12))
    assert torch.allclose(out, torch.tensor([[0.06, 0.0], [0.05, 0.1], [0.12, -0.5]])) and p.env.target is out
    assert p.on.tolist() == known.tolist() and p.stats.tolist() == pytest.approx([2.0, 0.0, 0.06, 0.5])


# ---- 마주 걸어오는 사람 ----
def corridor(boxes=()):
    """x 로 2 m 곧은 경로 (0.05 m 간격, 뒤는 같은 점으로 채움) 와 y = +-0.174 의 벽."""
    x = torch.arange(41) * 0.05
    path = torch.stack((x, torch.zeros(41)), -1)
    path = torch.cat((path, path[-1:].expand(9, 2)))[None]
    cum = torch.cat((torch.zeros(1, 1), (path[:, 1:] - path[:, :-1]).norm(dim=-1).cumsum(1)), 1)
    rects = torch.tensor([[-1.0, 0.174, 3.0, 0.3], [-1.0, -0.3, 3.0, -0.174], *boxes])[None]
    return path, cum, torch.tensor([41]), rects


def test_the_person_walks_the_route_backwards_beside_its_line():
    path, cum, npts, _ = corridor()
    pos, yaw, vel = ms.along_pose(path, cum, npts, torch.tensor([1.23]), torch.tensor([0.05]), torch.tensor([0.1]))
    assert pos[0].tolist() == pytest.approx([1.23, 0.05]) and vel[0].tolist() == pytest.approx([-0.1, 0.0], abs=1e-6)
    assert abs(yaw.item()) == pytest.approx(math.pi)


def test_lines_through_a_box_are_not_walked():
    path, cum, npts, rects = corridor()
    t = ms.along_table(path, cum, npts, rects, 0.04)
    assert t["ok"].all() and t["start"].any(-1).all()  # 통로 가운데 +-8 cm: 벽까지 5 cm 넘게 남음
    path, cum, npts, rects = corridor(boxes=[[0.9, 0.07, 1.0, 0.17]])
    t = ms.along_table(path, cum, npts, rects, 0.04)
    ok = t["side"][t["start"][0].any(-1)]
    assert ok.max() == pytest.approx(0.02, abs=1e-6) and ok.min() == pytest.approx(-0.08)
    u = torch.rand(500, 3, generator=gen())
    r, s, side = ms.along_draw(t, u)
    assert (r == 0).all() and side.max() <= 0.0201 and side.min() < -0.07 and s.min() >= 0.9 and s.max() <= 2.0
    assert len(side.unique()) == int(t["start"].any(-1).sum())  # 고를 수 있는 줄은 모두 나온다


def test_a_short_route_or_one_outside_the_allowed_set_is_never_drawn():
    path, cum, npts, rects = corridor()
    path, cum = path.repeat(3, 1, 1), cum.repeat(3, 1)
    t = ms.along_table(path, cum, torch.tensor([41, 20, 41]), rects.repeat(3, 1, 1), 0.04)
    assert t["ok"].tolist() == [True, False, True]
    u = torch.rand(50, 3, generator=gen())
    r, _, _ = ms.along_draw(t, u, torch.tensor([False, True, True]))
    assert (r == 2).all()
    with pytest.raises(ValueError):
        ms.along_draw(t, u, torch.tensor([False, True, False]))


def test_a_route_that_returns_beside_its_start_puts_the_person_far_away():
    a = torch.arange(41) * 0.05  # 2 m 나갔다가 0.2 m 옆으로 2 m 돌아옴
    path = torch.cat((torch.stack((a, a * 0), -1), torch.stack((a.flip(0), a * 0 + 0.2), -1)))[None]
    cum = torch.cat((torch.zeros(1, 1), (path[:, 1:] - path[:, :-1]).norm(dim=-1).cumsum(1)), 1)
    npts = torch.tensor([82])
    t = ms.along_table(path, cum, npts, torch.full((1, 1, 4), FAR), 0.04)
    u = torch.rand(400, 3, generator=gen())
    r, s, side = ms.along_draw(t, u)
    pos, _, _ = ms.along_pose(path[r], cum[r], npts[r], s, side, torch.full((400,), 0.1))
    assert pos.norm(dim=-1).min() >= ms.ALONG_APART_M


def test_the_whole_walked_line_keeps_the_margin_also_at_a_corner():
    """꺾이는 점에서는 앞 토막의 방향으로도 벽까지 여유가 있어야 한다 (사람이 걷는 자리를 촘촘히 재어 본다)."""
    a = torch.arange(21) * 0.05
    path = torch.cat((torch.stack((a, a * 0), -1), torch.stack((a * 0 + 1.0, a), -1)[1:]))[None]
    cum = torch.cat((torch.zeros(1, 1), (path[:, 1:] - path[:, :-1]).norm(dim=-1).cumsum(1)), 1)
    npts, rects = torch.tensor([41]), torch.tensor([[[1.035, -0.1, 1.04, -0.07]]])
    t = ms.along_table(path, cum, npts, rects, 0.04)
    walk = torch.linspace(0.0, 2.0, 2001)
    for side, free in zip(t["side"], t["start"][0].any(-1), strict=True):
        n = len(walk)
        pos, _, _ = ms.along_pose(path.expand(n, -1, -1), cum.expand(n, -1), npts.expand(n), walk, side.expand(n), torch.ones(n))
        gap = float(ms.point_rect_distance(pos[None], rects).amin()) - 0.04
        assert gap >= ms.ALONG_CLEAR_M - 0.002 if free else gap < ms.ALONG_CLEAR_M + 0.002, (side, free, gap)
    assert 0 < int(t["start"].any(-1).sum()) < ms.ALONG_SIDES


def test_picking_a_crossing_route_in_parts_gives_the_same_routes():
    ok, s = torch.tensor([True, False, True, True]), torch.tensor([0.5, 2.0, 0.9, 1.5])
    d, u = 0.4 + 0.6 * torch.rand(3000, generator=gen()), torch.rand(3000, generator=gen(2))
    one = torch.cat([ms.splus_pick(ok, s, d[i : i + 1], u[i : i + 1]) for i in range(0, 3000, 7)])
    assert torch.equal(ms.splus_pick(ok, s, d, u)[::7], one)


# ---- PPO ----
def learner(burn_in):
    rl = pytest.importorskip("rsl_rl.models")
    import residual_ppo as rp
    from rsl_rl.storage import RolloutStorage
    from tensordict import TensorDict

    torch.manual_seed(0)
    n, steps = 64, 8
    obs = TensorDict({"policy": torch.randn(n, 5)}, batch_size=n)
    groups = {"actor": ["policy"], "critic": ["policy"]}
    actor = rl.MLPModel(obs, groups, "actor", 2, [16], "elu", True, {"class_name": "GaussianDistribution", "init_std": 0.5})
    critic = rl.MLPModel(obs, groups, "critic", 1, [16], "elu", True)
    alg = rp.ResidualPPO(actor, critic, RolloutStorage("rl", n, steps, obs, [2], "cpu"), num_learning_epochs=2, num_mini_batches=2)
    env = types.SimpleNamespace(person_table=types.SimpleNamespace(on=torch.arange(n) % 2 == 0))
    alg.start(env, burn_in)

    def rollout():
        o = TensorDict({"policy": torch.randn(n, 5)}, batch_size=n)
        for _ in range(steps):
            a = alg.act(o)
            alg.process_env_step(o, a[:, 0] + 5 * a[:, 1] * ~env.person_table.on, torch.zeros(n, dtype=torch.bool), {})
        alg.compute_returns(o)
        adv = alg.storage.advantages.clone()
        return o, adv, alg.update()

    return alg, actor, rollout


def test_the_correction_starts_at_zero_and_stays_there_while_only_the_value_learns():
    alg, actor, rollout = learner(burn_in=2)
    before = actor.distribution.std_param.detach().clone()
    for _ in range(2):
        o, adv, out = rollout()
        assert (adv == 0).all() and (actor(o) == 0).all() and out["person_share"] == 0.5
    assert torch.equal(actor.distribution.std_param.detach(), before)
    assert alg.entropy_coef > 0 and alg.schedule == "adaptive"  # 뒤에는 되돌린다
    o, adv, _ = rollout()
    assert (actor(o) != 0).any() and (adv[:, 1::2] == 0).all() and adv[:, ::2].std() == pytest.approx(1.0, abs=0.01)


def test_steps_without_a_person_do_not_teach():
    alg, actor, rollout = learner(burn_in=0)
    for _ in range(30):
        o, _, _ = rollout()
    m = actor(o).mean(0)
    assert m[0] > 0.2 and abs(m[1]) < 0.5 * m[0]  # 보정이 쓰인 env 의 보상은 첫 행동만 본다
