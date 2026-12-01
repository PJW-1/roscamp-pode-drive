"""로봇에 맞춘 건넘 S+ 테스트(시뮬 없이): 경로별 자리, 경로 고르기, 시작 조건, 기본값 꺼짐."""

import dataclasses
import os
import sys

import numpy as np
import pytest
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import arena_spec as A  # noqa: E402
import mover_spec as M  # noqa: E402
import route_spec as R  # noqa: E402

SPEC = dataclasses.replace(A.ARENA, obstacle_layouts=4)
PERSON = M.MOVERS[0]
DT = 0.05


@pytest.fixture(scope="module")
def site_routes():
    site = A.load_site(SPEC)
    boxes = A.arena_boxes(SPEC, site)
    static = np.array([(b.x0, b.y0, b.x1, b.y1) for b in boxes])
    shelves = np.array([(b.x0, b.y0, b.x1, b.y1) for b in boxes if b.kind == "shelf"])
    r = R.build_routes(SPEC, site, static)
    rects = []
    for i in range(r.count):
        bx = [
            R.box_rect(r.obstacle_xy[i, k], r.obstacle_sizes[k])
            for k in range(len(r.obstacle_sizes))
            if not np.isnan(r.obstacle_xy[i, k, 0])
        ]
        bx += [(9.0, 9.0, 9.1, 9.1)] * (len(r.obstacle_sizes) - len(bx))
        rects.append(np.concatenate((static, np.array(bx))))
    ends = np.array([r.start_goal(i) for i in range(r.count)])
    f32 = dict(dtype=torch.float32)
    t = {
        "bounds": site.bounds(),
        "openings": M.find_openings(shelves, site.bounds()),
        "rects": torch.tensor(np.array(rects), **f32),
        "path": torch.tensor(r.path, **f32),
        "cum": torch.tensor(r.cum, **f32),
        "npts": torch.tensor(r.npts),
        "start": torch.tensor(ends[:, 0], **f32),
        "goal": torch.tensor(ends[:, 1], **f32),
    }
    t["sp"] = M.splus_routes(
        t["path"], t["cum"], t["npts"], t["openings"], t["rects"], t["bounds"], t["start"],
        t["goal"], PERSON.radius, SPEC,
    )
    return t


def test_defaults_leave_splus_off():
    assert A.ARENA.mover_splus_prob == 0.0
    assert A.ARENA.mover_splus_only == 0
    assert M.SPLUS_TRIGGER_M == (0.4, 1.0)
    assert M.SPLUS_SPEED_MPS == (0.05, 0.12)


def test_splus_spot_is_in_the_gap_and_the_leg_crosses_the_robot_aisle(site_routes):
    t = site_routes
    sp = t["sp"]
    ok = sp["ok"]
    assert ok.sum() > 0
    _, g0, g1, far_lo, b0, b1, far_hi = t["openings"][0].tolist()
    a, b = sp["a"][ok], sp["b"][ok]
    # 시작: 틈 안 (선반 띠 가운데, 틈 폭 안)
    assert torch.all((a[:, 0] > g0 + PERSON.radius) & (a[:, 0] < g1 - PERSON.radius))
    assert torch.allclose(a[:, 1], torch.full_like(a[:, 1], 0.5 * (b0 + b1)))
    # 끝: 같은 틈 폭 안에서 통로 너머 (위 통로 또는 아래 통로)
    assert torch.allclose(a[:, 0], b[:, 0])
    upper = b[:, 1] > b1
    assert torch.all(torch.where(upper, b[:, 1] > 0.5 * (b1 + far_hi), b[:, 1] < 0.5 * (far_lo + b0)))
    # 구간은 그 경로를 가로지르고 (사람 몸이 경로를 덮음), 경로는 틈 띠를 지나지 않음
    idx = ok.nonzero()[:, 0]
    assert M.leg_on_path(a, b, t["path"][idx], t["npts"][idx], PERSON.radius).all()
    # s_gap: 경로 위 틈 중심선 근처 점의 호장, 0 보다 크고 경로 길이 이하
    s = sp["s_gap"][ok]
    total = t["cum"][idx, t["npts"][idx] - 1]
    assert torch.all((s > 0) & (s <= total))
    p_at = t["path"][idx, sp["k_gap"][ok]]
    assert torch.all((p_at[:, 0] >= g0) & (p_at[:, 0] <= g1))


def test_pick_uses_only_routes_with_enough_path_before_the_gap(site_routes):
    sp = site_routes["sp"]
    gen = torch.Generator().manual_seed(1)
    n = 4000
    lo, hi = M.SPLUS_TRIGGER_M
    d = lo + torch.rand(n, generator=gen) * (hi - lo)
    pick = M.splus_pick(sp["ok"], sp["s_gap"], d, torch.rand(n, generator=gen))
    assert sp["ok"][pick].all()
    assert torch.all(sp["s_gap"][pick] >= d)
    # 고른 경로는 쓸 수 있는 경로 가운데 고르게 (d 가 작을 때 하나만 몰리지 않음)
    assert len(pick.unique()) > 0.5 * int((sp["ok"] & (sp["s_gap"] >= hi)).sum())
    with pytest.raises(ValueError):
        M.splus_pick(sp["ok"], sp["s_gap"], torch.tensor([1e3]), torch.tensor([0.5]))


def test_person_waits_in_the_gap_until_the_robot_is_d_away_then_crosses(site_routes):
    """시작 조건: 로봇의 경로상 남은 거리가 d 이하가 되는 스텝에 사람이 틈에서 움직이기 시작."""
    sp = site_routes["sp"]
    idx = sp["ok"].nonzero()[:6, 0]
    n = len(idx)
    gen = torch.Generator().manual_seed(2)
    d = torch.tensor([0.4, 0.55, 0.7, 0.85, 1.0, 0.6])[:n]
    d = torch.minimum(d, sp["s_gap"][idx])
    speed, pause = M.splus_speed(n, lambda *s: torch.rand(*s, generator=gen)), torch.rand(n)
    assert torch.all((speed >= 0.05) & (speed <= 0.12))
    legs = {
        "a": sp["a"][idx], "b": sp["b"][idx], "speed": speed, "pause": pause,
        "phase": M.splus_phase(sp["a"][idx], sp["b"][idx], speed, pause),
    }
    t = torch.zeros(n)
    wait = torch.ones(n, dtype=torch.bool)
    arc = torch.zeros(n)  # 로봇 호장: 0.12 m/s
    started_at = torch.full((n,), -1.0)
    for step in range(400):
        rem = sp["s_gap"][idx] - arc
        t_next = t + DT  # yield_step (양보 없음) 이 시계를 dt 만큼 옮긴 뒤
        t, wait_new = M.splus_clock(t_next, wait, rem, d)
        go = wait & ~wait_new
        started_at = torch.where(go, rem, started_at)
        pos, _, vel = M.mover_pose(legs, t)
        # 기다리는 동안은 틈 안 a 에 서 있고 속도 0
        assert torch.allclose(pos[wait_new], legs["a"][wait_new])
        assert torch.all(vel[wait_new].norm(dim=-1) == 0)
        # 출발한 스텝: 이미 dt 만큼 걸어 b 쪽으로 speed*dt 움직임
        if go.any():
            moved = (pos[go] - legs["a"][go]).norm(dim=-1)
            assert torch.allclose(moved, speed[go] * DT, atol=1e-6)
        wait = wait_new
        arc = arc + 0.12 * DT
    assert torch.all(started_at >= 0)
    # 출발할 때 남은 거리는 d 이하이고 직전 스텝에는 d 보다 컸음
    assert torch.all(started_at <= d + 1e-6)
    assert torch.all(started_at > d - 0.12 * DT - 1e-6)


# ---- 학습 섞기 (D단계 기준 문서 3절): 쓸 수 있는 에피소드의 정확히 prob 비율, d 는 [0.4, min(1, s_gap)] ----
def test_mix_turns_on_the_given_share_of_usable_episodes_only():
    n = 40000
    g = torch.Generator().manual_seed(0)
    ok = torch.rand(n, generator=g) < 0.6
    s_gap = torch.rand(n, generator=g) * 2.0  # 0~2 m: 일부는 0.4 m 보다 짧음
    on, d = M.splus_mix(ok, s_gap, torch.rand(n, generator=g), torch.rand(n, generator=g), 0.3)
    usable = ok & (s_gap >= M.SPLUS_TRIGGER_M[0])
    assert not (on & ~usable).any()
    assert on[usable].float().mean().item() == pytest.approx(0.3, abs=0.01)
    assert (d[on] >= 0.4 - 1e-6).all() and (d[on] <= torch.clamp(s_gap[on], max=1.0) + 1e-6).all()
    long_gap = on & (s_gap >= 1.0)  # 틈 앞 경로가 1 m 이상이면 d 는 U(0.4, 1.0) 그대로
    assert d[long_gap].mean().item() == pytest.approx(0.7, abs=0.01)


def test_mix_off_turns_nothing_on():
    n = 100
    on, _ = M.splus_mix(torch.ones(n, dtype=torch.bool), torch.ones(n), torch.rand(n), torch.rand(n), 0.0)
    assert not on.any()