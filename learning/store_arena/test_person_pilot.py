"""person_pilot, clean_routes 와 person_rule 의 기다림 한도 시험 (Isaac 없이)."""

import math
import os
import sys
import types

import numpy as np
import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import arena_spec as arena  # noqa: E402
import clean_routes as cr  # noqa: E402
import cleaner_spec as cln  # noqa: E402
import person_pilot as pp  # noqa: E402
import person_rule as pr  # noqa: E402
import person_table as pt  # noqa: E402
import vision_sim as vsim  # noqa: E402

DT = 0.05


def test_clean_routes_follow_the_lap_without_its_reverse_leg():
    site = arena.load_site()
    r = cr.build(arena.ARENA, site)
    assert r.count == len(r.pairs) == len(r.path)
    assert np.allclose(np.linalg.norm(np.diff(r.path, axis=1), axis=-1).max(), cr.STEP_M, atol=0.002)
    assert (r.total > 0.95 * cr.LEG_M).all() and (r.total < cr.LEG_M + 0.01).all()  # 모서리를 자르는 만큼 짧다
    a, b = r.start_goal(3)
    assert np.allclose(a, r.path[3, 0]) and np.allclose(b, r.path[3, -1])
    lap = cln.clean_lap(site)
    back = np.asarray(lap.pts)[1:][np.asarray(lap.reverse)]
    end = r.path[-1, -1]  # 마지막 토막은 후진 구간의 시작을 넘지 않는다
    assert np.linalg.norm(back[-1] - end) > 0.8 * np.linalg.norm(back[-1] - back[0])


def test_carrying_and_cleaning_routes_share_one_table():
    site = arena.load_site()
    clean = cr.build(arena.ARENA, site)
    k = len(clean.obstacle_sizes)
    p = np.stack([np.linspace((0.1, 0.1), (0.1, 0.1 + 0.2 * j), 150) for j in range(1, 7)])  # 쌍 2 x 배치 3
    cum = np.concatenate((np.zeros((6, 1)), np.linalg.norm(np.diff(p, axis=1), axis=-1).cumsum(1)), 1)
    carry = cr.rs.Routes(["O", "M", "Q"], [(0, 1), (1, 2)], np.array([[0.1, 0.1], [0.1, 0.5], [0.3, 0.3]]), 3, clean.obstacle_sizes,
                         np.zeros((6, k, 2)), p, np.full(6, 150), cum, cum[:, -1], ["hall"], np.zeros((6, k)), np.ones((6, k)))
    r = cr.join(carry, clean)
    on = cr.is_clean(r)
    assert r.count == 6 + 3 * clean.count == len(r.pairs) * r.layouts == len(on) and on.sum() == 3 * clean.count and not on[:6].any()
    for i in (5, 6, 6 + 3 * 7 + 2):
        a, b = r.start_goal(i)
        if on[i]:
            assert np.allclose(a, r.path[i, 0]) and np.allclose(b, r.path[i, r.npts[i] - 1])
            assert np.allclose(r.path[i, r.npts[i] - 1 :], b) and np.allclose(r.cum[i, r.npts[i] - 1 :], r.total[i]) and np.isnan(r.obstacle_xy[i]).all()
        else:
            assert (a, b)[0].tolist() == [0.1, 0.5] and r.path[i, -1].tolist() == p[5, -1].tolist()
    meets = torch.zeros(r.count, dtype=torch.bool)
    meets[[2, 30, 40]] = True  # 2 번은 운반 경로
    lane, pick = cr.draw(4000, torch.as_tensor(on), meets, torch.rand(4000, 3, generator=torch.Generator().manual_seed(1)))
    assert abs(lane.float().mean() - 0.5) < 0.03 and torch.as_tensor(on)[pick].all()
    assert abs(((pick == 30) | (pick == 40)).float().mean() - 0.5) < 0.04
    with pytest.raises(ValueError):
        cr.draw(4, torch.as_tensor(on), torch.zeros(r.count, dtype=torch.bool), torch.rand(4, 3))


def fake_env(n=2, person=(0.6, 0.0)):
    """길은 x 축, 로봇은 원점. 참 위치를 묻는 mover_state 는 부르면 실패한다."""
    path = torch.stack((torch.arange(80) * 0.025, torch.zeros(80)), -1).expand(n, -1, -1)
    e = types.SimpleNamespace(num_envs=n, device="cpu", step_dt=DT, cap_active=True, v_cap=torch.full((n,), 0.12))
    e.arena = types.SimpleNamespace(follow_window=20)
    e.static_rects = torch.tensor([[-1.0, 0.9, 3.0, 1.0]])
    e.routes_bounds = (-1.0, -1.0, 3.0, 1.0)
    e.robot_objs = []
    e.route = torch.arange(n)
    e.r_path, e.r_cum = path, (torch.arange(80) * 0.025).expand(n, -1)
    e.r_npts, e.prog = torch.full((n,), 80), torch.zeros(n, dtype=torch.long)
    e.episode_length_buf = torch.zeros(n, dtype=torch.long)
    e.robot_pose = lambda: (torch.zeros(n, 2), torch.zeros(n))
    e.body_velocity = lambda: torch.zeros(n, 2)
    e.robot_state = lambda: []
    at = torch.tensor(person).expand(n, 1, 2)

    def objects():
        return (at, torch.zeros(n, 1), torch.zeros(n, 1, 2), torch.full((n, 1), 0.04), torch.ones(n, 1, dtype=torch.bool),
                torch.full((n, 1), vsim.PERSON))

    def lidar():
        ang = torch.deg2rad(-180.0 + torch.arange(360.0)).expand(n, -1)
        origin = torch.tensor([vsim.LIDAR_X, 0.0]).expand(n, 2)
        return pp.person_sense.tg.ray_cylinder(origin, ang, at[:, 0], 0.04).clamp(max=3.0)

    def truth():
        raise AssertionError("the rule asked for the true person")

    e.vision_objects, e.lidar_ranges, e.mover_state = objects, lidar, truth
    return e


def test_the_table_stops_for_a_tracked_person_and_never_asks_for_the_truth():
    e = fake_env()
    pilot = pp.PersonPilot(e, "track", pt.TableCfg())
    base = torch.tensor([[0.12, 0.0]] * 2)
    for k in range(100):  # 카메라가 알릴 때까지 1 s 쯤 걸리고, 그 뒤로는 추적 속도가 흔들려도 내내 선다
        e.episode_length_buf = torch.full((2,), k)
        out, less = pilot.step(base)
        assert k < 40 or (less.all() and (out[:, 0] <= 0).all()), k
    assert pilot.helped.all()  # 3 s 가 지나도 비키지 않으면 넘긴다
    assert (pilot.used.sum(-1) - 100 * DT).abs().max() < 1e-4
    pilot.reset(torch.tensor([1], dtype=torch.int32))  # Isaac 이 주는 dtype
    assert pilot.used[1].sum() == 0 and pilot.last[1, :-1].sum() > 2.9 and pilot.last[0].sum() == 0


def test_the_meter_counts_from_the_start_of_the_approach_to_a_slow_command():
    m = pp.PersonMeter(3, "cpu")
    xy, cap = torch.zeros(3, 2), torch.full((3,), 0.12)
    on = torch.ones(3, dtype=torch.bool)
    for k in range(40):
        person = torch.tensor([[1.2 - 0.02 * k, 0.0]] * 2 + [[0.5, 0.0]])
        vel = torch.tensor([[-0.4, 0.0]] * 2 + [[0.4, 0.0]])  # 셋째는 멀어진다
        v = torch.tensor([0.12 if k < 21 else 0.05, 0.12, 0.0])
        m.step(torch.full((3,), k * DT), xy, person, vel, on, v, cap)
    m.reset(torch.arange(3))
    # 1 m 안에 든 때는 k = 11 (0.98 m), 느려진 때는 k = 21
    assert m.last[0, 0] == pytest.approx(10 * DT, abs=1e-5)
    assert torch.isinf(m.last[1, 0]) and torch.isnan(m.last[2, 0])


def test_the_stop_rule_goes_on_after_its_wait_limit_until_the_person_leaves():
    rule = pr.PathStop(1, 0.5, "cpu", *pr.parse_path_stop("0.65,0.12,0.5,3.0"))
    on = torch.tensor([True])
    held = [bool(rule.step(torch.ones(1, 2), on)[1]) for _ in range(10)]
    assert held == [True] * 6 + [False] * 4
    for _ in range(2):
        rule.step(torch.ones(1, 2), ~on)
    assert bool(rule.step(torch.ones(1, 2), on)[1])  # 비켰다가 다시 오면 새로 기다린다
    free = pr.PathStop(1, 0.5, "cpu", *pr.parse_path_stop("0.65,0.12,0.5"))
    assert all(bool(free.step(torch.ones(1, 2), on)[1]) for _ in range(20))
    with pytest.raises(ValueError):
        pr.parse_path_stop("0.65,0.12,0.5,0")


def test_parse_takes_the_source_first():
    source, cfg = pp.parse("movers,stop_m=0.5")
    assert source == "movers" and cfg.stop_m == 0.5
    with pytest.raises(ValueError):
        pp.parse("stop_m=0.5")


def test_another_robot_is_known_only_as_well_as_it_localizes():
    """다른 로봇의 자리는 관제가 알려 준 값이다: 0.2 s 늦고, 그 로봇의 위치 추정만큼 틀린다 (에피소드마다 한 값)."""
    e = fake_env(n=400)
    rob = torch.tensor([[1.0, 0.5]]).expand(400, 2)
    e.robot_objs = [None]
    e.robot_state = lambda: [(rob, torch.zeros(400), torch.ones(400, dtype=torch.bool))]
    pilot = pp.PersonPilot(e, "track", pt.TableCfg())
    seen = []
    for k in range(8):
        e.episode_length_buf = torch.full((400,), k)
        pilot.due = True
        pilot.look()
        seen.append(pilot.sense.rob[0, :, 0].clone())
    off = seen[-1] - rob
    assert off.std(0).tolist() == pytest.approx([0.02, 0.02], abs=0.004) and torch.equal(seen[-1], seen[-2])
    pilot.reset(torch.tensor([0, 1]))
    for k in range(8):
        pilot.due = True
        pilot.look()
    now = pilot.sense.rob[0, :, 0] - rob
    assert not torch.allclose(now[:2], off[:2], atol=1e-4) and torch.allclose(now[2:], off[2:], atol=1e-6)


def test_a_replaced_start_forgets_the_heading_of_the_route_it_replaces():
    """섞어 배우기: 구석 · 인계에서 고른 청소 경로를 운반 경로로 바꾸면 방향도 새로 뽑는다."""
    n = 6000
    clean = torch.tensor([False] * 4 + [True] * 4)
    meets = clean.clone()
    u = torch.rand(n, 6, generator=torch.Generator().manual_seed(0))
    route = torch.full((n,), 5)  # 모두 청소 경로로 뽑힘
    route[: n // 2] = 1  # 반은 운반 경로
    yaw, yes = torch.full((n,), 9.0), torch.ones(n, dtype=torch.bool)
    r, y, corner, hand, w0 = cr.mix(route, yaw, yes, yes, torch.ones(n), clean, meets, lambda k: 0.1 * k, u)
    on = clean[r]
    kept = ~on & (torch.arange(n) < n // 2)
    fresh = ~on & ~kept
    assert abs(on.float().mean() - 0.5) < 0.03 and (r[kept] == 1).all() and set(r[fresh].tolist()) == {0, 1, 2, 3}
    assert (y[kept] == 9.0).all() and corner[kept].all() and hand[kept].all() and (w0[kept] == 1).all()
    assert (y[fresh].abs() <= math.pi).all() and y[fresh].std() > 1.6 and not corner[~kept].any() and not hand[~kept].any() and (w0[~kept] == 0).all()
    assert ((y[on] - 0.1 * r[on]).abs() <= cr.YAW_JITTER + 1e-5).all()
