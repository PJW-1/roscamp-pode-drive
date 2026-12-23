"""person_table 시험 (Isaac 없이)."""

import os
import sys

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import person_table as pt  # noqa: E402

DT = 0.05
C = pt.TableCfg()
WALLS = torch.tensor([[-1.0, 0.25, 3.0, 0.3], [-1.0, -0.3, 3.0, -0.25]])  # 폭 0.5 m 통로


def lane(n=1):
    path = torch.stack((torch.arange(80) * 0.025, torch.zeros(80)), -1).expand(n, -1, -1)
    return path, (torch.arange(80) * 0.025).expand(n, -1), torch.full((n,), 80), torch.zeros(n, dtype=torch.long)


def drive(t, person, vel, points=None, known=True, base=(0.12, 0.0)):
    n = t.n
    pts = torch.full((n, 360, 2), 1e6) if points is None else points
    return t.step(torch.tensor([base]).expand(n, 2), *lane(n), torch.zeros(n, 2), torch.zeros(n), torch.full((n,), 0.12),
                  torch.tensor([person]).expand(n, 2), torch.tensor([vel]).expand(n, 2), torch.full((n,), known), pts)


def ring(points):
    """점 (K, 2) 을 360 레이 자리에 고르게 채움 (n = 1)."""
    p = torch.tensor(points)
    return p[torch.arange(360) * len(p) // 360][None]


def test_a_person_standing_on_the_path_stops_the_robot_though_the_tracked_speed_wobbles():
    t = pt.PersonTable(1, DT, "cpu", WALLS)
    gen = torch.Generator().manual_seed(0)
    for k in range(100):
        v = 0.05 * torch.randn(2, generator=gen)
        p = torch.tensor([0.45, 0.0]) + 0.01 * torch.randn(2, generator=gen)
        out = drive(t, p.tolist(), v.tolist())
        assert out[0, 0] <= 0, (k, pt.NAMES[t.mode[0]])
    assert t.help[0]


def test_a_person_seen_walking_across_is_judged_by_the_strip_and_forgotten_as_a_walker_when_they_stay():
    t = pt.PersonTable(1, DT, "cpu", WALLS)
    y = -0.2
    for _ in range(40):
        y += 0.1 * DT
        drive(t, (0.45, y), (0.0, 0.1))
    assert t.walks[0]
    for _ in range(round(C.stay_s / DT) + 40):
        out = drive(t, (0.45, y), (0.0, 0.0))
    assert not t.walks[0] and out[0, 0] <= 0  # y = 0: 길 위에 선 사람
    t.reset(torch.tensor([0]))
    assert t.anchor[0, 0] > 1e5 and t.stay[0] == 0


def evade(points, person, through=False, base=(0.12, 0.0)):
    t = pt.PersonTable(1, DT, "cpu", WALLS)
    p = torch.tensor([person])
    px, py = p[:, 0:1].expand(1, len(t.t)), p[:, 1:2].expand(1, len(t.t))
    zero = torch.zeros_like(px)
    stand = pt.box_gap(px, py, zero, zero, zero, C) - C.person_r
    x, y, a = pt.roll(torch.tensor([[base[0]]]), torch.tensor([[base[1]]]), t.t)
    go = pt.box_gap(px, py, x, y, a, C) - C.person_r
    return t._evade(torch.tensor([0]), points, torch.zeros(1, 2), torch.zeros(1), p, torch.tensor([True]), px, py, stand,
                    torch.tensor([0.12]), torch.tensor([through]), go)


def test_boxed_in_on_all_sides_it_hands_over_even_while_crossing():
    tight = ring([(0.05, 0.03 * k) for k in range(-2, 3)] + [(-0.085, 0.03 * k) for k in range(-2, 3)]
                 + [(0.03 * k, 0.058) for k in range(-2, 2)] + [(0.03 * k, -0.058) for k in range(-2, 2)])
    pick, stuck = evade(tight, (0.10, 0.0), through=True)  # 사람이 바로 앞: 그대로 가면 더 나빠진다
    assert pick[0] == -1 and stuck[0]
    pick, stuck = evade(tight, (-0.12, 0.0), through=True)  # 사람이 뒤에: 그대로 지나가는 것이 낫다
    assert pick[0] == -2 and not stuck[0]


def test_touching_a_wall_it_does_not_push_further_into_it():
    behind = ring([(-0.0745, 0.02 * k) for k in range(-2, 3)])
    pick, _ = evade(behind, (0.10, 0.0))
    assert pick[0] < 0 or pt.PersonTable(1, DT, "cpu", WALLS).cand[pick[0], 0] >= 0


def test_the_gap_is_negative_inside_the_footprint():
    z = torch.zeros(1)
    assert abs(pt.box_gap(torch.tensor([0.0]), z, z, z, z, C).item() + 0.0387) < 1e-6
    assert abs(pt.box_gap(torch.tensor([0.0487]), z, z, z, z, C).item() - 0.01) < 1e-6
