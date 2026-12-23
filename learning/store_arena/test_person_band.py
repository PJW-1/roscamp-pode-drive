"""person_band.py (사람이 지나갈 띠 앞에서 서는 규칙) 시험. 실행: python -m pytest learning/store_arena -q"""

import math
import os
import sys

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))
import arena_spec as A  # noqa: E402
import person_band as B  # noqa: E402

T = torch.tensor
DT = 0.05
# 로봇 길: x 축. 사람은 x = 1 에서 y 방향으로 건너고, 벽은 y = +-0.5 바깥
PATH = T([[(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (2.0, 0.0)]])
CUM, NPTS = T([[0.0, 0.5, 1.0, 2.0]]), T([4])
WALLS = [(-1.0, 0.5, 3.0, 0.6), (-1.0, -0.6, 3.0, -0.5)]
FRONT = B.FOOT_X[1] + 0.04 + 0.02  # 띠 구간이 시작되는 로봇 위치에서 사람 길까지


def rule(**kv):
    return B.BandRule(1, DT, "cpu", WALLS, B.replace(B.BandSpec(), **kv))


def step(r, x, person, vel, known=True, v=0.1):
    prog = T([int((CUM[0] <= x).sum()) - 1])
    out, hold = r.step(T([[v, 0.3]]), PATH, CUM, NPTS, prog, T([[x, 0.0]]), T([0.0]), T([0.12]),
                       T([person]), T([vel]), T([known]))
    assert torch.equal(out[0], torch.zeros(2) if hold[0] else T([v, 0.3]))
    return bool(hold[0])


def test_footprint_and_clearance_match_the_arena():
    a = A.ArenaSpec()
    assert tuple(a.footprint_x) == B.FOOT_X and tuple(a.footprint_y) == B.FOOT_Y
    g = torch.Generator().manual_seed(0)
    xy, yaw, p = torch.rand(200, 2, generator=g), 6 * torch.rand(200, generator=g), torch.rand(200, 2, generator=g)
    c, half = A.footprint_box(xy, yaw, a.footprint_x, a.footprint_y)
    assert torch.allclose(B.segment_clearance(xy, yaw, p, p), A.cylinder_clearance(c, yaw, half, p, 0.0), atol=1e-5)
    q = torch.rand(200, 2, generator=g)
    s = torch.linspace(0, 1, 2001)[:, None, None]
    pts = p + s * (q - p)
    want = torch.stack([B.segment_clearance(xy, yaw, x, x) for x in pts]).amin(0)
    assert torch.allclose(B.segment_clearance(xy, yaw, p, q), want, atol=2e-3)


def test_free_length_stops_at_the_inflated_wall_and_skips_a_wall_it_starts_in():
    w = T(WALLS)
    d = B.free_length(T([[1.0, 0.0], [1.0, 0.0], [1.0, 0.48]]), T([[0.0, 1.0], [1.0, 0.0], [0.0, 1.0]]), w, 0.04)
    assert d.tolist() == pytest.approx([0.46, 5.0, 5.0], abs=1e-5)


def test_stops_only_at_the_strip():
    r = rule()
    assert not step(r, 1.0 - FRONT - 0.10, (1.0, -0.05), (0.0, 0.08))  # 띠 구간까지 10 cm: 아직 정하지 않음
    assert step(r, 1.0 - FRONT - 0.03, (1.0, -0.05), (0.0, 0.08))


def test_goes_behind_a_person_who_leaves_and_waits_for_one_who_comes():
    r = rule()
    x = 1.0 - FRONT - 0.03
    assert not step(r, x, (1.0, 0.12), (0.0, 0.08))
    r = rule()
    assert step(r, x, (1.0, 0.3), (0.0, -0.10))


def test_never_stops_inside_the_strip():
    r = rule()
    assert not step(r, 1.0 - FRONT + 0.02, (1.0, -0.2), (0.0, 0.1))


def test_a_known_turning_place_brings_the_person_back_early():
    """y = 0.15 에서 돌아서는 것을 본 사람: 벽 (0.46) 까지 간다고 보지 않는다."""
    r = rule()
    for y, v in ((0.05, 0.1), (0.10, 0.1), (0.15, 0.0), (0.14, -0.1), (0.0, -0.1), (-0.15, 0.0), (-0.14, 0.1), (0.0, 0.1)):
        step(r, 0.5, (1.0, y), (0.0, v))
    x = 1.0 - FRONT - 0.03
    assert step(r, x, (1.0, 0.13), (0.0, 0.1))
    assert not step(rule(), x, (1.0, 0.13), (0.0, 0.1))  # 처음 본 사람은 벽까지 간다고 봄


def test_a_person_seen_from_the_middle_may_turn_where_first_seen():
    """y = 0.05 에서 걷는 것을 처음 봄 → -0.15 에서 돌아섬 → 다시 위로. 위쪽 끝은 본 적이 없다: 벽 (0.46) 이 아니라 0.05 부터."""
    walk = ((0.05, -0.1), (0.0, -0.1), (-0.15, 0.0), (-0.14, 0.1), (0.02, 0.1))
    held = []
    for k in (0, 1):
        r = rule(from_seen=k)
        for y, v in walk:
            step(r, 0.5, (1.0, y), (0.0, v))
        held.append(step(r, 1.0 - FRONT - 0.03, (1.0, 0.13), (0.0, 0.1)))
    assert held == [False, True]


def test_a_person_never_seen_turning_may_turn_at_any_time_only_when_asked():
    held = [step(rule(from_seen=k), 1.0 - FRONT - 0.03, (1.0, 0.12), (0.0, 0.08)) for k in (0, 1, 2)]
    assert held == [False, False, True]


def test_speed_margin_counts_both_ways():
    x = 1.0 - FRONT - 0.03
    assert not step(rule(), x, (1.0, 0.10), (0.0, 0.10)) and not step(rule(speed_frac=0.3), x, (1.0, 0.10), (0.0, 0.10))
    seen = []
    for f in (0.0, 0.3):  # 0.2 에서 돌아서는 사람: 빠르면 다 지나기 전에 돌아온다
        r = rule(speed_frac=f)
        for y, v in ((0.05, 0.1), (0.2, 0.0), (0.19, -0.1), (-0.2, 0.0), (-0.19, 0.1), (0.0, 0.1)):
            step(r, 0.5, (1.0, y), (0.0, v))
        seen.append([step(r, x, (1.0, round(float(y), 3)), (0.0, 0.1)) for y in torch.arange(0.05, 0.11, 0.01)])
    assert sum(seen[1]) > sum(seen[0])


def test_slow_samples_around_a_turn_do_not_drag_the_speed_down():
    out = []
    for gain in (1.0, 0.2):
        r = rule(slow_gain=gain)
        for y, v in ((0.0, 0.1), (0.01, 0.1), (0.02, 0.05), (0.02, 0.04), (0.02, -0.04), (0.02, -0.05), (0.01, -0.06)):
            for _ in range(3):
                step(r, 0.5, (1.0, y), (0.0, v))
        out.append(float(r.speed[0]))
    assert out[0] < 0.08 < 0.09 < out[1] <= 0.1


def test_rest_counts_from_when_the_person_reached_the_end():
    """끝 (0.15) 에 닿은 지 rest_s 가 지났으면 (아직 속도가 그대로로 보여도) 바로 돌아올 수 있다고 본다."""
    x, held = 1.0 - FRONT - 0.03, []
    for once in (0.0, 1.0):
        r = rule(rest_s=0.5, rest_once=once)
        for y, v in ((0.05, 0.1), (0.15, 0.0), (0.14, -0.1), (-0.15, 0.0), (-0.14, 0.1), (0.0, 0.1)):
            step(r, 0.5, (1.0, y), (0.0, v))
        held.append([step(r, x, (1.0, 0.15), (0.0, 0.1)) for _ in range(12)])
    assert held[0][0] == held[1][0] and held[0][-1] == held[0][0]
    assert (r._reach(torch.tensor([[2.0]]), 0.1, torch.zeros(1), torch.zeros(1), torch.ones(1))[0][0, 0, 1] < 0.0)


def test_a_person_resting_at_the_end_may_start_at_any_time():
    """끝에서 쉬는 자리가 기억한 자리와 조금 달라도, 움직이지 않는다고 읽지 않는다."""
    r = rule()
    for y, v in ((0.0, 0.1), (0.128, 0.1), (0.13, 0.0), (0.128, -0.1), (0.0, -0.1), (-0.12, -0.1), (-0.12, 0.1), (0.0, 0.1)):
        step(r, 0.5, (1.0, y), (0.0, v))
    assert step(r, 1.0 - FRONT - 0.03, (1.0, 0.132), (0.0, 0.0))


def test_someone_who_never_walked_or_walks_along_the_path_is_left_to_the_policy():
    x = 1.0 - FRONT - 0.03
    assert not step(rule(), x, (1.0, 0.0), (0.0, 0.0))
    assert not step(rule(), x, (1.0, 0.0), (0.1, 0.02))


def test_unseen_person_widens_until_forgotten():
    r = rule(memory_s=1.0)
    x = 1.0 - FRONT - 0.03
    assert step(r, x, (1.0, -0.02), (0.0, 0.05))
    held = [step(r, x, (0.0, 0.0), (0.0, 0.0), known=False) for _ in range(30)]
    assert all(held[:19]) and not any(held[22:])


def test_vision_settings_wait_for_the_far_end_and_for_a_steady_answer():
    r = rule(need_turn=1.0)
    x = 1.0 - FRONT - 0.03
    assert step(r, x, (1.0, 0.12), (0.0, 0.08))  # 반대쪽 끝을 아직 못 봄
    r = rule(confirm_s=0.1)
    assert [step(r, x, (1.0, 0.12 + 0.004 * i), (0.0, 0.08)) for i in range(4)] == [True, True, False, False]


def test_a_crossing_already_started_stops_again_when_the_unseen_person_may_be_back():
    r = rule(stop_m=0.3)
    x = 1.0 - FRONT - 0.10
    assert not step(r, x, (1.0, 0.05), (0.0, 0.1)) and r.going[0]
    held = [step(r, x, (0.0, 0.0), (0.0, 0.0), known=False) for _ in range(110)]
    assert not any(held[:40]) and any(held)  # 벽에서 바로 돌아왔을 수 있는 때부터


def test_a_pause_does_not_count_as_having_seen_the_far_end():
    r = rule(need_turn=1.0)
    x = 1.0 - FRONT - 0.03
    step(r, 0.5, (1.0, 0.40), (0.0, 0.03 + 1e-4))
    assert step(r, x, (1.0, 0.45), (0.0, 0.0))


def test_a_forgotten_person_leaves_no_turning_places():
    r = rule(memory_s=0.5)
    for y, v in ((0.05, 0.1), (0.15, 0.0), (0.14, -0.1)):
        step(r, 0.5, (1.0, y), (0.0, v))
    assert r.turned.any()
    for _ in range(12):
        step(r, 0.5, (0.0, 0.0), (0.0, 0.0), known=False)
    assert not r.has[0] and not r.turned.any()


def test_someone_seen_standing_long_ago_and_now_walking_did_not_turn_here():
    r = rule()
    for _ in range(10):
        step(r, 0.5, (1.0, 0.2), (0.0, 0.0))
    for _ in range(20):
        step(r, 0.5, (0.0, 0.0), (0.0, 0.0), known=False)
    step(r, 0.5, (1.0, 0.0), (0.0, -0.1))
    assert r.has[0] and not r.turned.any()
    r = rule()  # 서 있는 것을 보다가 걷기 시작했으면 그 자리가 끝
    for v in [0.0] * 10 + [-0.1]:
        step(r, 0.5, (1.0, 0.2), (0.0, v))
    assert r.turned.sum() == 1


def reach(rest, t, near=0.2, moving=True):
    """걷는 사람 (0.1 m/s, +y, 앞쪽 끝까지 near m) 이 t 초 뒤 있을 수 있는 구간 [y0, y1], slack 없이."""
    r = rule(rest_s=rest)
    r.p, r.u, r.speed, r.moving = T([[0.0, 0.0]]), T([[0.0, 1.0]]), T([0.1]), T([moving])
    lo, hi = r._reach(T([[t]]), 0.0, T([near]), T([near]), T([1.0]))
    return lo[0, 0, 1].item(), hi[0, 0, 1].item()


def test_a_person_rests_at_the_end_before_walking_back():
    assert reach(0.0, 1.0) == pytest.approx((0.1, 0.1), abs=1e-6)  # 끝에 닿기 전에는 쉬는 시간과 상관없음
    assert reach(0.5, 1.0) == pytest.approx((0.1, 0.1), abs=1e-6)
    assert reach(0.0, 3.0) == pytest.approx((0.1, 0.2), abs=1e-6)  # 2 s 에 닿고 바로 돌아서면 3 s 에 0.1
    assert reach(0.5, 3.0) == pytest.approx((0.15, 0.2), abs=1e-6)  # 0.5 s 쉬면 아무리 일러도 0.15
    assert reach(0.5, 2.3) == pytest.approx((0.2, 0.2), abs=1e-6)  # 쉬는 동안은 끝에 있음
    assert reach(0.5, 1.0, moving=False) == pytest.approx((-0.1, 0.1), abs=1e-6)  # 이미 멈춘 사람은 바로 걸을 수 있음


def test_reset_forgets_the_person():
    r = rule()
    x = 1.0 - FRONT - 0.03
    assert step(r, x, (1.0, -0.05), (0.0, 0.08))
    r.reset(T([0]))
    assert not r.has[0] and not r.turned.any() and r.held_s[0] == 0
    assert not step(r, x, (0.0, 0.0), (0.0, 0.0), known=False)


def track(speed_at, seconds, delay=4, every=2, noise=0.0, seed=0):
    """서 있는 로봇 (원점, +x) 이 x = 0.5 에서 y 로 걷는 사람을 보는 PersonFit."""
    g = torch.Generator().manual_seed(seed)
    f, y, ys = B.PersonFit(1, DT, 32, "cpu", 0.04), 0.0, []
    for i in range(round(seconds / DT)):
        ys.append(y)
        src = max(i - delay, 0)
        c = T([0.5, ys[src]])
        d, b = c.norm() - 0.04 + noise * torch.randn(1, generator=g), torch.atan2(c[1], c[0])[None]
        f.step(T([i]), torch.zeros(1, 2), torch.zeros(1), T([i % every == 0 and i >= delay]), T([src]), d.reshape(1), b)
        y += speed_at(i * DT) * DT
    return f, ys, i


def test_fit_gives_the_position_now_despite_the_delay():
    f, ys, i = track(lambda t: 0.1, 2.0)
    p, v, ok = f.now(T([i]))
    assert ok[0] and p[0].tolist() == pytest.approx([0.5, ys[i]], abs=2e-3) and v[0].tolist() == pytest.approx([0.0, 0.1], abs=2e-3)


def test_fit_sees_a_turn_within_a_second():
    f, _, i = track(lambda t: 0.1 if t < 2.0 else -0.1, 3.0)
    assert float(f.now(T([i]))[1][0, 1]) < -0.08


def test_fit_is_unknown_without_fresh_detections():
    f, _, i = track(lambda t: 0.1, 2.0)
    assert f.now(T([i + 5]))[2][0] and not f.now(T([i + 11]))[2][0]
    f.reset(T([0]))
    p, v, ok = f.now(T([i]))
    assert not ok[0] and not p.any() and not v.any()


def test_fit_started_late_has_the_pose_of_the_frames_already_taken():
    f = B.PersonFit(1, DT, 32, "cpu", 0.04)
    f.start(T([[0.3, 0.2]]), T([0.0]))
    f.step(T([4]), T([[0.3, 0.2]]), T([0.0]), T([True]), T([0]), T([0.46]), T([0.0]))
    assert f.z[0, 0].tolist() == pytest.approx([0.8, 0.2], abs=1e-5)


def test_the_known_column_can_be_replaced_without_touching_the_rest():
    r = rule()
    assert step(r, 1.0 - FRONT - 0.03, (1.0, -0.05), (0.0, 0.08))
    before = r.state.clone()
    r.set_known(T([False]))
    assert before[0].tolist() == [True, True, False, False, True] and r.state[0].tolist() == [True, False, False, False, True]


def test_parse():
    assert B.parse_band("true") == ("true", B.BandSpec())
    assert B.parse_band("watch,rest_s=0.5") == ("watch", B.replace(B.BandSpec(), rest_s=0.5))
    src, spec = B.parse_band("vision,stop_m=0.3")
    assert src == "vision" and spec.stop_m == 0.3 and spec.need_turn == 1.0
    for bad in ("", "seen", "true,stop=1", "true,stop_m"):
        with pytest.raises(ValueError):
            B.parse_band(bad)
    assert math.isfinite(spec.reach_m)
