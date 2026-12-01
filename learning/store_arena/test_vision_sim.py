"""Isaac 비전 잡음 모델 (vision_sim.py) 시험, Isaac 없이. 실행: python -m pytest learning/store_arena -q"""

import math
import os
import sys

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))
import task_spec as ts  # noqa: E402
import vision_sim as vs  # noqa: E402

DT = 0.05
PERSON, CART, ROBOT = (ts.VISION_KINDS.index(k) for k in ("person", "cart", "amr_pode"))
FAR = 9.0  # 라이다가 아무것도 맞히지 않은 거리


def truth_one(px, py, *, radius=0.04, half=(0.0, 0.0), oyaw=0.0, lidar=None, fov=30.0):
    """로봇 (0, 0, yaw 0) 앞의 물체 하나의 (거리, 방위, 보임)."""
    xy, yaw = torch.zeros(1, 2), torch.zeros(1)
    c = torch.tensor([[[px, py]]])
    rays = torch.full((1, 360), FAR) if lidar is None else lidar
    return vs.candidate_truth(
        xy, yaw, c, torch.tensor([[oyaw]]), torch.tensor([[half]]), torch.tensor([[radius]]),
        torch.tensor([[True]]), rays, torch.tensor([math.radians(fov)]),
    )


# ---- 참값: 거리, 방위, 화각, 거리 범위, 가림 ----
def test_cylinder_distance_is_to_its_surface_and_bearing_is_left_positive():
    d, b, ok = truth_one(0.6, 0.6 * math.tan(math.radians(20)))
    assert d.item() == pytest.approx(0.6 / math.cos(math.radians(20)) - 0.04, abs=1e-5)
    assert b.item() == pytest.approx(math.radians(20), abs=1e-5) and ok.item()
    _, b, _ = truth_one(0.6, -0.2)
    assert b.item() < 0


def test_box_distance_is_to_its_nearest_point():
    d, b, ok = truth_one(1.0, 0.0, radius=0.0, half=(0.1, 0.2))
    assert d.item() == pytest.approx(0.9, abs=1e-6) and b.item() == pytest.approx(0.0, abs=1e-6)
    d, _, _ = truth_one(1.0, 0.0, radius=0.0, half=(0.1, 0.2), oyaw=math.pi / 2)  # 돌린 박스
    assert d.item() == pytest.approx(0.8, abs=1e-6)


@pytest.mark.parametrize("deg,fov,seen", [(25, 30, True), (35, 30, False), (30.5, 31, True), (30.5, 29, False)])
def test_field_of_view(deg, fov, seen):
    r = 0.8
    _, _, ok = truth_one(r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)), radius=0.0, fov=fov)
    assert ok.item() == seen


@pytest.mark.parametrize("x,seen", [(0.10, False), (0.16, True), (1.49, True), (1.55, False)])
def test_distance_range(x, seen):
    _, _, ok = truth_one(x, 0.0, radius=0.0)
    assert ok.item() == seen


def test_occlusion_by_a_shorter_lidar_ray():
    """목표 방향 라이다 광선이 목표보다 0.05 m 넘게 짧으면 안 보인다 (라이다는 base 뒤 0.017 m)."""
    d_l = 1.0 + 0.017  # 라이다 중심에서 목표 표면까지
    for ray, seen in ((d_l - 0.04, True), (d_l - 0.06, False), (FAR, True)):
        lidar = torch.full((1, 360), FAR)
        lidar[0, 180] = ray  # 정면 레이
        _, _, ok = truth_one(1.0, 0.0, radius=0.0, lidar=lidar)
        assert ok.item() == seen, ray


def test_inactive_objects_are_not_seen():
    xy, yaw = torch.zeros(1, 2), torch.zeros(1)
    _, _, ok = vs.candidate_truth(
        xy, yaw, torch.tensor([[[0.5, 0.0]]]), torch.zeros(1, 1), torch.zeros(1, 1, 2),
        torch.full((1, 1), 0.04), torch.tensor([[False]]), torch.full((1, 360), FAR),
        torch.tensor([math.radians(30)]),
    )
    assert not ok.item()


# ---- 시간 모델: 지연, 주기, 놓침, 목표 고르기, 나이 ----
def model(n=1, k=2, seed=0):
    m = vs.VisionModel(n, k, DT, "cpu", seed)
    m.reset(torch.arange(n))
    return m


def fix(m, *, delay_steps=4, rate=20.0, miss=0.0, p_pc=0.0, p_rc=0.0, sigma=False):
    """매개변수를 정해진 값으로 (시험용). rate 20 Hz 면 매 스텝 촬영."""
    m.delay_steps[:] = delay_steps
    m.rate[:] = rate
    m.acc[:] = 0.0
    m.miss[:] = miss
    m.p_person_cart[:] = p_pc
    m.p_robot_cart = p_rc
    if not sigma:
        m.bearing_sigma, m.dist_sigma = 0.0, 0.0


def run(m, frames):
    """frames: 스텝마다 (거리 (K,), 방위 (K,), 보임 (K,), 종류 (K,)). 반환: 스텝별 (있음, 종류, 거리, 방위, 나이)."""
    out = []
    for s, (d, b, ok, kd) in enumerate(frames):
        res = m.step(
            torch.tensor([s]), torch.tensor([d], dtype=torch.float32),
            torch.tensor([b], dtype=torch.float32), torch.tensor([ok]), torch.tensor([kd]),
        )
        out.append(tuple(x[0].item() for x in res))
    return out


ONE = ([0.8, 1.0], [0.1, 0.0], [True, False], [PERSON, CART])


def test_first_detection_arrives_after_the_delay_with_its_age():
    m = model()
    fix(m, delay_steps=4)
    out = run(m, [ONE] * 8)
    assert [o[0] for o in out] == [False] * 4 + [True] * 4
    has, kind, dist, bearing, age = out[4]
    assert kind == PERSON and dist == pytest.approx(0.8) and bearing == pytest.approx(0.1)
    assert age == pytest.approx(4 * DT)


def test_delay_draw_rounds_to_the_nearest_control_step():
    m = vs.VisionModel(4000, 1, DT, "cpu", 3)
    m.reset(torch.arange(4000))
    assert int(m.delay_steps.min()) == 2 and int(m.delay_steps.max()) == 8
    assert m.delay_s.min() >= 0.1 and m.delay_s.max() <= 0.4
    assert (torch.round(m.delay_s / DT).long() == m.delay_steps).all()
    assert (m.delay_steps.float() * DT).mean().item() == pytest.approx(0.25, abs=0.01)
    for name, (lo, hi) in (("rate", vs.RATE_HZ), ("miss", vs.MISS_PROB), ("p_person_cart", vs.PERSON_CART_PROB)):
        x = getattr(m, name)
        assert x.min() >= lo and x.max() <= hi and x.max() - x.min() > 0.9 * (hi - lo)
    fov = torch.rad2deg(m.fov_half)
    assert fov.min() >= 29.0 and fov.max() <= 31.0


def test_ten_hertz_captures_every_other_step_and_holds_between():
    m = model()
    fix(m, delay_steps=2, rate=10.0)
    frames = [([0.3 + 0.1 * s, 1.0], [0.0, 0.0], [True, False], [PERSON, CART]) for s in range(10)]
    out = run(m, frames)
    # 촬영은 1, 3, 5, 7, 9 스텝 (acc 0 에서 0.5 씩), 2 스텝 늦게 나옴, 사이에는 마지막 값
    assert [o[0] for o in out[:3]] == [False] * 3
    assert [round(o[2], 3) for o in out[3:]] == [0.4, 0.4, 0.6, 0.6, 0.8, 0.8, 1.0]
    assert [round(o[4], 3) for o in out[3:]] == [0.1, 0.15] * 3 + [0.1]


def test_a_missed_frame_keeps_the_held_target_and_its_age_grows():
    m = model()
    fix(m, delay_steps=2)
    run(m, [ONE] * 3)  # 스텝 2 에 첫 탐지
    m.miss[:] = 1.0
    out = run_from(m, 3, [ONE] * 12)
    assert all(o[0] for o in out)
    ages = [o[4] for o in out]
    assert ages == sorted(ages) and ages[-1] == pytest.approx(14 * DT)
    v = ts.vision_block(*(torch.tensor([x]) for x in out[-1]))
    assert torch.equal(v, torch.zeros(1, 8))  # 0.5 s 넘어 만료


def run_from(m, s0, frames):
    out = []
    for s, (d, b, ok, kd) in enumerate(frames, start=s0):
        res = m.step(
            torch.tensor([s]), torch.tensor([d], dtype=torch.float32),
            torch.tensor([b], dtype=torch.float32), torch.tensor([ok]), torch.tensor([kd]),
        )
        out.append(tuple(x[0].item() for x in res))
    return out


def test_a_frame_with_nothing_in_view_drops_the_target():
    m = model()
    fix(m, delay_steps=2)
    gone = ([0.8, 1.0], [0.1, 0.0], [False, False], [PERSON, CART])
    out = run(m, [ONE] * 3 + [gone] * 4)
    assert out[2][0] and out[4][0] and not out[5][0] and not out[6][0]


def test_the_held_target_stays_unless_a_new_one_is_over_7cm_nearer():
    m = model()
    fix(m, delay_steps=1)
    a = ([0.80, 1.0], [0.1, -0.2], [True, False], [PERSON, CART])
    keep = ([0.80, 0.74], [0.1, -0.2], [True, True], [PERSON, CART])  # 0.06 m 가까움: 유지
    swap = ([0.80, 0.72], [0.1, -0.2], [True, True], [PERSON, CART])  # 0.08 m 가까움: 바꿈
    out = run(m, [a, a, keep, keep, swap, swap])
    assert out[3][1] == PERSON and out[5][1] == CART and out[5][2] == pytest.approx(0.72)
    # 붙잡은 목표가 화각에서 사라지면 가장 가까운 것
    m2 = model()
    fix(m2, delay_steps=1)
    lost = ([0.80, 0.79], [0.1, -0.2], [False, True], [PERSON, CART])
    out = run(m2, [a, a, lost, lost])
    assert out[3][1] == CART


def test_first_pick_is_the_nearest():
    m = model()
    fix(m, delay_steps=1)
    two = ([0.90, 0.85], [0.1, -0.2], [True, True], [PERSON, CART])
    assert run(m, [two, two])[1][1] == CART


def test_misclassification_swaps_person_and_cart_and_robot_to_cart():
    m = model(k=1)
    fix(m, delay_steps=1, p_pc=1.0)
    f = lambda kd: ([0.5], [0.0], [True], [kd])  # noqa: E731
    assert run(m, [f(PERSON)] * 2)[1][1] == CART
    m = model(k=1)
    fix(m, delay_steps=1, p_pc=1.0)
    assert run(m, [f(CART)] * 2)[1][1] == PERSON
    m = model(k=1)
    fix(m, delay_steps=1, p_rc=1.0)
    assert run(m, [f(ROBOT)] * 2)[1][1] == CART
    m = model(k=1)
    fix(m, delay_steps=1, p_rc=1.0)
    assert run(m, [f(CART)] * 2)[1][1] == ROBOT
    m = model(k=1)
    fix(m, delay_steps=1)
    assert run(m, [f(ROBOT)] * 2)[1][1] == ROBOT


def test_rates_of_miss_and_misclassification_on_a_batch():
    n = 20000
    m = vs.VisionModel(n, 1, DT, "cpu", 1)
    m.reset(torch.arange(n))
    m.delay_steps[:] = 1
    m.rate[:] = 20.0
    m.acc[:] = 0.0
    m.miss[:] = 0.2
    m.p_person_cart[:] = 0.1
    z = lambda v, dt=torch.float32: torch.full((n, 1), v, dtype=dt)  # noqa: E731
    args = (z(0.5), z(0.0), torch.ones(n, 1, dtype=torch.bool), torch.full((n, 1), PERSON))
    m.step(torch.zeros(n, dtype=torch.long), *args)
    has, kind, _, _, _ = m.step(torch.ones(n, dtype=torch.long), *args)
    assert has.float().mean().item() == pytest.approx(0.8, abs=0.015)
    assert (kind[has] == CART).float().mean().item() == pytest.approx(0.1, abs=0.01)


def test_noise_has_the_planned_spread():
    n = 20000
    m = vs.VisionModel(n, 1, DT, "cpu", 2)
    m.reset(torch.arange(n))
    m.delay_steps[:] = 1
    m.rate[:] = 20.0
    m.acc[:] = 0.0
    m.miss[:] = 0.0
    m.p_person_cart[:] = 0.0
    z = lambda v: torch.full((n, 1), v)  # noqa: E731
    args = (z(0.5), z(0.0), torch.ones(n, 1, dtype=torch.bool), torch.full((n, 1), CART))
    m.step(torch.zeros(n, dtype=torch.long), *args)
    _, _, d, b, _ = m.step(torch.ones(n, dtype=torch.long), *args)
    assert d.std().item() == pytest.approx(0.01, rel=0.05)
    assert b.std().item() == pytest.approx(math.radians(2.0), rel=0.05)


def test_reset_clears_the_held_target_and_the_buffer():
    m = model()
    fix(m, delay_steps=2)
    run(m, [ONE] * 4)
    m.reset(torch.tensor([0]))
    fix(m, delay_steps=2)
    out = run(m, [ONE] * 2)
    assert not out[0][0] and not out[1][0]


def test_stale_buffer_entries_from_before_a_jump_are_not_delivered():
    """학습의 init_at_random_ep_len 처럼 에피소드 스텝이 뛰면 옛 칸을 내지 않는다."""
    m = model()
    fix(m, delay_steps=2)
    run(m, [ONE] * 2)  # 스텝 0, 1 촬영 (아직 안 나옴)
    out = run_from(m, 500, [ONE])
    assert not out[0][0]


# ---- 난수: 따로 된 생성기 ----
def test_the_model_does_not_touch_the_global_random_stream():
    torch.manual_seed(123)
    before = torch.get_rng_state()
    m = vs.VisionModel(64, 3, DT, "cpu", 7)
    m.reset(torch.arange(64))
    for s in range(20):
        m.step(torch.full((64,), s), torch.rand(64, 3, generator=torch.Generator().manual_seed(s)),
               torch.zeros(64, 3), torch.ones(64, 3, dtype=torch.bool), torch.zeros(64, 3, dtype=torch.long))
    m.reset(torch.arange(0, 64, 2))
    assert torch.equal(torch.get_rng_state(), before)


def test_same_seed_same_outputs():
    def go(seed):
        m = vs.VisionModel(32, 2, DT, "cpu", seed)
        m.reset(torch.arange(32))
        g = torch.Generator().manual_seed(0)
        res = []
        for s in range(30):
            d = 0.3 + torch.rand(32, 2, generator=g)
            res.append(torch.cat([x.float()[:, None] for x in m.step(
                torch.full((32,), s), d, torch.zeros(32, 2), d < 1.0, torch.zeros(32, 2, dtype=torch.long))], 1))
        return torch.stack(res)

    assert torch.equal(go(5), go(5)) and not torch.equal(go(5), go(6))


def test_an_age_of_exactly_ten_steps_is_still_valid():
    """나이는 스텝 차이 × dt 로 센다: 스텝 21 에 스텝 11 촬영분은 정확히 0.5 s 라 유효 (float32 오차로 만료 안 됨)."""
    m = model()
    fix(m, delay_steps=2)
    run(m, [ONE] * 14)  # 스텝 13 에 스텝 11 촬영분 도착
    m.miss[:] = 1.0
    out = run_from(m, 14, [ONE] * 8)  # 스텝 14..21
    has, kind, dist, bearing, age = out[-1]
    assert age == 0.5
    v = ts.vision_block(torch.tensor([has]), torch.tensor([kind]), torch.tensor([dist]),
                        torch.tensor([bearing]), torch.tensor([age], dtype=torch.float32))
    assert v[0, 0] == 1.0 and v[0, 7] == 1.0