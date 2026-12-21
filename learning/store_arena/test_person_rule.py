"""person_rule.py (길 위 사람 판정, 정지 규칙) 과 R3 보상 항 시험. 실행: python -m pytest learning/store_arena -q"""

import dataclasses
import os
import sys

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))
import arena_spec as A  # noqa: E402
import person_rule as P  # noqa: E402
import social_reward as S  # noqa: E402

T = torch.tensor


def line(points, pad=0):
    """경로 하나를 (path, cum, npts) 묶음으로. pad 는 끝점을 되풀이한 칸 수."""
    p = T(points, dtype=torch.float32)
    cum = torch.cat((torch.zeros(1), (p[1:] - p[:-1]).norm(dim=-1).cumsum(0)))
    n = len(p)
    p = torch.cat((p, p[-1:].expand(pad, 2)))
    cum = torch.cat((cum, cum[-1:].expand(pad)))
    return p[None], cum[None], T([n])


def along(points, robot, person, prog=0, side=0.12, reach=0.65, pad=0):
    path, cum, npts = line(points, pad)
    a, on = P.ahead_on_path(path, cum, npts, T([prog]), T([robot]), T([person]), side, reach)
    return float(a[0]), bool(on[0])


STRAIGHT = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (2.0, 0.0)]


# ---- 길 위 사람: 실물 person_watch.along_on 과 같은 판정 ----
def test_person_ahead_on_the_path_is_measured_along_it():
    a, on = along(STRAIGHT, (0.1, 0.02), (0.6, 0.05))
    assert on and a == pytest.approx(0.5, abs=1e-5)


def test_person_beside_or_beyond_the_reach_is_not_on_the_path():
    assert not along(STRAIGHT, (0.1, 0.0), (0.6, 0.13))[1]
    assert not along(STRAIGHT, (0.1, 0.0), (0.8, 0.0))[1]
    assert along(STRAIGHT, (0.1, 0.0), (0.74, 0.0))[1]


def test_person_behind_the_robot_is_not_ahead():
    assert not along(STRAIGHT, (1.0, 0.0), (0.7, 0.0), prog=2)[1]


def test_distance_follows_a_corner():
    pts = [(0.0, 0.0), (0.3, 0.0), (0.3, 0.3)]
    a, on = along(pts, (0.1, 0.0), (0.3, 0.2))
    assert on and a == pytest.approx(0.4, abs=1e-5)


def test_padded_points_do_not_count():
    assert not along(STRAIGHT[:2], (0.1, 0.0), (0.7, 0.0), pad=3)[1]


def test_same_answer_as_the_real_rule():
    sys.path.insert(0, os.path.join(HERE, "..", "..", "pode", "pode_fsm"))
    geometry = pytest.importorskip("pode_fsm.geometry")
    watch = pytest.importorskip("pode_fsm.person_watch")
    g = torch.Generator().manual_seed(3)
    seen = 0
    for _ in range(300):
        steps = torch.rand(6, 2, generator=g) * 0.4 + T([0.02, -0.2])
        pts = steps.cumsum(0)
        real = geometry.Polyline([tuple(p) for p in pts.tolist()])
        k = int(torch.randint(0, 4, (1,), generator=g))
        f = float(torch.rand(1, generator=g))
        robot = pts[k] + f * (pts[k + 1] - pts[k])
        here = real._s[k] + f * float((pts[k + 1] - pts[k]).norm())
        person = robot + (torch.rand(2, generator=g) - 0.4) * 0.9
        want = watch.along_on(real, here, tuple(person.tolist()), 0.12, 0.65)
        a, on = along(pts.tolist(), robot.tolist(), person.tolist(), prog=k)
        assert on == (want is not None)
        if on:
            seen += 1
            assert a == pytest.approx(want, abs=1e-4)
    assert seen > 30


# ---- 정지 규칙: 보이면 바로 서고, clear_s 동안 안 보이면 다시 감 ----
def test_path_stop_holds_until_clear_for_long_enough():
    rule = P.PathStop(2, 0.05, "cpu", 0.65, 0.12, 0.15)
    target = T([[0.12, 0.5], [0.12, 0.5]])
    out, blocked = rule.step(target, T([False, False]))
    assert not blocked.any() and torch.equal(out, target)
    out, blocked = rule.step(target, T([True, False]))
    assert blocked.tolist() == [True, False]
    assert out[0].tolist() == [0.0, 0.0] and torch.equal(out[1], target[1])
    held = [bool(rule.step(target, T([False, False]))[1][0]) for _ in range(4)]
    assert held == [True, True, False, False]  # 0.15 s = 3 스텝째에 비켰다고 봄


def test_path_stop_reset_forgets_the_person():
    rule = P.PathStop(1, 0.05, "cpu", 0.65, 0.12, 0.5)
    target = T([[0.1, 0.0]])
    rule.step(target, T([True]))
    rule.reset(T([0]))
    assert not rule.step(target, T([False]))[1].any()


@pytest.mark.parametrize("text", ["0.65,0.12", "0,0.12,0.5", "0.65,-1,0.5", "0.65,0.12,-0.5", "a,b,c", "nan,0.12,0.5"])
def test_bad_rule_text_is_refused(text):
    with pytest.raises(ValueError):
        P.parse_path_stop(text)


def test_rule_text():
    assert P.parse_path_stop("0.65,0.12,0.5") == (0.65, 0.12, 0.5)


# ---- R3: 지금 속도로 2 s 안에 가까워지면 벌점 ----
def r3(*extra):
    _, over = A.split_overrides(
        ["approach_m=0.4", "w_approach=-2", "w_approach_far=-0.2", "wait_free_m=0.65", *extra]
    )
    return dataclasses.replace(A.ARENA, **over)


def approach(rv, person, pv=(0.0, 0.0), active=True, cap=0.12, spec=None):
    return float(S.approach_penalty(
        T([[0.0, 0.0]]), T([rv]), T([person]), T([pv]), T([active]), T([cap]), spec or r3())[0])


def test_r3_keys_are_off_by_default():
    a = A.ARENA
    assert a.approach_m == 0.0 and a.w_approach == 0.0 and a.w_approach_far == 0.0
    assert a.wait_free_m == 0.0 and a.person_vel_ablate == 0


def test_contact_course_costs_more_than_the_progress_reward_at_any_speed():
    for v in (0.12, 0.06, 0.03):  # 진행 보상은 v / v_cap
        assert approach((v, 0.0), (0.12 + v, 0.0)) == pytest.approx(-2.0 * v / 0.12, rel=1e-4)


def test_penalty_starts_at_forty_centimetres_two_seconds_ahead():
    assert approach((0.12, 0.0), (0.64, 0.0)) == pytest.approx(0.0, abs=1e-5)  # 0.64 - 0.24 = 0.40
    assert -0.2 < approach((0.12, 0.0), (0.60, 0.0)) < 0.0
    assert approach((0.12, 0.0), (0.39, 0.0)) == pytest.approx(-0.2, abs=1e-4)  # 0.15 m


def test_waiting_person_does_not_block_the_road_before_they_start():
    """S+ 사람은 남은 거리 0.4 m 이상에서 출발한다: 그때까지 전진의 순보상이 양이어야 영영 서지 않는다."""
    for d in torch.arange(0.40, 1.0, 0.02).tolist():
        assert 1.0 + approach((0.12, 0.0), (d, 0.0)) > 0.5


def test_standing_or_backing_off_is_free():
    assert approach((0.0, 0.0), (0.2, 0.0), pv=(-0.1, 0.0)) == 0.0
    assert approach((-0.05, 0.0), (0.2, 0.0), pv=(-0.1, 0.0)) == 0.0


def test_crossing_person_counts_only_when_paths_meet():
    # 2 s 뒤 같은 곳에서 만남 / 사람이 이미 지나가 멀어짐
    assert approach((0.12, 0.0), (0.2, 0.17), pv=(0.0, -0.1)) < -1.0
    assert approach((0.12, 0.0), (0.2, 0.17), pv=(0.0, 0.1)) > -0.2


def test_inactive_person_gives_no_penalty():
    assert approach((0.12, 0.0), (0.2, 0.0), active=False) == 0.0


def test_a_shelf_between_blocks_the_penalty():
    rects = T([[[0.10, -0.5, 0.14, 0.5], [5.0, 5.0, 6.0, 6.0]]])
    a, b = T([[0.0, 0.0]]), T([[0.3, 0.0]])
    assert S.sight_blocked(a, b, rects).tolist() == [True]
    assert S.sight_blocked(a, T([[0.05, 0.0]]), rects).tolist() == [False]
    assert S.sight_blocked(a, T([[0.0, 0.8]]), rects).tolist() == [False]
    assert S.sight_blocked(a, T([[0.3, 2.0]]), rects).tolist() == [False]


def test_waiting_gives_back_the_time_penalty_and_nothing_more():
    on, v = T([True, True, False]), T([0.0, 0.1, 0.0])
    assert S.wait_free(on, v, -0.05).tolist() == pytest.approx([0.05, 0.0, 0.0])


def test_person_collision_totals():
    for w in (-50.0, -100.0):
        t = S.person_terms(T([True, False]), T([0.0, 1.0]), -10.0, r3(f"w_person_collision={w:g}"))
        assert t["person_collision"].tolist() == [w + 10.0, 0.0] and "person_near" not in t
