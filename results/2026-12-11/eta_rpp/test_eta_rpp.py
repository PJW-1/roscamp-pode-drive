"""eta_rpp.py의 자세 계산과 바꿈 규칙 시험(ROS 없음): python3 -m pytest -q test_eta_rpp.py"""
import math

import eta_rpp as E

CUR = {"nav_eta_speed_ratio": 1.0, "nav_turn_rps": 1.0, "nav_goal_tolerance_m": 0.05}


def track(segments, dt=0.2):
    """segments: [(초, vx, w)] 를 이어 (t, x, y, yaw) 표본으로."""
    t = x = yaw = 0.0
    pts = [(t, x, 0.0, yaw)]
    for dur, v, w in segments:
        for _ in range(round(dur / dt)):
            t += dt
            x += v * dt
            yaw += w * dt
            pts.append((t, x, 0.0, yaw))
    return E.Poses(pts)


def test_a_stand_still_is_a_hold_but_a_turn_in_place_is_not():
    ps = track([(3, 0.12, 0), (3, 0, 0), (3, 0.12, 0)])
    assert 2.0 < ps.longest_hold(0, 9) < 3.2
    ps = track([(3, 0.12, 0), (3, 0, 1.0), (3, 0.12, 0)])
    assert ps.longest_hold(0, 9) < 0.5


def test_end_turn_starts_after_the_last_moving_sample():
    ps = track([(5, 0.12, 0), (2, 0, 1.0)])
    t_rot, turned = ps.end_turn(0, 7.01)  # 0.2 s 덧셈 오차로 마지막 표본이 7을 조금 넘는다
    # 속도는 앞뒤 0.5 s 폭 차분이라 회전 시작이 0.5 s 안에서 늦게 잡히고, 그만큼 각도도 덜 센다
    assert 5.0 <= t_rot <= 5.5
    assert math.isclose(turned / (7.0 - t_rot), 1.0, rel_tol=0.05)


def leg(run, dist, move, stop=False, rot=0.0, turn=0.0, clean=True):
    return {"run": run, "done_m": dist, "t_move_s": move, "stop": stop, "rot_s": rot, "turn_rad": turn,
            "clean": clean}


def test_ratio_changes_only_when_far_from_current_and_runs_agree():
    legs = [leg("a", 0.9, 10 / 0.12 * 0.1), leg("b", 0.91, 10 / 0.12 * 0.1), leg("c", 0.89, 10 / 0.12 * 0.1)]
    prop, _ = E.propose(legs, CUR, 0.12, 0.05)
    assert prop["nav_eta_speed_ratio"] == 0.9
    legs = [leg("a", 0.8, 10 / 0.12 * 0.1), leg("b", 1.05, 10 / 0.12 * 0.1), leg("c", 0.8, 10 / 0.12 * 0.1)]  # 한 판이 1.0 위
    prop, why = E.propose(legs, CUR, 0.12, 0.05)
    assert prop["nav_eta_speed_ratio"] == 1.0 and "both sides" in why["nav_eta_speed_ratio"]
    prop, _ = E.propose([leg("a", 0.98, 1 / 0.12)], CUR, 0.12, 0.05)
    assert prop["nav_eta_speed_ratio"] == 1.0


def test_ratio_above_one_is_capped():
    prop, _ = E.propose([leg("a", 1.2, 1 / 0.12)], CUR, 0.12, 0.05)
    assert prop["nav_eta_speed_ratio"] == 1.0


def test_turn_rate_needs_enough_legs_and_a_big_enough_gap():
    few = [leg("a", 1, 1, stop=True, rot=3.0, turn=2.4) for _ in range(4)]
    prop, why = E.propose(few, CUR, 0.12, 0.05)
    assert prop["nav_turn_rps"] == 1.0 and "not measured" in why["nav_turn_rps"]
    enough = few + [leg("b", 1, 1, stop=True, rot=3.0, turn=2.4)]
    prop, _ = E.propose(enough, CUR, 0.12, 0.05)
    assert prop["nav_turn_rps"] == 0.8
    small_turns = [leg("a", 1, 1, stop=True, rot=1.0, turn=0.2) for _ in range(6)]
    prop, _ = E.propose(small_turns, CUR, 0.12, 0.05)
    assert prop["nav_turn_rps"] == 1.0


def test_tolerance_follows_the_yaml_only():
    prop, _ = E.propose([leg("a", 1, 1 / 0.12)], CUR, 0.12, 0.05)
    assert prop["nav_goal_tolerance_m"] == 0.05
    prop, _ = E.propose([leg("a", 1, 1 / 0.12)], CUR, 0.12, 0.08)
    assert prop["nav_goal_tolerance_m"] == 0.08
