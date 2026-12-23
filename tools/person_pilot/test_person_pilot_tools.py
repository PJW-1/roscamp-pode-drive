"""관문 · 장면 · 채점의 순수 계산. python -m pytest tools/person_pilot"""
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / "pode" / "pode_fsm"), str(ROOT / "pc" / "fleet_core")]
import gate  # noqa: E402
import scene as sc  # noqa: E402
import score  # noqa: E402

LINE = [(0.46 + 0.025 * k, 0.55) for k in range(47)]


def test_the_same_run_number_meets_the_same_person_in_every_arm():
    a, b = sc.draw("carry_cross", 3, 41), sc.draw("carry_cross", 3, 41)
    assert a == b and a != sc.draw("carry_cross", 4, 41) and a != sc.draw("carry_cross", 3, 42)
    draws = [sc.draw("carry_cross", k, 41) for k in range(200)]
    assert all(0.05 <= d.speed <= 0.12 and 0 <= d.pause <= 1 and 0.4 <= d.d <= 1.0 and abs(d.side) <= 0.08 for d in draws)


def test_the_crossing_person_waits_in_the_gap_then_goes_to_and_fro():
    p = sc.Cross(sc.Draw(0.1, 0.5, 0.6, 0.0, 0.0), LINE)
    assert p.s_gap == pytest.approx(1.139 - 0.46, abs=0.03)
    for _ in range(100):
        p.step(0.05, None, 0.0)
    assert p.pose() == (*sc.GAP_A, 0.0, 0.0)  # 로봇이 아직 멀다
    ys, vs = [], []
    for _ in range(round(2 * (3.1 + 0.5) / 0.05)):
        p.step(0.05, None, 0.2)
        x, y, vx, vy = p.pose()
        ys.append(y)
        vs.append(vy)
        assert x == sc.GAP_A[0] and vx == 0.0
    assert max(ys) == pytest.approx(sc.GAP_B[1], abs=0.006) and ys[-1] == pytest.approx(sc.GAP_A[1], abs=0.006)
    assert {round(v, 3) for v in vs} == {0.1, 0.0, -0.1}
    assert max(abs(b - a) for a, b in zip(ys, ys[1:], strict=False)) < 0.0051


def test_the_walk_is_the_one_the_training_scene_uses():
    torch = pytest.importorskip("torch")
    sys.path[:0] = [str(ROOT / "learning" / "store_arena"), str(ROOT / "learning" / "goal_reach")]
    import mover_spec as ms
    dr = sc.Draw(0.08, 0.7, 0.6, 0.0, 0.0)
    p = sc.Cross(dr, LINE)
    legs = {"a": torch.tensor([sc.GAP_A]), "b": torch.tensor([sc.GAP_B]), "speed": torch.tensor([dr.speed]), "pause": torch.tensor([dr.pause])}
    legs["phase"] = ms.splus_phase(legs["a"], legs["b"], legs["speed"], legs["pause"])
    assert sc.SPEED == ms.SPLUS_SPEED_MPS
    for k in range(1, 400):
        p.step(0.05, None, 0.5)
        pos, _, vel = ms.mover_pose(legs, torch.tensor([0.05 * k]))
        assert math.dist(p.pose()[:2], pos[0].tolist()) < 1e-3, k


def test_the_oncoming_person_walks_the_path_back_and_leaves():
    p = sc.Along(sc.Draw(0.1, 0.0, 0.0, 0.05, 0.5), LINE)
    x0, y0, vx, vy = p.pose()
    assert x0 > 0.46 + 0.9 and y0 == pytest.approx(0.60) and vx == pytest.approx(-0.1) and vy == pytest.approx(0.0)
    for _ in range(300):
        p.step(0.05, None, 0.0)
    assert p.pose()[:2] == sc.PARK


def test_progress_does_not_jump_to_a_lane_beside():
    path = LINE + [(1.61 - 0.025 * k, 0.60) for k in range(47)]
    g = sc.Progress(path)
    for x in (0.5, 0.8, 1.2):
        s = g.step((x, 0.57))
    assert s == pytest.approx(1.2 - 0.46, abs=0.03)


def test_the_reaction_is_measured_from_the_start_of_the_approach():
    rows = [(0.05 * k, (0.0, 0.0), (1.5 - 0.1 * 0.05 * k, 0.0, -0.1, 0.0), 0.12 if k < 160 else 0.0) for k in range(200)]
    assert sc.reaction(rows) == pytest.approx(8.0 - 5.0, abs=0.11)  # 1 m 안에 든 것은 5 s, 느려진 것은 8 s
    assert sc.reaction([(t, a, b, 0.12) for t, a, b, _ in rows]) == math.inf
    assert sc.reaction([(t, a, (1.5, 0.0, 0.0, 0.0), 0.0) for t, a, _, _ in rows]) is None


def test_the_current_stand_code_holds_three_seconds_and_then_lets_go():
    s = gate.Stand()
    s.start((1.6, 0.55, 0.0), 0.0)
    s.plan(LINE)
    held = []
    for k in range(120):
        t = 0.05 * k
        if k % 2 == 0:
            s.see(t, [("person", 1.0, 0.55)])
        held.append(s.standing(t, (0.5, 0.55, 0.0), (0.0, 0.0), lambda pts: True))
    assert held[1] and sum(held) * 0.05 == pytest.approx(3.0, abs=0.15) and not held[-1]
    s.start((1.6, 0.55, 0.0), 10.0)  # 다음 판에서는 다시 처음부터
    s.plan(LINE)
    s.see(10.0, [("person", 1.0, 0.55)])
    assert s.standing(10.0, (0.5, 0.55, 0.0), (0.1, 0.0), lambda pts: True)


def test_the_stand_code_goes_on_when_the_person_leaves():
    s = gate.Stand()
    s.start((1.6, 0.55, 0.0), 0.0)
    s.plan(LINE)
    held = []
    for k in range(60):
        t = 0.05 * k
        s.see(t, [("person", 1.0, 0.55 if t < 1.0 else 0.10)])
        held.append(s.standing(t, (0.5, 0.55, 0.0), (0.0, 0.0), lambda pts: False))
    assert held[5] and 1.3 < sum(held) * 0.05 < 1.8


def test_predicted_points_cover_the_next_two_seconds():
    pts = gate.predicted_points((1.0, 0.5, 0.1, 0.0))
    assert max(p[0] for p in pts) == pytest.approx(1.24) and min(p[0] for p in pts) == pytest.approx(0.96)
    assert gate.predicted_points(None) == []


def test_the_pose_log_interpolates_and_restarts_with_the_clock():
    g = gate.PoseLog()
    g.add(1.0, (0.0, 0.0, 3.1))
    g.add(1.1, (0.1, 0.0, -3.1))
    x, _, yaw = g.at(1.05)
    assert x == pytest.approx(0.05) and abs(abs(yaw) - math.pi) < 0.01 and g.at(9.0) == (0.1, 0.0, -3.1)
    g.add(0.0, (5.0, 0.0, 0.0))
    assert g.at(0.0) == (5.0, 0.0, 0.0)


def test_the_score_does_not_use_a_command_from_the_future():
    """기록이 0.3 s 비었을 때: 0.6 s의 명령(멈춤)을 0.4 s의 사람에게 붙이지 않고, 빈 동안도 앞 명령이 이어진 것으로 센다."""
    log = [{"t": t, "sent": [v, 0.0], "help": False, "person": None} for t, v in ((0.0, 0.12), (0.3, 0.12), (0.6, 0.0), (0.8, 0.0))]
    rec = {"scenario": "carry_cross", "controller": "table", "repeat": 0, "status": "person", "t_start": 0.0, "t_end": 1.0,
           "truth": [[0.1 * k, 0.0, 0.0, 0.0] for k in range(11)], "person": [[0.1 * k, 0.8, 0.0, -0.1, 0.0] for k in range(11)], "log": log, "gap": [[0.0, 0.3, 0.2]]}
    row = score.leg(rec)
    assert row["react_s"] == pytest.approx(0.6) and row["stood_s"] == pytest.approx(0.4)


def test_the_score_skips_the_person_before_the_first_command():
    """사람 기록이 로봇 자세 · 명령 기록보다 먼저 시작하면 그 앞부분은 쓰지 않는다 (뒤에 온 명령을 붙이지 않는다)."""
    rec = {"scenario": "carry_cross", "controller": "table", "repeat": 0, "status": "person", "t_start": 0.0, "t_end": 1.0,
           "truth": [[0.4 + 0.1 * k, 0.0, 0.0, 0.0] for k in range(7)], "person": [[0.1 * k, 0.8, 0.0, -0.1, 0.0] for k in range(11)],
           "log": [{"t": 0.5 + 0.1 * k, "sent": [0.12 if k < 2 else 0.0, 0.0], "help": False, "person": None} for k in range(6)], "gap": [[0.0, 0.3, 0.2]]}
    assert score.leg(rec)["react_s"] == pytest.approx(0.2)  # 둘 다 있는 0.5 s 부터 센다


def test_only_the_judged_scenes_get_a_verdict():
    rows = [{"scene": s, "arm": a, "repeat": k, "status": "person" if a == "stop3" else "ok"} for s in ("carry_along", "clean_cross") for a in ("stop3", "table") for k in range(20)]
    text = "\n".join(score.verdicts(rows))
    assert "| clean_cross | table | 20 | 20 | 0 | 낫다" in text and "| carry_along | table | 20 | 20 | 0 | 기록만 |" in text
    text = "\n".join(score.verdicts([r for r in rows if (r["scene"], r["arm"], r["repeat"]) != ("clean_cross", "stop3", 7)]))
    assert "| clean_cross | table | 19 | 19 | 0 | 판정 못 함 (20판 가운데 19판) |" in text


def test_the_verdict_is_a_paired_sign_test():
    def legs(arm, hits, n=20):
        return [{"scene": "carry_cross", "arm": arm, "repeat": k, "status": "person" if k in hits else "ok"} for k in range(n)]

    base = legs("stop3", range(10))
    lines = score.verdicts([*base, *legs("table", [0]), *legs("predict", [0, 1, 2, 3, 4, 5, 12]), *legs("policy", range(18))])
    assert "| carry_cross | table | 20 | 9 | 0 | 낫다" in lines[2] and "| 4 | 1 | 차이를 가려내지 못함" in lines[3] and "| 0 | 8 | 나쁘다" in lines[4]
    assert score.sign_p(5, 0) == pytest.approx(1 / 32) and score.sign_p(0, 0) == 1.0


def test_the_score_counts_outcomes_and_reactions():
    rec = {"scenario": "carry_cross", "controller": "table", "repeat": 0, "status": "ok", "t_start": 0.0, "t_end": 1.0,
           "truth": [[0.05 * k, 0.0, 0.0, 0.0] for k in range(21)], "person": [[0.05 * k, 0.8, 0.0, -0.1, 0.0] for k in range(21)],
           "log": [{"t": 0.05 * k, "sent": [0.12 if k < 8 else 0.0, 0.0], "help": False, "person": None} for k in range(21)],
           "gap": [[0.0, 0.3, 0.2]]}
    row = score.leg(rec)
    assert row["react_s"] == pytest.approx(0.4) and row["near_m"] == 0.3 and row["stood_s"] == pytest.approx(0.60)
    assert "| carry_cross | table | 1 | 100 ± 0 | 0 ± 0 |" in score.table([row])[2]
