"""segments.py와 fit.py의 시험. 만든 기록(직선 1 m, 서 있다 0.5 s 뒤 0.1 m/s)으로 값이 제대로 나오는지 본다.

  python3 -m pytest results/2026-12-05/eta_speed_model/test_eta_speed_model.py
"""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import fit  # noqa: E402
import segments  # noqa: E402


def recording(tmp_path, yaw0=0.0, wait=0.5, speed=0.1, spin=0.0, name="rec.jsonl"):
    """로봇이 (0,0)에서 wait초 서 있다가(spin rad/s로 제자리 회전을 먼저 할 수도 있다) x축으로 1 m 간다."""
    lines = [{"recorded": True, "robots": ["pode1"]}]
    t0 = 1000.0
    path = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]
    seg = {"seq_id": 1, "mode": "follow_path", "end_node": "N", "path": path, "x": 1.0, "y": 0.0, "yaw": 0.0}
    lines.append({"t": t0, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": 1, "order_id": "o1",
                  "update_id": 0, "stitch_node": "", "base": [seg], "horizon": [], "priority": 0})
    t, x, yaw, dt = t0 - 1.0, 0.0, yaw0, 0.1
    done = False
    while not done:
        if t >= t0 + wait:
            err = segments.wrap(0.0 - yaw)
            if spin and abs(err) > 0.02:
                yaw += math.copysign(min(abs(err), spin * dt), err)
            else:
                x += speed * dt
        lines.append({"t": round(t, 3), "in": "on_robot_state", "args": ["pode1", x, 0.0, yaw, "MOVING", 90.0, "pode1"]})
        if x >= 1.0:
            lines.append({"t": round(t + 0.01, 3), "in": "on_move_feedback", "args": ["pode1", 1, 1, False, "", 0.0]})
            done = True
        t += dt
    path_out = tmp_path / name
    path_out.write_text("\n".join(json.dumps(line) for line in lines), encoding="utf-8")
    return path_out


def test_a_straight_run_gives_length_depart_and_cruise_speed(tmp_path):
    rows = segments.analyse(recording(tmp_path), "d", "r")
    assert len(rows) == 1
    row = rows[0]
    assert row["stationary"] == 1
    assert row["len_m"] == pytest.approx(1.0)
    assert row["turn_need"] == pytest.approx(0.0, abs=0.01)
    assert 0.4 <= row["depart_s"] <= 0.7
    assert row["cruise_mps"] == pytest.approx(0.1, abs=0.005)
    assert row["dur_s"] == pytest.approx(0.5 + 10.0, abs=0.3)


def test_a_turn_in_place_is_counted_in_the_departure(tmp_path):
    rows = segments.analyse(recording(tmp_path, yaw0=math.pi / 2, spin=1.0), "d", "r")
    row = rows[0]
    assert row["turn_need"] == pytest.approx(math.pi / 2, abs=0.01)
    assert row["turn_done"] == pytest.approx(math.pi / 2, abs=0.1)
    # 0.5 s 서 있다 1.57 rad을 1 rad/s로 돌고, 움직임 시작까지(3 cm)
    assert row["depart_s"] == pytest.approx(0.5 + math.pi / 2 + 0.3, abs=0.3)


def test_the_recording_loads_a_robot_that_was_moving_as_not_stationary(tmp_path):
    cmds, feeds, poses = segments.load(recording(tmp_path))
    assert len(cmds) == 1 and len(feeds) == 1
    assert segments.speed_before(poses["pode1"], len(poses["pode1"]) - 2) > 0.05


def test_ols_recovers_a_line():
    xs = [0.0, 0.5, 1.0, 1.5, 2.0]
    ys = [0.4 + 1.2 * x for x in xs]
    a, b, r2, sd = fit.ols(xs, ys)
    assert (a, b) == pytest.approx((0.4, 1.2))
    assert r2 == pytest.approx(1.0)
    assert sd == pytest.approx(0.0, abs=1e-9)


def test_ols_refuses_too_few_or_flat_points():
    assert fit.ols([0.0, 1.0], [0.0, 1.0]) is None
    assert fit.ols([1.0, 1.0, 1.0], [0.0, 1.0, 2.0]) is None


def row(**kw):
    base = {"date": "11-23", "robot": "pode1", "mode": "follow_path", "stationary": True, "len_m": "1.2",
            "turn_need": "0.0", "depart_s": "0.5", "dur_s": "10.5", "cruise_mps": "0.12"}
    base.update({k: str(v) if not isinstance(v, bool) else v for k, v in kw.items()})
    return base


def test_the_current_model_eta_is_length_over_0_12():
    assert fit.eta((1.0, None, None), row()) == pytest.approx(10.0)


def test_the_departure_terms_add_only_for_a_standing_start():
    model = (1.0, 0.5, 1.0)
    assert fit.eta(model, row(turn_need=0.4)) == pytest.approx(10.0 + 0.5 + 0.4)
    assert fit.eta(model, row(stationary=False, turn_need=0.4)) == pytest.approx(10.0)


def test_the_cruise_ratio_is_capped_at_one_and_the_departure_fit_is_not_negative():
    rows = [row(cruise_mps=0.13, turn_need=0.1 * i, depart_s=0.5 + 1.1 * 0.1 * i) for i in range(6)]
    ratio, a, b = fit.fit_model(rows)
    assert ratio == 1.0
    assert (a, b) == pytest.approx((0.5 - segments.MOVE_M / fit.V0, 1.1))
    flat = [row(turn_need=0.1 * i, depart_s=1.0 - 0.1 * i) for i in range(6)]
    assert fit.fit_model(flat)[2] == 0.0


def test_error_stats_are_signed_eta_minus_actual():
    n, mean, mae, med = fit.error_stats([row(dur_s=11.0)], (1.0, None, None))
    assert (n, mean, mae, med) == (1, pytest.approx(-1.0), pytest.approx(1.0), pytest.approx(1.0))


def two_command_recording(tmp_path):
    """seq 2는 처음 horizon에 옛 경로(0.4 m)로 보였다가, 나중 명령에서 다른 경로(1.0 m)로 base에 들어온다."""
    def seg(seq, mode, x1):
        return {"seq_id": seq, "mode": mode, "end_node": "N", "x": x1, "y": 0.0, "yaw": 0.0,
                "path": [[0.0, 0.0, 0.0], [x1, 0.0, 0.0]]}
    lines = [{"recorded": True},
             {"t": 1000.0, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": 1, "order_id": "o1",
              "base": [seg(1, "follow_path", 0.2)], "horizon": [seg(2, "retreat", 0.4)]},
             {"t": 1002.0, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": 2, "order_id": "o1",
              "base": [seg(2, "follow_path", 1.0)], "horizon": []}]
    t, x = 999.0, 0.0
    while t < 1015.0:
        if t >= 1002.0:
            x = min(1.0, x + 0.01)
        lines.append({"t": round(t, 2), "in": "on_robot_state", "args": ["pode1", x, 0.0, 0.0, "MOVING", 90.0, "pode1"]})
        t += 0.1
    lines.append({"t": 1001.0, "in": "on_move_feedback", "args": ["pode1", 1, 1, False, "", 0.0]})
    lines.append({"t": 1013.0, "in": "on_move_feedback", "args": ["pode1", 2, 2, False, "", 0.0]})
    path = tmp_path / "two.jsonl"
    path.write_text("\n".join(json.dumps(line) for line in lines), encoding="utf-8")
    return path


def test_a_segment_seen_first_in_the_horizon_takes_the_later_base_entry(tmp_path):
    rows = {r["seq"]: r for r in segments.analyse(two_command_recording(tmp_path), "d", "r")}
    assert rows[2]["mode"] == "follow_path"
    assert rows[2]["len_m"] == pytest.approx(1.0)
    assert rows[2]["t0"] == pytest.approx(1002.0)


def test_the_departure_delay_does_not_count_the_first_3_cm_twice():
    pts = [row(turn_need=0.1 * i, depart_s=0.5 + 0.1 * i) for i in range(6)]
    ratio, a, b = fit.fit_model(pts)
    assert a == pytest.approx(0.5 - segments.MOVE_M / fit.V0)


def changing_recording(tmp_path, kind):
    """seq 1이 base에 든 뒤 경로가 바뀌거나(kind=mid: 주행 중, late: 끝난 뒤) 빠졌다 다시 든다(kind=reenter)."""
    def seg(x1):
        return {"seq_id": 1, "mode": "follow_path", "end_node": "N", "x": x1, "y": 0.0, "yaw": 0.0,
                "path": [[0.0, 0.0, 0.0], [x1, 0.0, 0.0]]}

    def cmd(t, goal, base):
        return {"t": t, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": goal, "order_id": "o1",
                "base": base, "horizon": []}
    other = {"seq_id": 2, "mode": "follow_path", "end_node": "M", "x": 2.0, "y": 0.0, "yaw": 0.0,
             "path": [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]}
    lines = [{"recorded": True}, cmd(1000.0, 1, [seg(1.0)])]
    if kind == "mid":
        lines.append(cmd(1005.0, 2, [seg(1.2)]))
    elif kind == "late":
        lines.append(cmd(1013.0, 2, [seg(1.2)]))
    elif kind == "reenter":
        lines += [cmd(1004.0, 2, [other]), cmd(1006.0, 3, [seg(1.0)])]
    t, x = 999.0, 0.0
    while t < 1016.0:
        if t >= 1000.5:
            x = min(1.0, x + 0.01)
        lines.append({"t": round(t, 2), "in": "on_robot_state", "args": ["pode1", x, 0.0, 0.0, "MOVING", 90.0, "pode1"]})
        t += 0.1
    lines.append({"t": 1011.0, "in": "on_move_feedback", "args": ["pode1", 1, 1, False, "", 0.0]})
    path = tmp_path / f"{kind}.jsonl"
    path.write_text("\n".join(json.dumps(line) for line in lines), encoding="utf-8")
    return path


@pytest.mark.parametrize("kind", ["mid", "late", "reenter"])
def test_a_segment_whose_path_changed_after_entering_base_is_marked(tmp_path, kind):
    rows = [r for r in segments.analyse(changing_recording(tmp_path, kind), "d", "r") if r["seq"] == 1]
    assert len(rows) == 1 and rows[0]["path_changed"] == 1


def test_an_unchanged_segment_is_not_marked(tmp_path):
    rows = segments.analyse(recording(tmp_path), "d", "r")
    assert rows[0].get("path_changed", 0) == 0


def test_marked_segments_stay_out_of_the_fits():
    rows = [row(turn_need=0.1 * i, depart_s=0.5 + 0.1 * i) for i in range(6)]
    rows.append(row(turn_need=0.3, depart_s=9.0, path_changed="1"))
    assert len(fit.usable(rows)) == 6


def test_the_departure_offset_uses_the_ratio_of_the_model():
    pts = [row(cruise_mps=0.06, turn_need=0.1 * i, depart_s=1.0 + 0.1 * i) for i in range(6)]
    ratio, a, b = fit.fit_model(pts)
    assert ratio == pytest.approx(0.5)
    assert a == pytest.approx(1.0 - segments.MOVE_M / (fit.V0 * 0.5))
    total = fit.eta((ratio, a, b), row(len_m=1.2, turn_need=0.0))
    assert total == pytest.approx(1.2 / 0.06 + a)
