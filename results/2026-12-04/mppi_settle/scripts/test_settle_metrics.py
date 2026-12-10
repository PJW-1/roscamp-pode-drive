import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import settle_metrics as stm  # noqa: E402

sm = stm.sm


def _rec(settle=True, gap_before_settle=0.05):
    """첫 경로(0 s) 뒤 MPPI로 달리다 2.0 s에 중간 경로가 오고 RotationShim이 세 번 돈 뒤(정착 뒤) MPPI가 잇는다."""
    cmd, comp = [], []

    def mppi(t, v=0.1, w=0.0):
        cmd.append([t, v, w])
        comp.append([t, "C", 10.0])

    for k in range(1, 41):
        mppi(round(0.05 * k, 3))
    for t in (2.1, 2.15, 2.2):
        cmd.append([t, 0.0, 0.8])
    t = 2.2
    if settle:
        for w in (0.7, 0.6, 0.5):
            t = round(t + gap_before_settle if w == 0.7 else t + 0.05, 3)
            mppi(t, 0.0, w)
    for k in range(1, 20):
        mppi(round(t + 0.05 * k, 3))
    truth = [[round(0.01 * k, 3), 0.001 * k, 0.0, 0.0] for k in range(0, 1001)]
    return {"controller": "C", "t_start": 0.0, "t_end": 10.0, "goal": {"x": 5.0, "y": 0.0, "yaw_deg": 0.0},
            "cmd": cmd, "compute": comp, "truth": truth,
            "kept": [[0.0, [[0, 0], [1, 0]]], [2.0, [[0, 0], [1, 0]]]]}


def test_settle_commands_count_into_reengagement_and_wait():
    out = stm.leg_settle(_rec())
    assert out["reint_n"] == 1
    assert out["reint_s"] == pytest.approx(2.35 - 2.1 + 0.05)
    assert out["settle_n"] == 1 and out["settle_cmd_n"] == 3
    assert out["settle_waits"] == pytest.approx([2.40 - 2.25])
    assert out["settle_s"] == pytest.approx(0.15)


def test_without_settle_it_matches_shim_metrics():
    rec = _rec(settle=False)
    out = stm.leg_settle(rec)
    ref = sm.leg_shim(rec, (5.0, 0.0), 0.0, 10.0)
    assert out["reint_s"] == pytest.approx(ref["mid_reint_cmd_s"]) == pytest.approx(0.15)
    assert out["reint_n"] == ref["mid_reint_n"] == 1
    assert out["settle_n"] == 0 and out["settle_s"] == 0.0


def test_zero_speed_mppi_after_a_gap_is_not_settle():
    out = stm.leg_settle(_rec(gap_before_settle=0.2))
    assert out["settle_cmd_n"] == 0
    assert out["reint_s"] == pytest.approx(0.15)


def test_controller_without_compute_has_no_values():
    rec = _rec()
    rec["compute"] = []
    assert all(v is None for v in stm.leg_settle(rec).values())


def test_settle_run_at_window_end_uses_one_period():
    rec = _rec()
    rec["t_end"] = 2.36  # 정착 토막 뒤 명령이 창 밖
    out = stm.leg_settle(rec)
    assert out["settle_waits"] == pytest.approx([2.35 - 2.25 + 0.05])


def test_missing_cmd_or_plan_records_are_unknown_not_zero():
    rec = _rec()
    rec["cmd"] = []
    out = stm.leg_settle(rec)
    assert out["reint_s"] is None and out["reint_n"] is None and out["settle_s"] is None
    rec = _rec()
    rec["kept"] = []
    out = stm.leg_settle(rec)
    assert out["reint_s"] is None and out["reint_n"] is None
    assert out["settle_n"] == 1  # 정착 토막은 경로 없이도 센다
