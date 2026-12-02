"""handoff_classify: 합성 명령열 · 합성 e(t)로 넘김 찾기, 꼴 다섯 가지와 겹침 순서, 판정 규칙을 시험한다."""
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "results" / "2026-12-02" / "mppi_pi4_real" / "analysis"))

import handoff_classify as hc  # noqa: E402

DT = hc.GRID_DT


def grid(f):
    """0~1.5 s, 0.05 s 칸의 e 값."""
    return [f(k * DT) for k in range(hc.GRID_N)]


def cmds(f_w, f_e, t_end=1.5, dt=0.05):
    """창 안 명령(넘김 기준 상대 시각, w, 그 시각 e)."""
    n = int(round(t_end / dt)) + 1
    return [(k * dt, f_w(k * dt), f_e(k * dt)) for k in range(n)]


# ---------- 넘김 찾기 ----------

def series(spec, t0=0.0, dt=0.05):
    """spec: [(개수, v, w), ...]를 20 Hz 명령열 [(t, v, w)]로."""
    out, t = [], t0
    for n, v, w in spec:
        for _ in range(n):
            out.append((round(t, 6), v, w))
            t += dt
    return out


def test_handoff_after_rot_piece():
    c = series([(10, 0.1, 0.05), (8, 0.0, 0.6), (10, 0.1, -0.2)])
    h = hc.find_handoffs(c)
    assert len(h) == 1
    x = h[0]
    assert x["i_h"] == 18 and x["t_h"] == pytest.approx(0.9)
    assert x["i_rot0"] == 10 and x["i_rot_last"] == 17
    assert x["i_pre"] == 9
    assert x["t_next_rot"] is None


def test_rot_pieces_split_by_gap_and_zero_cmds_chain_to_one_handoff():
    # rot 조각, 0 명령(v=w=0)들, 다시 rot 조각, 그 뒤 v != 0: 넘김은 하나, 회전 시작은 첫 조각 시작
    c = series([(5, 0.1, 0.0), (4, 0.0, 0.5), (6, 0.0, 0.0), (4, 0.0, 0.4), (5, 0.1, 0.1)])
    h = hc.find_handoffs(c)
    assert len(h) == 1
    assert h[0]["i_rot0"] == 5 and h[0]["i_rot_last"] == 18 and h[0]["i_h"] == 19
    assert h[0]["i_pre"] == 4


def test_rot_join_uses_015_gap():
    # 0.15 s 넘는 틈(명령 없음)이면 다른 조각: 각 조각 뒤 v != 0이 있어야 넘김
    c = [(0.0, 0.1, 0.0), (0.05, 0.0, 0.5), (0.10, 0.0, 0.5), (0.30, 0.0, 0.5), (0.35, 0.1, 0.0)]
    pieces = hc.rot_pieces(c)
    assert pieces == [(1, 2), (3, 3)]
    # 0.15 s 안 틈은 이어진다
    c2 = [(0.0, 0.1, 0.0), (0.05, 0.0, 0.5), (0.10, 0.0, 0.5), (0.24, 0.0, 0.5), (0.30, 0.1, 0.0)]
    assert hc.rot_pieces(c2) == [(1, 3)]


def test_next_rot_and_no_handoff_at_end():
    c = series([(4, 0.1, 0.0), (3, 0.0, 0.5), (6, 0.1, 0.0), (3, 0.0, -0.5)])
    h = hc.find_handoffs(c)
    assert len(h) == 1
    assert h[0]["t_next_rot"] == pytest.approx(13 * 0.05)


def test_mppi_cmd_with_nonzero_v_is_not_rot():
    c = series([(4, 0.0001, 0.5)])
    assert hc.rot_pieces(c) == []


# ---------- 꼴 ----------

def test_attach():
    e = grid(lambda t: 0.4 * math.exp(-t / 0.2))
    c = cmds(lambda t: 0.3, lambda t: 0.4 * math.exp(-t / 0.2))
    assert hc.classify(e, c) == "attach"


def test_overshoot():
    e = grid(lambda t: 0.4 - 1.0 * t)        # +0.4 → -1.1
    c = cmds(lambda t: 0.5, lambda t: 0.4 - 1.0 * t)
    assert hc.classify(e, c) == "overshoot"


def test_slow():
    e = grid(lambda t: 0.45 - 0.1 * t)       # e(1.0) = 0.35
    c = cmds(lambda t: 0.1, lambda t: 0.45 - 0.1 * t)
    assert hc.classify(e, c) == "slow"


def test_wrong_way():
    # 명령 w가 e와 반대로 0.3 s, e는 0.25 안팎 0.2~0.3 사이(느림 아님: e(1.0) < 0.25), 부호 유지 안 됨 없음
    f_e = lambda t: 0.30 if t < 0.5 else 0.20 - 0.05 * t
    e = grid(f_e)
    # 1.0 s 안에 |e| < 0.25가 되지만 붙음은 부호 유지가 필요: 0~1.0 s 중 e가 음이 되게 해 붙음을 막는다
    e = [x if not (0.6 <= k * DT <= 0.7) else -0.05 for k, x in enumerate(e)]
    c = cmds(lambda t: -0.3 if t < 0.3 else 0.2, f_e)
    assert hc.classify(e, c) == "wrong_way"


def test_wobble():
    f_e = lambda t: 0.30 if t < 0.5 else 0.20
    e = grid(f_e)
    e = [x if not (0.6 <= k * DT <= 0.7) else -0.05 for k, x in enumerate(e)]
    signs = [1, 1, 1, -1, -1, -1, 1, 1, 1, -1, -1, -1, 1]
    c = [(k * 0.1, 0.2 * s, f_e(k * 0.1)) for k, s in enumerate(signs)]   # 부호 바뀜 4번
    assert hc.classify(e, c) == "wobble"


def test_other():
    f_e = lambda t: 0.30 if t < 0.5 else 0.20
    e = grid(f_e)
    e = [x if not (0.6 <= k * DT <= 0.7) else -0.05 for k, x in enumerate(e)]
    c = cmds(lambda t: 0.2, f_e)
    assert hc.classify(e, c) == "other"


def test_order_overshoot_beats_slow():
    # 반대쪽으로 0.25 넘게 넘어갔다가 1.0 s에 다시 같은 쪽 > 0.25: 지나침(2)이 느림(3)보다 앞
    f = lambda t: 0.4 if t < 0.3 else (-0.4 if t < 0.7 else 0.4)
    assert hc.classify(grid(f), cmds(lambda t: 0.1, f)) == "overshoot"


def test_order_attach_beats_wobble():
    f = lambda t: 0.3 * math.exp(-t / 0.1)
    signs = [1, -1, 1, -1, 1, -1]
    c = [(k * 0.25, 0.1 * s, f(k * 0.25)) for k, s in enumerate(signs)]
    assert hc.classify(grid(f), c) == "attach"


def test_order_slow_beats_wrong_way_and_wobble():
    f = lambda t: 0.5
    signs = [-1, -1, -1, -1, 1, -1, 1, -1]
    c = [(k * 0.1, 0.2 * s, 0.5) for k, s in enumerate(signs)]
    assert hc.cond_wrong_way(c) and hc.cond_wobble(c)
    assert hc.classify(grid(f), c) == "slow"


def test_order_wrong_way_beats_wobble():
    f_e = lambda t: 0.30 if t < 0.5 else 0.20
    e = grid(f_e)
    e = [x if not (0.6 <= k * DT <= 0.7) else -0.05 for k, x in enumerate(e)]
    signs = [-1, -1, -1, -1, 1, -1, 1, -1]
    c = [(k * 0.1, 0.2 * s, f_e(k * 0.1)) for k, s in enumerate(signs)]
    assert hc.cond_wobble(c)
    assert hc.classify(e, c) == "wrong_way"


def test_attach_needs_sign_kept_within_1s():
    # 0.25 안으로 들어오지만 0.5 s에 부호가 바뀌면(반대쪽 작게) 붙음 아님
    f = lambda t: 0.4 * math.exp(-t / 0.2) if t < 0.5 else -0.02
    assert not hc.cond_attach(grid(f))
    # 1.0 s 뒤의 부호 바뀜은 붙음을 막지 않는다
    g = lambda t: 0.4 * math.exp(-t / 0.2) if t < 1.2 else -0.02
    assert hc.cond_attach(grid(g))


def test_attach_needs_entry_within_1s():
    f = lambda t: 0.4 if t < 1.05 else 0.1
    assert not hc.cond_attach(grid(f))


def test_wrong_way_needs_02s_from_handoff():
    # 0.15 s만 반대면 아님, 0.2 s면 맞음
    c = [(k * 0.05, -0.2 if k * 0.05 < 0.15 else 0.2, 0.3) for k in range(31)]
    assert not hc.cond_wrong_way(c)
    c = [(k * 0.05, -0.2 if k * 0.05 < 0.2 + 1e-9 else 0.2, 0.3) for k in range(31)]
    assert hc.cond_wrong_way(c)
    # 넘긴 직후가 아니라 중간에 반대인 것은 아님
    c = [(k * 0.05, 0.2 if k * 0.05 < 0.3 or k * 0.05 > 0.8 else -0.2, 0.3) for k in range(31)]
    assert not hc.cond_wrong_way(c)


def test_wobble_counts_sign_changes_skipping_zero():
    c = [(0.0, 0.1, 0.3), (0.1, 0.0, 0.3), (0.2, -0.1, 0.3), (0.3, 0.1, 0.3)]
    assert hc.sign_changes([w for _, w, _ in c]) == 2
    assert not hc.cond_wobble(c)
    c.append((0.4, -0.1, 0.3))
    assert hc.cond_wobble(c)


def test_negative_side_symmetry():
    f = lambda t: -(0.4 - 1.0 * t)
    assert hc.classify(grid(f), cmds(lambda t: -0.5, f)) == "overshoot"
    g = lambda t: -(0.45 - 0.1 * t)
    assert hc.classify(grid(g), cmds(lambda t: -0.1, g)) == "slow"


def test_reference_sign_is_e0_not_first_nonzero():
    # e(0) = 0이면 "e(0)과 반대 부호"가 성립하지 않는다: 지나침 · 느림 아님
    f = lambda t: 0.0 if t == 0 else (0.1 if t < 0.5 else -0.3)
    assert not hc.cond_overshoot(grid(f))
    assert hc.overshoot_size(grid(f)) == 0.0
    g = lambda t: 0.0 if t == 0 else 0.4
    assert not hc.cond_slow(grid(g))


def test_overshoot_size():
    f = lambda t: 0.4 - 1.0 * t
    assert hc.overshoot_size(grid(f)) == pytest.approx(1.1)
    assert hc.overshoot_size(grid(lambda t: 0.4)) == 0.0


# ---------- 판정 규칙 ----------

def test_spearman():
    assert hc.spearman([1, 2, 3, 4, 5], [2, 4, 6, 8, 10]) == pytest.approx(1.0)
    assert hc.spearman([1, 2, 3, 4, 5], [5, 4, 3, 2, 1]) == pytest.approx(-1.0)


def test_verdict_a():
    assert hc.verdict_a([0.1, 0.2, 0.3, 0.4], [1, 2, 3, 4])[0] == "판정 못 함"
    assert hc.verdict_a([0.1, 0.2, 0.3, 0.4, 0.5], [1, 2, 3, 4, 5])[0] == "지지"
    assert hc.verdict_a([0.1, 0.2, 0.3, 0.4, 0.5], [5, 4, 3, 2, 1])[0] == "배제"


def test_verdict_b():
    first = [0.5, -0.4, 0.3, -0.2, 0.6]
    assert hc.verdict_b(first, list(first))[0] == "지지"
    assert hc.verdict_b(first, [-x for x in first])[0] == "배제"
    assert hc.verdict_b(first[:4], first[:4])[0] == "판정 못 함"


def test_verdict_c():
    assert hc.verdict_c([0.5] * 10, [0.2] * 10) == ("지지", "확인")
    assert hc.verdict_c([0.5] * 10, [0.45] * 10) == ("배제", "확인")
    assert hc.verdict_c([0.5] * 6, [0.35] * 6) == ("약함", "추정")
    # 경계: m ≤ 0.1 배제, 바로 위는 약함; m ≥ 0.2 지지, 바로 아래는 약함
    assert hc.verdict_c([0.1] * 10, [0.0] * 10)[0] == "배제"
    assert hc.verdict_c([0.1 + 1e-10] * 10, [0.0] * 10)[0] == "약함"
    assert hc.verdict_c([0.2] * 10, [0.0] * 10)[0] == "지지"
    assert hc.verdict_c([0.1999999] * 10, [0.0] * 10)[0] == "약함"
    assert hc.verdict_c([0.5] * 4, [0.2] * 4)[0] == "판정 못 함"


def test_verdict_d_e():
    assert hc.verdict_d(10, 4, 3)[0] == "지지"
    assert hc.verdict_d(10, 4, 2)[0] == "약함"
    assert hc.verdict_d(20, 1, 1)[0] == "배제"
    assert hc.verdict_d(4, 4, 4)[0] == "판정 못 함"
    assert hc.verdict_e(10, 3)[0] == "지지"
    assert hc.verdict_e(10, 2)[0] == "약함"
    assert hc.verdict_e(20, 1)[0] == "배제"
