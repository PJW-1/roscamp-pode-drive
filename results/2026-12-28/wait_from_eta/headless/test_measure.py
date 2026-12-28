"""measure.py의 순수 계산 시험: python -m pytest test_measure.py (이 폴더에서, ROS 없이)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import measure as ms  # noqa: E402


# ---- 접촉 · 멈춤 ----
def test_contact_steps_within_a_second_are_one_episode():
    assert ms.episodes([]) == 0
    assert ms.episodes([1.0, 1.1, 1.2, 2.2]) == 1
    assert ms.episodes([1.0, 1.1, 2.2, 9.0]) == 3


def test_body_gap_sign():
    assert ms.body_gap((0, 0, 0), (0.2, 0, 0)) == pytest.approx(0.2 - 0.040 - 0.076)
    assert ms.body_gap((0, 0, 0), (0.05, 0, 0)) < 0


def test_a_stop_needs_motion_first_and_counts_once():
    s = ms.Stops()

    def go(steps, still, driving=True):
        for _ in range(steps):
            s.step(still, 0.0 if still else 0.01, 0.1, driving)
    go(20, True)  # 처음부터 서 있던 것은 세지 않는다
    assert s.count == 0
    go(5, False), go(5, True)  # 0.5 s는 아직 멈춤이 아니다
    assert s.count == 0
    go(30, True)
    assert s.count == 1
    go(1, False), go(30, True)  # 1 cm만 움직이면 같은 멈춤
    assert s.count == 1
    go(5, False), go(30, True)
    assert s.count == 2
    go(5, False), go(30, True, driving=False)  # 도킹 중
    assert s.count == 2


def test_turning_in_place_is_not_standing():
    assert ms.stands((0, 0, math.pi - 0.001), (0, 0, -math.pi + 0.001), 0.1)
    assert not ms.stands((0, 0, 0.0), (0, 0, 0.1), 0.1)
    assert not ms.stands((0, 0, 0.0), (0.01, 0, 0.0), 0.1)


# ---- 길 가르기 ----
def test_outbound_lane():
    assert ms.outbound_lane([(1.8, 0.85), (1.2, 0.88), (0.66, 0.88)]) == "express"
    assert ms.outbound_lane([(1.6, 0.55), (1.2, 0.60), (0.46, 0.62)]) == "middle"
    assert ms.outbound_lane([(1.6, 0.88), (0.6, 0.88)]) == "other"  # 두 자리는 가르는 구간 밖


def test_return_aisles_and_the_gap():
    south = [(0.2, 0.6), (0.8, 0.3), (0.9, 0.2), (1.6, 0.15)]
    middle = [(0.2, 0.6), (0.8, 0.6), (0.95, 0.5), (1.6, 0.3)]
    assert ms.return_aisles(south) == ["south"] and not ms.through_gap(south)
    assert ms.return_aisles(middle) == ["middle"] and not ms.through_gap(middle)
    changed = [(0.8, 0.6), (1.10, 0.42), (1.12, 0.36), (1.6, 0.15)]
    assert ms.return_aisles(changed) == ["middle"] and ms.through_gap(changed)
    assert ms.return_aisles([(0.8, 0.6), (0.6, 0.4), (0.8, 0.2), (0.9, 0.6)]) == ["middle", "south", "middle"]


def test_trips_are_cut_at_the_docks():
    t = ms.Trips("P-3", (1.66, 0.15))
    for docked, x, y in [("", 0.8, 0.2), ("", 1.66, 0.16), ("", 1.66, 0.15), ("WORK", 1.887, 0.505),
                         ("", 1.2, 0.88), ("OUTBOUND", 0.22, 0.887), ("", 0.8, 0.6), ("WORK", 1.887, 0.505),
                         ("", 1.66, 0.15), ("P-1", 0.12, 0.1)]:
        t.step(docked, (x, y))
    assert t.outbound == ["express"]
    assert [(b["from"], b["aisles"], b["q2"]) for b in t.back] == [
        ("P-3", ["south"], True), ("OUTBOUND", ["middle"], False)]


# ---- 짝 통계 ----
def test_trend_edges():
    assert ms.trend([]) == ms.trend([-5.0]) == "모름"
    assert ms.trend([0.0, 0.0, 0.0]) == "같음"
    assert ms.trend([-1.0, -1.0, -1.0]) == "줄어듦"  # 흩어짐 0
    assert ms.trend([1.0, 1.0]) == "늘어남"
    assert ms.trend([-3.0, 1.0, -2.0, 1.0]) == "같음"
    assert ms.trend([-2.0, 0.0]) == "같음"  # 평균 -1, 표준오차 1
    assert ms.mean_se([1.0, 3.0]) == (2.0, pytest.approx(1.0))


# ---- 판정 ----
def one(cell, on, seed, **kw):
    r = {"cell": cell, "on": on, "seed": seed, "sha": "x", "shipped": 2, "orders": 2, "order_s": {"a": 100.0, "b": 120.0},
         "per_min": 1.0, "contacts": 0, "isolated": [], "zone_wait_s": 50.0, "outbound": ["express", "middle"], "lap_s": 100.0,
         "horizon": 0, "standby_left": 0, "kept": 0, "min_body": 0.05, "step_max_s": 0.1, "ended_s": 300.0, "waits": []}
    return {**r, **kw}


def verdict(**kw):
    return ms.judge([one(ms.BASE, True, s, **kw) for s in (1, 2, 3)], [one(ms.BASE, False, s) for s in (1, 2, 3)])


def test_the_same_result_passes_and_so_does_a_higher_rate():
    assert verdict()["합격"] and verdict(per_min=1.2)["합격"]


@pytest.mark.parametrize("key, bad", [("접촉", {"contacts": 1}), ("격리", {"isolated": ["pode1"]}), ("낸 주문", {"shipped": 1}),
                                      ("분당 주문", {"per_min": 0.9})])
def test_each_criterion_alone_fails_the_cell(key, bad):
    v = verdict(**bad)
    assert not v["합격"] and [k for k, x in v.items() if k != "합격" and not x[0]] == [key]


def test_a_drop_inside_two_standard_errors_counts_as_the_same():
    off = [one(ms.BASE, False, s) for s in (1, 2, 3)]
    on = [one(ms.BASE, True, s, per_min=v) for s, v in ((1, 0.9), (2, 1.05), (3, 1.0))]
    assert ms.judge(on, off)["합격"]


def test_one_pair_is_never_a_pass():
    assert not ms.judge([one(ms.BASE, True, 1)], [one(ms.BASE, False, 1)])["합격"]


def test_the_seeds_are_averaged_over_the_cells_first():
    pairs = [(one(c, True, s, per_min=1.0 + s), one(c, False, s)) for c in ms.CELLS for s in (1, 2)]
    assert ms.by_seed(pairs, lambda r: r["per_min"]) == [1.0, 2.0]


# ---- 예상한 기다림과 실제 기다림 ----
def test_the_miss_is_expected_minus_real():
    got = [{"eta": 5.0, "real": 2.0}, {"eta": 1.0, "real": 2.0}]
    assert ms.misses(got, "eta") == (1.0, 2.0, 2.0)
    assert all(math.isnan(v) for v in ms.misses([], "eta"))


# ---- 표 ----
def runs_of(cells, seeds, **on):
    return [one(c, s_on, s, **(on if s_on else {})) for c in cells for s in seeds for s_on in (False, True)]


def test_the_report_passes_only_when_every_cell_passes():
    runs = runs_of(ms.CELLS, (1, 2, 3))
    assert "## 판정: **합격**" in ms.report(runs, [1, 2, 3])
    assert "## 판정: **불합격**" in ms.report([{**r, "contacts": 1} if r["cell"] == ms.ALL and r["on"] and r["seed"] == 2 else r for r in runs], [1, 2, 3])


def test_a_missing_seed_or_cell_leaves_it_unfinished():
    assert "## 판정: 미완" in ms.report(runs_of(ms.CELLS, (1, 2, 3)), [1, 2, 3, 4])
    assert "## 판정: 미완" in ms.report(runs_of(list(ms.CELLS)[:4], (1, 2, 3)), [1, 2, 3])


def test_the_wait_table_counts_only_ways_with_a_held_place():
    held = {"kinds": ["dock"], "real": 3.0, "added": 6.0, "fixed": 6.0, "eta": 4.0, "blind": False}
    free = {"kinds": [], "real": 9.0, "added": 0.0, "fixed": 0.0, "eta": 0.0, "blind": False}
    rows = [x for x in ms.report(runs_of(ms.CELLS, (1, 2), waits=[held, free]), [1, 2]).splitlines() if x.startswith("| 켬 | 도크")]
    assert rows == ["| 켬 | 도크 | 10 | 3.0 | 3.0 / 3.0 / 3.0 | 3.0 / 3.0 / 3.0 | 1.0 / 1.0 / 1.0 | 0 |"]


def test_runs_without_a_cleaner_leave_the_lap_column_empty():
    row = [x for x in ms.report(runs_of(ms.CELLS, (1, 2), lap_s=None), [1, 2]).splitlines() if x.startswith("| " + ms.BASE)][1]
    assert row.split(" | ")[-2] == "-"
