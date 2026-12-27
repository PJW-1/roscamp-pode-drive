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
def one(cell, seed, **kw):
    r = {"cell": cell, "seed": seed, "shipped": 2, "orders": 2, "order_s": {"a": 100.0, "b": 120.0}, "per_min": 1.0,
         "contacts": 0, "zone_wait_s": 50.0, "outbound": ["express", "middle"], "back": [], "aisle_chosen": {},
         "aisle_changed": {}, "slowdowns": 0, "lap_s": 100.0, "covered": 0.9, "step_max_s": 0.1, "stops": 1,
         "blocked_s": 0.0, "guard_stops": 0, "touch_steps": 0, "min_body": None, "isolated": [], "violations": {},
         "ended_s": 300.0}
    return {**r, **kw}


def verdict(cell, **kw):
    return ms.judge(cell, [one(cell, s, **kw) for s in (1, 2, 3)], [one(ms.OFF, s) for s in (1, 2, 3)])


def test_shorter_wait_or_shorter_orders_passes():
    assert verdict(ms.PACE, zone_wait_s=40.0)["통과"]
    assert verdict(ms.AISLE, order_s={"a": 90.0, "b": 120.0})["통과"]
    assert verdict(ms.AISLE, zone_wait_s=40.0, order_s={"a": 190.0, "b": 120.0})["통과"]  # 둘 가운데 하나면 된다


def test_no_improvement_fails():
    v = verdict(ms.PACE)
    assert not v["통과"] and not v["4 나아짐"][0] and all(v[k][0] for k in ("1 주문", "2 접촉", "3 분당 주문"))


@pytest.mark.parametrize("key, bad", [("1 주문", {"shipped": 1}), ("2 접촉", {"contacts": 1}), ("3 분당 주문", {"per_min": 0.9})])
def test_each_criterion_alone_fails_the_cell(key, bad):
    v = verdict(ms.PACE, zone_wait_s=40.0, **bad)
    assert not v["통과"] and [k for k, x in v.items() if k != "통과" and not x[0]] == [key]


def test_an_unshipped_order_in_the_off_runs_counts_too():
    off = [one(ms.OFF, 1, shipped=1), one(ms.OFF, 2)]
    v = ms.judge(ms.PACE, [one(ms.PACE, s, zone_wait_s=40.0) for s in (1, 2)], off)
    assert not v["1 주문"][0] and "끔" in v["1 주문"][1]


def test_a_higher_order_rate_is_fine():
    assert verdict(ms.PACE, zone_wait_s=40.0, per_min=1.2)["통과"]


def test_the_staff_aisle_cell_is_judged_by_its_share():
    assert verdict(ms.EXPRESS, outbound=["express", "express"])["통과"]
    assert not verdict(ms.EXPRESS, zone_wait_s=10.0)["통과"]  # 기다림이 줄어도 비율이 그대로면 불합격
    assert not verdict(ms.EXPRESS, outbound=[])["통과"]


def test_one_pair_is_never_a_pass():
    assert not ms.judge(ms.PACE, [one(ms.PACE, 1, zone_wait_s=1.0)], [one(ms.OFF, 1)])["통과"]


def test_report_marks_missing_seeds_as_unfinished():
    runs = [one(c, s, zone_wait_s=w) for c, w in ((ms.OFF, 50.0), (ms.PACE, 40.0)) for s in (1, 2, 3)]
    row = [x for x in ms.report(runs, [1, 2, 3]).splitlines() if x.startswith("| 1 속도")][0]
    assert row.endswith("| **통과** |")
    row = [x for x in ms.report(runs, [1, 2, 3, 4]).splitlines() if x.startswith("| 1 속도")][0]
    assert row.endswith("| 미완 |") and "| 3/4 |" in row
    assert "짝이 되는 끔 판이 없어" in ms.report([r for r in runs if r["cell"] == ms.PACE], [1, 2, 3])
