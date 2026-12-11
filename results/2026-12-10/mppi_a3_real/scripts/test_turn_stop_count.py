"""turn_stop_count.py 시험(합성 자료)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import turn_stop_count as tsc  # noqa: E402


def fwd(t):
    return (t, 0.1, 0.0)


def rot(t, w=0.5):
    return (t, 0.0, w)


def odom(t, v=0.0, w=0.0):
    return (t, 0.0, 0.0, 0.0, v, w)


def run(cmd, od, t0=0.0, t1=100.0):
    return tsc.count_leg(cmd, od, t0, t1)


def rots(t, n, dt=0.1):
    return [rot(round(t + i * dt, 6)) for i in range(n)]


def test_start_and_arrival_rotation_excluded():
    # 출발 회전 0~0.5, 전진 1.0~1.5, 가던 중 회전 2.0~2.5, 전진 3.0~3.5, 도착 회전 4.0~4.5
    cmd = rots(0.0, 6) + [fwd(1.0), fwd(1.5)] + rots(2.0, 6) + [fwd(3.0), fwd(3.5)] + rots(4.0, 6)
    r = run(cmd, [])
    assert r["pieces_all"] == 1
    assert r["turns"] == 1
    assert r["piece_s"] == pytest.approx(0.5)


def test_turn_length_boundary_0p3():
    def leg(n):  # n개 표본, 0.1 s 간격 -> 길이 (n-1)*0.1
        return [fwd(0.0), fwd(0.5)] + rots(1.0, n) + [fwd(3.0)]
    assert run(leg(4), [])["turns"] == 1   # 0.3 s: 센다
    assert run(leg(3), [])["turns"] == 0   # 0.2 s: 안 센다
    assert run(leg(3), [])["pieces_all"] == 1


def test_join_boundary():
    # 간격 0.14 s면 이어져 한 조각, 0.16 s면 끊어짐(0.15 경계는 부동소수점이라 피함)
    base = [fwd(0.0), fwd(0.5)]
    joined = base + [rot(1.0), rot(1.14), rot(1.28), rot(1.42), fwd(3.0)]
    split = base + [rot(1.0), rot(1.16), rot(1.32), rot(1.48), fwd(3.0)]
    assert run(joined, [])["pieces_all"] == 1
    assert run(joined, [])["turns"] == 1  # 0.42 s
    assert run(split, [])["pieces_all"] == 4
    assert run(split, [])["turns"] == 0


def test_samples_outside_window_ignored():
    cmd = rots(0.0, 4) + [fwd(1.0), fwd(1.5), fwd(2.0)]
    assert run(cmd, [], 0.9, 2.0)["pieces_all"] == 0  # 앞 회전은 창 밖
    # 창 밖 전진(0.0, 5.0)이 tf/tl을 늘리지 않는다: 창 안 전진은 2.0 하나뿐이라 회전은 tf 앞
    cmd2 = [fwd(0.0)] + rots(1.0, 5) + [fwd(2.0), fwd(5.0)]
    r = run(cmd2, [], 0.5, 3.0)
    assert r["turns"] == 0 and r["pieces_all"] == 0


def test_stop_boundary_0p5():
    cmd = [fwd(0.0), fwd(10.0)]

    def od(length):
        return [odom(1.0 + i * 0.1) for i in range(int(round(length / 0.1)) + 1)] + [odom(5.0, v=0.1)]
    assert run(cmd, od(0.5))["stops"] == 0   # 정확히 0.5 s는 넘지 않음
    assert run(cmd, od(0.6))["stops"] == 1


def test_rotating_is_not_stop():
    cmd = [fwd(0.0), fwd(10.0)]
    od = [odom(1.0 + i * 0.1, w=0.3) for i in range(20)]
    assert run(cmd, od)["stops"] == 0


def test_two_stops_counted():
    cmd = [fwd(0.0), fwd(10.0)]
    od = ([odom(1.0 + i * 0.1) for i in range(8)] + [odom(2.0, v=0.1)]
          + [odom(3.0 + i * 0.1) for i in range(8)] + [odom(4.0, v=0.1)])
    assert run(cmd, od)["stops"] == 2


def test_odom_gap_breaks_run_and_notes():
    cmd = [fwd(0.0), fwd(10.0)]
    od = [odom(1.0), odom(1.2), odom(2.0), odom(2.2)]  # 0.8 s 끊김, 줄은 각각 0.2 s
    r = run(cmd, od)
    assert r["stops"] == 0
    assert "odom 끊김" in r["note"]


def test_odom_outside_forward_span_ignored():
    cmd = [fwd(5.0), fwd(10.0)]
    od = [odom(i * 0.1) for i in range(30)]  # 0~2.9 s는 tf(5) 앞
    assert run(cmd, od)["stops"] == 0


def test_no_forward_is_unknown():
    r = run(rots(0.0, 4), [odom(0.0)])
    assert r["turns"] is None and r["stops"] is None and r["pieces_all"] is None
    assert r["note"]


def test_aggregate_by_kind():
    rows = [
        {"kind": "trip", "turns": 2, "stops": 1, "pieces_all": 3, "piece_s": 1.0},
        {"kind": "trip", "turns": 4, "stops": 0, "pieces_all": 4, "piece_s": 2.0},
        {"kind": "cart", "turns": None, "stops": None, "pieces_all": None, "piece_s": None},
    ]
    agg = tsc.aggregate(rows)
    assert agg["trip"]["turns_sum"] == 6 and agg["trip"]["turns_mean"] == pytest.approx(3.0)
    assert agg["trip"]["n"] == 2
    assert agg["cart"]["n"] == 0
