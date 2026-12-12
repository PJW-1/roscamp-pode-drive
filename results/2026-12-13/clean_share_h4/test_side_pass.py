"""side_pass.py 시험(ROS 없이, 만든 참 자세). python3 -m pytest -q test_side_pass.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import side_pass as sp  # noqa: E402

HZ = 28.0


def line(x0, y0, vx, vy, t0=0.0, t1=20.0):
    n = int((t1 - t0) * HZ)
    return [(t0 + i / HZ, x0 + vx * i / HZ, y0 + vy * i / HZ, 0.0) for i in range(n + 1)]


def scene(cleaner_v=0.02, dy=0.25, shift_x=0.0, cy=0.413):
    """청소 로봇은 청소 줄 y 0.413에서 동쪽으로, 운반 로봇 pode1은 y cy+dy에서 서쪽으로 10 s에 x 0.35에서 만난다."""
    c0 = 0.35 - cleaner_v * 10
    return {"pode3": line(c0 + shift_x, cy, cleaner_v, 0.0),
            "pode1": line(0.35 + 0.04 * 10 + shift_x, cy + dy, -0.04, 0.0),
            "pode2": line(1.5, 0.1, 0.0, 0.0)}


def yld(t, detail):
    return {"t": t, "out": "EventOut", "level": "INFO", "code": "CLEAN_YIELD", "detail": detail, "robot": "pode3"}


def test_carrier_passing_a_moving_cleaner_is_one_event():
    r = sp.detect(scene(), [])
    assert len(r["events"]) == 1
    e = r["events"][0]
    assert e["carrier"] == "pode1" and abs(e["t"] - 10.0) < 0.05 and abs(e["dist_m"] - 0.25) < 0.002
    assert e["carrier_mps"] >= sp.CARRIER_MIN_MPS and e["cleaner_mps"] >= sp.CLEANER_MIN_MPS


def test_clean_yield_for_that_carrier_within_2_s_removes_the_event():
    r = sp.detect(scene(), [yld(11.5, "goes for pode1 to (0.438, 0.537): pode1 waits")])
    assert r["events"] == [] and r["candidates"][0]["clean_yield_near"] == [11.5]


def test_clean_yield_for_the_other_carrier_or_farther_than_2_s_keeps_it():
    rec = [yld(10.5, "goes for pode2 to (0.1, 0.3): pode2 waits"), yld(12.5, "stops for pode1: x"),
           yld(10.0, "goes for pode12 to (0.1, 0.3)")]
    assert len(sp.detect(scene(), rec)["events"]) == 1


def test_stopped_cleaner_is_not_a_side_pass():
    r = sp.detect(scene(cleaner_v=0.0), [])
    assert r["events"] == [] and len(r["candidates"]) == 1 and r["candidates"][0]["cleaner_moving"] is False


def test_slow_cleaner_under_the_threshold_is_not_counted():
    assert sp.detect(scene(cleaner_v=0.015), [])["events"] == []


def test_outside_the_west_floor_is_not_counted():
    r = sp.detect(scene(shift_x=1.0), [])
    assert r["events"] == [] and r["candidates"][0]["in_west"] is False


def test_carrier_outside_the_west_box_is_not_counted():
    # 청소 로봇은 줄 위(상자 안), 운반 로봇은 y 0.163(상자 아래 0.20 밖)
    r = sp.detect(scene(dy=-0.25), [])
    c = r["candidates"][0]
    assert r["events"] == [] and c["in_west"] is False and c["cleaner_on_line"] is True


def test_cleaner_off_the_cleaning_lines_is_not_counted():
    # y 0.45는 상자 안이지만 가장 가까운 줄 0.413에서 0.037 m: 0.03 밖
    r = sp.detect(scene(cy=0.45), [])
    c = r["candidates"][0]
    assert r["events"] == [] and c["in_west"] is True and c["cleaner_on_line"] is False


def test_cleaner_within_0_03_of_a_line_counts():
    assert len(sp.detect(scene(cy=0.413 + 0.029), [])["events"]) == 1


def test_cleaner_past_the_line_end_is_off_the_line():
    assert sp.on_line(0.638, 0.588) and not sp.on_line(0.638 + 0.031, 0.588)
    # 줄 2(y 0.488)는 넓은 곳 줄이 아니다
    assert not sp.on_line(0.40, 0.488)
    assert not sp.on_line(0.10, 0.312)  # 줄 서쪽 끝 0.138에서 0.038


def test_farther_than_near_m_is_no_candidate():
    assert sp.detect(scene(dy=0.45), [])["candidates"] == []


def test_missing_truth_gives_nothing():
    assert sp.detect({"pode3": [], "pode1": line(0, 0.3, 0.1, 0)}, [])["candidates"] == []


def test_local_minima_takes_the_first_of_a_flat_bottom_and_skips_none():
    ts = [i * 0.1 for i in range(40)]
    ds = [1.0 - 0.1 * i if i < 5 else 0.5 if i < 15 else None if i == 20 else 0.5 + 0.05 * (i - 15)
          for i in range(40)]
    assert sp.local_minima(ts, ds) == [5]


def test_two_separate_meetings_are_two_events():
    tr = scene()
    back = line(0.35 - 0.04 * 10, 0.663, 0.04, 0.0, t0=20.0 + 1 / HZ, t1=40.0)
    cleaner_back = line(0.55, 0.413, -0.02, 0.0, t0=20.0 + 1 / HZ, t1=40.0)
    tr["pode1"] = tr["pode1"] + back
    tr["pode3"] = tr["pode3"] + cleaner_back
    ev = sp.detect(tr, [])["events"]
    assert [round(e["t"]) for e in ev] == [10, 30]


def test_a_minimum_next_to_a_truth_gap_is_not_counted():
    sc = scene()
    # 최접근(t 10.0) 바로 뒤 1 s 동안 운반 로봇 참 자세가 빠졌다(그 사이가 더 가까웠을 수 있다)
    sc["pode1"] = [p for p in sc["pode1"] if not (10.0 < p[0] < 11.0)]
    assert sp.detect(sc, [])["events"] == []


def test_truth_missing_while_the_cleaner_is_on_a_wide_line_is_reported_as_unseen():
    sc = scene()
    assert sp.detect(sc, [])["unseen_s"] == {"pode1": 0.0, "pode2": 0.0}
    sc["pode1"] = [p for p in sc["pode1"] if not (10.0 < p[0] < 11.0)]
    r = sp.detect(sc, [])
    assert r["events"] == [] and 0.9 < r["unseen_s"]["pode1"] <= 1.0


def test_truth_missing_while_the_cleaner_stands_on_a_line_is_not_unseen():
    sc = scene(cleaner_v=0.0)
    sc["pode1"] = [p for p in sc["pode1"] if not (10.0 < p[0] < 11.0)]
    assert sp.detect(sc, [])["unseen_s"]["pode1"] == 0.0
