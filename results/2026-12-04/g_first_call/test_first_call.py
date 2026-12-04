"""first_call.py의 순수 함수 검사. bag 없이 돈다: python3 -m pytest test_first_call.py -q"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import first_call as fc  # noqa: E402


def test_takeovers_split_on_gap_over_015():
    ct = [0.0, 0.05, 0.10, 0.25, 0.41, 0.46]
    # 0.10 → 0.25는 간격 0.15(넘지 않음), 0.25 → 0.41은 0.16(넘음)
    assert fc.takeovers(ct) == [0, 4]
    assert fc.bursts(ct) == [(0, 4), (4, 6)]


def test_burst_values_first_second_and_rest():
    ct = [10.0 + 0.05 * k for k in range(30)]
    cv = [12.0] * 30
    cv[0], cv[3], cv[25] = 19.0, 54.0, 33.0
    v = fc.burst_values(ct, cv, 0, 30)
    assert v["c1"] == 19.0 and v["max_1s"] == 54.0 and v["max_1s_call"] == 4
    assert abs(v["max_1s_t"] - 0.15) < 1e-9
    assert v["max_after_1s"] == 33.0 and v["med_after_1s"] == 12.0


def test_burst_values_short_burst_has_no_rest():
    v = fc.burst_values([0.0, 0.05], [15.0, 11.0], 0, 2)
    assert v["med_after_1s"] is None and v["max_after_1s"] is None and v["n_calls"] == 2


def test_kinds_first_in_window_is_start():
    w = [(0.0, 10.0), (20.0, None)]
    assert fc.kinds([1.0, 5.0, 15.0, 21.0, 30.0], w) == [
        ("start", 0), ("mid", 0), ("outside", None), ("start", 1), ("mid", 1)]


def test_pair_picks_nearest_inside_band():
    tf = [1.00, 2.00, 2.10]
    assert fc.pair(tf, 2.12) == 2          # 2.00(0.12 앞)과 2.10(0.02 앞) 가운데 가까운 쪽
    assert fc.pair(tf, 1.16) is None       # 1.00은 0.16 앞이라 띠 밖
    assert fc.pair(tf, 0.96) == 0          # 넘김보다 0.04 뒤의 첫 호출은 띠 안
    assert fc.pair(tf, 0.94) is None


def test_profile_and_split_rates():
    ct = [0.05 * k for k in range(30)] + [5.0, 5.05]
    cv = [30.0] + [10.0] * 29 + [45.0, 10.0]
    bs = fc.bursts(ct)
    p = fc.profile(ct, cv, bs)
    assert p[0] == {"call": 1, "n": 2, "p50": 37.5, "max": 45.0, "over25": 2, "over40": 1}
    assert p[1]["n"] == 2 and p[2]["n"] == 1
    s = fc.split_rates(ct, cv, bs)
    assert s["first_1s"]["n"] == 23 and s["first_1s"]["over25"] == 2 and s["after_1s"]["n"] == 9
    assert s["after_1s"]["over25"] == 0


def test_log_lines_window():
    text = "[x] [WARN] [100.500000000] [a]: one\n[x] [WARN] [102.000000000] [a]: two\nno stamp\n"
    assert fc.log_lines(text, 100.0, 1.0, 1.0) == ["[x] [WARN] [100.500000000] [a]: one"]
