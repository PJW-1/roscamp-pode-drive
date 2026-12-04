import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from settle_compare import interp_abs, make_row, pct, summarize


def is_rot(v, w):
    return abs(v) < 1e-3 and abs(w) > 1e-3


OT = [0.0 + 0.1 * i for i in range(30)]
OW = [1.0] * 30
CMD_ROT = [(0.9, 0.0, 1.0)]


def row(ct, cmd=None, other=(), ow=OW):
    cv = [1.0] * len(ct)
    return make_row(ct, cv, 0, len(ct), cmd if cmd is not None else CMD_ROT + [(1.0, 0.05, 0.9)], is_rot, OT, ow, list(other))


def test_summarize():
    rows = [{"w1": 1.0, "wh": 0.9, "w2": 0.9, "w4": 0.5, "mixed": False, "calls": [10.0, 30.0, 12.0, 11.0]},
            {"w1": 0.3, "wh": None, "w2": 0.3, "w4": None, "mixed": True, "calls": [9.0, 10.0]}]
    s = summarize(rows)
    assert s["n"] == 2 and s["w1_ge08"] == 1 and s["w1_ge04"] == 1 and s["mixed"] == 1
    assert s["wh_n"] == 1 and s["wh_ge08"] == 1 and s["w2_n"] == 2 and s["w2_ge08"] == 1
    assert s["w4_n"] == 1 and s["w4_ge08"] == 0 and s["w1_ge08_and_w4_ge08"] == 0
    assert s["calls_n"] == 6 and s["max"] == 30.0 and s["over25"] == 1 and s["take_over25"] == 1


def test_pct():
    assert pct([1, 2, 3, 4], 0.0) == 1 and pct([1, 2, 3, 4], 1.0) == 4


def test_short_burst_has_no_w2_w4():
    r = row([1.0])
    assert r["w2"] is None and r["w4"] is None
    r = row([1.0, 1.05, 1.1])
    assert r["w2"] is not None and r["w4"] is None
    r = row([1.0, 1.05, 1.1, 1.15])
    assert r["w4"] is not None and len(r["calls"]) == 4


def test_sign_interpolated_before_abs():
    assert interp_abs(0.05, [0.0, 0.1], [1.0, -1.0]) == 0.0
    ow = [1.0 if i % 2 == 0 else -1.0 for i in range(30)]
    assert row([0.95, 1.0], ow=ow)["w1"] < 0.1


def test_calls_limited_to_burst():
    assert len(make_row([1.0, 1.05, 9, 9, 9], [1.0] * 5, 0, 2, CMD_ROT + [(1.0, 0.05, 0.9)], is_rot, OT, OW, [])["calls"]) == 2


def test_other_controller_blocks_handoff():
    r = row([0.95, 1.05], other=[0.97])
    assert r["mixed"] is True and r["wh"] is None
    r = row([0.95, 1.05], other=[5.0])
    assert r["mixed"] is False and r["wh"] is not None


def test_not_after_rotation_is_dropped():
    assert row([1.0], cmd=[(0.9, 0.1, 0.0), (1.0, 0.05, 0.9)]) is None
    assert row([1.0], cmd=[(0.2, 0.0, 1.0)]) is None


def test_same_time_cmd_split():
    # t == 첫 호출인 명령은 앞 명령이 아니라 넘김 탐색 쪽이다
    r = row([1.0], cmd=CMD_ROT + [(1.0, 0.05, 0.9)])
    assert r is not None and r["wh"] is not None
