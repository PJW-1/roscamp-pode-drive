import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from settle_compare import pct, summarize


def test_summarize():
    rows = [{"w1": 1.0, "wh": 0.9, "w2": 0.9, "w4": 0.5, "calls": [10.0, 30.0, 12.0, 11.0]},
            {"w1": 0.3, "wh": None, "w2": 0.3, "w4": 0.3, "calls": [9.0, 10.0]}]
    s = summarize(rows)
    assert s["n"] == 2 and s["w1_ge08"] == 1 and s["w1_ge04"] == 1
    assert s["wh_n"] == 1 and s["wh_ge08"] == 1 and s["w2_ge08"] == 1 and s["w4_ge08"] == 0
    assert s["calls_n"] == 6 and s["max"] == 30.0 and s["over25"] == 1 and s["take_over25"] == 1


def test_pct():
    assert pct([1, 2, 3, 4], 0.0) == 1 and pct([1, 2, 3, 4], 1.0) == 4
