"""breakdown_2b.py의 띠 가르기 시험: 판정 도구 ratio_in(lo <= v <= hi)과 같게 가른다."""
import importlib.util
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("breakdown_2b", HERE / "breakdown_2b.py")
B = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(B)


def test_band_edges_are_inside_like_the_judge():
    assert B.band_of(0.033, 0.033, 0.050) == "in"
    assert B.band_of(0.050, 0.033, 0.050) == "in"
    assert B.band_of(0.03299, 0.033, 0.050) == "below"
    assert B.band_of(0.05001, 0.033, 0.050) == "above"


def test_non_finite_is_never_in_band():
    for v in (math.nan, math.inf, -math.inf):
        assert B.band_of(v, 0.033, 0.050) != "in"
        assert B.G.ratio_in([v], 0.033, 0.050) == 0.0


def test_band_matches_judge_on_finite_values():
    lo, hi = 0.033, 0.050
    for v in (0.0329999, 0.033, 0.04, 0.05, 0.0500001, -1.0, 1.0):
        assert (B.band_of(v, lo, hi) == "in") == (B.G.ratio_in([v], lo, hi) == 1.0)


def test_summary_counts_non_finite():
    row = {"leg": "edge 2", "pos": "end", "corner": True, "wall": "E", "band": "nonfinite", "lidar_band_mm": "33-50"}
    text = B.summarize([row])
    assert "nonfinite 1" in text
