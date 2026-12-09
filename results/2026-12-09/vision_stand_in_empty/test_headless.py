"""headless.py 판정 함수: 가짜 기록으로 본다(ROS 없음)."""
from headless import judge


def _recs(drop=None, nonempty_at=None, missing=()):
    out, t = [], 0.05
    while t < 16.0:
        on = 3.0 <= t < 8.0 or 11.0 <= t < 16.0
        if not any(a <= t < b for a, b in missing):
            n = 1 if on or (nonempty_at and abs(t - nonempty_at) < 0.05) else 0
            out.append((t, n, ["object"] * n, "base_footprint", True))
        t += 0.1
    return out


def test_a_steady_run_passes():
    v = judge(_recs())
    assert v["verdict"] == "PASS", v
    assert v["pose_object_ratio"] == 1.0 and v["empty_in_no_pose"] > 50


def test_a_silent_dropout_fails_the_gap():
    v = judge(_recs(missing=[(8.2, 8.6)]))
    assert v["failed"] == ["max_gap_s"]


def test_an_early_end_fails_the_gap():
    v = judge(_recs(missing=[(15.6, 16.0)]))
    assert "max_gap_s" in v["failed"]


def test_a_detection_while_the_pose_is_gone_fails():
    v = judge(_recs(nonempty_at=9.0))
    assert v["failed"] == ["no_pose_empty"]


def test_empty_lists_while_the_pose_is_there_fail_the_ratio():
    recs = [(t, 0, [], f, s) for t, _, _, f, s in _recs()]
    assert "pose_object_ratio" in judge(recs)["failed"]


def test_a_bad_frame_fails():
    recs = _recs()
    recs[0] = (*recs[0][:3], "map", True)
    assert judge(recs)["failed"] == ["bad_header"]
