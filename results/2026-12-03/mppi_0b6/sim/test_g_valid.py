"""g_valid.py 시험: 요약 줄 읽기와 유효 조건."""
import g_valid as gv

LINE = ("[controller_server-9] [WARN] [1796.1] [pode1.controller_server]: delay_comp FollowPathMPPI_G: calls=4000 "
        "predicted=3990 unknown_cmd=40 stamp_bad=2 horizon_ms_mean=85.0 dyaw_abs_mean=0.0123 predict_us_mean=3.2 "
        "predict_us_max=41.0 predict_over_500us=0")


def test_summary_is_read_from_the_last_matching_line():
    old = LINE.replace("calls=4000", "calls=7")
    s = gv.parse_summary("x\n" + old + "\n" + LINE + "\nother line", "FollowPathMPPI_G")
    assert s["calls"] == 4000 and s["predicted"] == 3990 and s["unknown_cmd"] == 40 and s["stamp_bad"] == 2
    assert s["horizon_ms_mean"] == 85.0 and s["predict_us_max"] == 41.0
    assert gv.parse_summary(LINE, "FollowPathMPPI_L1") is None
    assert gv.parse_summary("", "FollowPathMPPI_G") is None


def test_valid_needs_all_three():
    s = gv.parse_summary(LINE, "FollowPathMPPI_G")
    assert gv.valid(s, 0.036) == {"odom_interval": True, "predicted": True, "unknown_cmd": True, "ok": True,
                                  "verdict": "유효"}
    assert gv.valid(s, 0.020)["verdict"] == "유효하지 않음"
    assert gv.valid(s, 0.0401)["ok"] is False
    assert gv.valid(dict(s, predicted=3599), 0.036)["predicted"] is False
    assert gv.valid(dict(s, predicted=3600), 0.036)["predicted"] is True
    assert gv.valid(dict(s, unknown_cmd=201), 0.036)["unknown_cmd"] is False
    assert gv.valid(dict(s, unknown_cmd=200), 0.036)["ok"] is True


def test_a_missing_summary_or_no_calls_is_unknown_not_valid():
    for s in (None, {}, {"calls": 0, "predicted": 0, "unknown_cmd": 0}):
        v = gv.valid(s, 0.036)
        assert v["ok"] is False and v["verdict"] == "모름" and v["predicted"] is None
    assert gv.valid(gv.parse_summary(LINE, "FollowPathMPPI_G"), None)["verdict"] == "모름"
    # 요약 줄이 없어도 odom 간격이 틀리면 유효하지 않다
    assert gv.valid(None, 0.02)["verdict"] == "유효하지 않음"
