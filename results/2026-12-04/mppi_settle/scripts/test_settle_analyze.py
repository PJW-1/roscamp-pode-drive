import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import settle_analyze as sa  # noqa: E402

GS, G, RPP = sa.GS, sa.G, sa.RPP


def _row(ctl, leg, rep, time_s=10.0, ok=True, reint=1.0, contact=False, blocked=0, stall=0.0, settle=0.0):
    dc = ctl != RPP
    return {"controller": ctl, "leg": leg, "repeat": rep, "ok": ok, "time_s": time_s,
            "body_min_m": 0.0 if contact else 0.05, "blocked": blocked, "stall_far_s": stall,
            "rtf": 1.0, "missed_loops": 0, "compute_ms": [5.0, 6.0] if dc else [],
            "reint_s": reint if dc else None, "reint_n": 1 if dc else None,
            "settle_s": settle if dc else None, "settle_n": int(settle > 0) if dc else None,
            "settle_waits": [settle] if dc and settle else ([] if dc else None)}


def _rows(gs_time=10.0, g_time=10.0, gs_reint=0.5, g_reint=1.0, **kw):
    rows = []
    for d in ("to_e3", "to_oout"):
        for r in range(10):
            rows.append(_row(GS, d, r, gs_time, reint=gs_reint, settle=0.2, **kw))
            rows.append(_row(G, d, r, g_time, reint=g_reint))
            rows.append(_row(RPP, d, r, 8.0))
    return rows


VALID = {"ST_oe3": {G: True, f"{G}:settle": True, GS: True, f"{GS}:settle": True},
         "ST_e3box": {G: True, f"{G}:settle": True, GS: True, f"{GS}:settle": True}}


def _judge(oe3_rows, box_rows, valid=VALID):
    return sa.judge(sa.ctl_stats(oe3_rows, "oe3"), sa.ctl_stats(box_rows, "e3_box"), valid)


def test_pass_when_all_five_hold():
    v = _judge(_rows(), _rows())
    assert v["grade"] == "통과", v
    assert v["reint"] == [0.5, 1.0] and v["time"] == [10.0, 10.0]


def test_reengagement_equal_to_g_fails_item_4():
    v = _judge(_rows(gs_reint=1.0), _rows())
    assert v["grade"] == "미달" and v["failed"] == ["4"]


def test_slower_than_g_fails_item_5():
    v = _judge(_rows(gs_time=10.1), _rows())
    assert v["failed"] == ["5"]


def test_e3box_reengagement_is_not_judged():
    v = _judge(_rows(), _rows(gs_reint=5.0))
    assert v["grade"] == "통과"


def test_contact_stall_and_failure_in_e3box_fail():
    box = _rows()
    box[0] = _row(GS, "to_e3", 0, contact=True)
    box[3] = _row(GS, "to_e3", 1, blocked=1)
    box[6] = _row(GS, "to_e3", 2, ok=False)
    v = _judge(_rows(), box)
    assert v["failed"] == ["1", "2", "3"]


def test_missing_legs_or_invalid_cell_cannot_judge():
    rows = [r for r in _rows() if not (r["controller"] == GS and r["repeat"] == 9)]
    assert _judge(rows, _rows())["grade"].startswith("판정 못 함")
    bad = {**VALID, "ST_oe3": {**VALID["ST_oe3"], f"{GS}:settle": None}}
    assert _judge(_rows(), _rows(), bad)["grade"].startswith("판정 못 함")


def test_a_seen_failure_is_a_fail_even_with_unknown_values():
    rows = _rows(gs_reint=2.0)
    bad = {**VALID, "ST_oe3": {**VALID["ST_oe3"], GS: None}}
    assert _judge(rows, _rows(), bad)["grade"] == "미달"


def test_g_failure_makes_items_4_and_5_unknown():
    """G에 실패 구간이 있으면 4 · 5번은 견줄 수 없다(기준 4절): 후보 재개입이 커도 미달이 아니라 판정 못 함."""
    rows = _rows(gs_reint=2.0)
    i = next(k for k, r in enumerate(rows) if r["controller"] == G)
    rows[i] = _row(G, rows[i]["leg"], rows[i]["repeat"], ok=False)
    v = _judge(rows, _rows())
    assert v["items"]["4"] is None and v["items"]["5"] is None
    assert v["grade"].startswith("판정 못 함"), v


def test_short_candidate_is_unknown_not_a_partial_mean_fail():
    rows = [r for r in _rows(gs_reint=2.0, gs_time=11.0) if not (r["controller"] == GS and r["repeat"] == 9)]
    v = _judge(rows, _rows())
    assert v["items"]["4"] is None and v["items"]["5"] is None
    assert v["grade"].startswith("판정 못 함"), v


def test_unknown_reengagement_is_unknown():
    rows = _rows()
    i = next(k for k, r in enumerate(rows) if r["controller"] == GS)
    rows[i] = {**rows[i], "reint_s": None}
    v = _judge(rows, _rows())
    assert v["items"]["4"] is None and v["grade"].startswith("판정 못 함")


def test_ctl_stats_directions_and_waits():
    st = sa.ctl_stats(_rows(), "oe3")
    s = st[GS]
    assert s["reint_mean"] == pytest.approx(0.5) and s["dir"]["to_e3"]["reint_n"] == 10
    assert s["settle_s"] == pytest.approx(0.2) and s["settle_n"] == 20 and s["wait_max"] == pytest.approx(0.2)
    assert st[RPP]["reint_mean"] is None and st[RPP]["unknown"] == 0


LINE = ("[controller_server-1] [WARN] [1.0] [controller_server]: delay_comp_settle FollowPathMPPI_G_settle: "
        "handoffs=12 settles=9 timeouts=1 blocked=0 wait_s_mean=0.210 wait_s_max=0.400 "
        "w_start_abs_mean=0.650 w_end_abs_mean=0.280")


def test_settle_line_checks():
    s = sa.parse_settle(LINE, GS)
    assert s["handoffs"] == 12 and s["wait_s_max"] == 0.4
    assert sa.settle_ok(LINE, GS) is True
    assert sa.settle_ok(LINE, G) is True  # G 이름의 정착 줄은 없다
    assert sa.settle_ok("", GS) is None
    assert sa.settle_ok(LINE.replace("handoffs=12 settles=9", "handoffs=3 settles=0"), GS) is False
    assert sa.settle_ok(LINE.replace("FollowPathMPPI_G_settle:", "FollowPathMPPI_G:"), G) is False


def test_handoff_stats():
    rows = [{"w_odom_h": "0.5", "w_cmd_h": "0.6", "overshoot_size": "0.1", "class": "overshoot"},
            {"w_odom_h": "-0.2", "w_cmd_h": "-0.3", "overshoot_size": "0.0", "class": "attach"}]
    h = sa.handoff_stats(rows)
    assert h["n"] == 2 and h["w_hi_frac"] == 0.5 and h["w_odom_mean"] == pytest.approx(0.35)
    assert h["over_deg_max"] == pytest.approx(5.7296, abs=1e-3) and h["overshoot_frac"] == 0.5
