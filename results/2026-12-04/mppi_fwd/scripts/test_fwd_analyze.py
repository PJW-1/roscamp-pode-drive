"""fwd_analyze.py 판정 · 실시간 비 보충 · 유효 조건 시험(ROS 없이 돈다)."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fwd_analyze as fa  # noqa: E402

GF, G, RPP = fa.GF, fa.G, fa.RPP


def _row(ctl, leg, rep, time_s=10.0, ok=True, reint=1.0, contact=False, blocked=0):
    dc = ctl != RPP
    return {"controller": ctl, "leg": leg, "repeat": rep, "ok": ok, "time_s": time_s,
            "body_min_m": 0.0 if contact else 0.05, "blocked": blocked, "stall_far_s": 0.0,
            "rtf": 1.0, "missed_loops": 0, "compute_ms": [5.0] if dc else [],
            "reint_s": reint if dc else None, "reint_n": 1 if dc else None,
            "settle_s": 0.0 if dc else None, "settle_n": 0 if dc else None, "settle_waits": [] if dc else None}


def _rows(gf_time=10.0, g_time=10.0, gf_reint=1.0, g_reint=1.0, spread=0.0):
    rows = []
    for d in ("to_e3", "to_oout"):
        for r in range(10):
            s = spread * (1 if r % 2 else -1)
            rows.append(_row(GF, d, r, gf_time + s, reint=gf_reint + s))
            rows.append(_row(G, d, r, g_time + s, reint=g_reint + s))
            rows.append(_row(RPP, d, r, 8.0))
    return rows


def _seen(rows):
    return fa.seen_bad(rows)


VALID = {"FW_oe3": {G: True, GF: True, f"{GF}:rev": True}, "FW_e3box": {G: True, GF: True, f"{GF}:rev": True}}


def _judge(oe3, box, valid=VALID, seen_oe3=None, seen_box=None):
    seen = {"oe3": _seen(seen_oe3 if seen_oe3 is not None else oe3),
            "e3_box": _seen(seen_box if seen_box is not None else box)}
    return fa.judge(fa.ctl_stats(oe3, "oe3"), fa.ctl_stats(box, "e3_box"), seen, valid)


def test_controller_list_is_this_cell():
    assert set(fa.ctl_stats(_rows(), "oe3")) == {GF, G, RPP}
    assert fa.sa.ORDER == [fa.sa.GS, G, RPP]  # 정착 칸 도구 값은 그대로


def test_pass_when_equal_to_g():
    v = _judge(_rows(spread=0.5), _rows())
    assert v["grade"] == "통과", v


def test_slower_within_2se_passes_and_beyond_fails():
    # 판마다 ±0.5 s 흩어짐: 방향마다 SE = sqrt(2 · 0.263/10) ≈ 0.23, 2 SE ≈ 0.46
    assert _judge(_rows(gf_time=10.4, spread=0.5), _rows())["items"]["5"] is True
    v = _judge(_rows(gf_time=10.5, spread=0.5), _rows())
    assert v["grade"] == "미달" and v["failed"] == ["5"]


def test_more_reengagement_beyond_2se_fails_item_4():
    # 20구간 ±0.5: SE = sqrt(2 · 0.263/20) ≈ 0.16, 2 SE ≈ 0.32
    assert _judge(_rows(gf_reint=1.3, spread=0.5), _rows())["items"]["4"] is True
    v = _judge(_rows(gf_reint=1.4, spread=0.5), _rows())
    assert v["failed"] == ["4"]


def test_zero_spread_needs_no_worse_than_g():
    assert _judge(_rows(gf_time=10.01), _rows())["failed"] == ["5"]


def test_e3box_time_and_reengagement_are_not_judged():
    assert _judge(_rows(), _rows(gf_time=20.0, gf_reint=9.0))["grade"] == "통과"


def test_failure_contact_stall_in_box_fail():
    box = _rows()
    box[0] = _row(GF, "to_e3", 0, contact=True)
    box[3] = _row(GF, "to_e3", 1, blocked=1)
    box[6] = _row(GF, "to_e3", 2, ok=False)
    assert _judge(_rows(), box)["failed"] == ["1", "2", "3"]


def test_a_contact_in_a_dropped_leg_still_fails():
    """버린 판(실시간 비 미달)의 접촉 · 실패도 본다."""
    dropped = [_row(GF, "to_e3", 99, contact=True), _row(GF, "to_oout", 99, ok=False)]
    v = _judge(_rows(), _rows(), seen_oe3=_rows() + dropped)
    assert v["failed"] == ["1", "3"]


def test_missing_legs_or_invalid_cell_cannot_judge():
    rows = [r for r in _rows() if not (r["controller"] == GF and r["repeat"] == 9)]
    assert _judge(rows, _rows())["grade"].startswith("판정 못 함")
    bad = {**VALID, "FW_oe3": {**VALID["FW_oe3"], f"{GF}:rev": False}}
    assert _judge(_rows(), _rows(), bad)["grade"].startswith("판정 못 함")


def test_g_failure_makes_items_4_5_unknown():
    rows = _rows()
    rows[1] = _row(G, "to_e3", 0, ok=False)
    v = _judge(rows, _rows())
    assert v["items"]["4"] is None and v["items"]["5"] is None and v["grade"].startswith("판정 못 함")


# ---- 실시간 비 보충 · 유효 조건 (구간 기록 파일로) ----
def _leg(ctl, rep, leg, rtf=1.0, cmd_v=0.1):
    return {"controller": ctl, "repeat": rep, "leg": leg, "scenario": "oe3", "t_start": 0.0, "t_end": 10.0,
            "wall_s": 10.0 / rtf, "cmd": [[t * 0.1, cmd_v, 0.0] for t in range(100)],
            "truth": [[t * 0.1, 0.01 * t, 0.0, 0.0] for t in range(101)]}


def _write_cell(root, cell, legs, ctls):
    d = root / cell
    (d / "legs").mkdir(parents=True)
    (d / "oe3").mkdir()
    (d / "oe3" / "launch_1.out").write_text("", encoding="utf-8")
    (d / "cell.txt").write_text(f"cell {cell} domain 78 config x scenario oe3 controllers {' '.join(ctls)} repeats 10\n",
                                encoding="utf-8")
    for i, leg in enumerate(legs):
        (d / "legs" / f"{i:03d}.json").write_text(json.dumps(leg), encoding="utf-8")


def test_shortfall_counts_slow_reps_and_r1_fills_them(tmp_path):
    legs = [_leg(c, r, d, rtf=0.8 if (c == GF and r == 3) else 1.0)
            for c in (GF, G) for r in range(10) for d in ("to_e3", "to_oout")]
    _write_cell(tmp_path, "FW_oe3", legs, [GF, G])
    lines, need, info = fa.shortfall(tmp_path, "FW_oe3")
    assert need == {GF: 1} and info["dropped"] == [(GF, 3)]
    assert sum(" drop" in x for x in lines) == 2
    _write_cell(tmp_path, "FW_oe3_r1", [_leg(GF, 0, d) for d in ("to_e3", "to_oout")], [GF])
    _, need, info = fa.shortfall(tmp_path, "FW_oe3")
    assert need == {} and info["added"] == {GF: [0]}


def test_valid_reverse_item_sees_any_reverse_command(tmp_path):
    legs = [_leg(GF, 0, "to_e3"), _leg(GF, 0, "to_oout", cmd_v=-0.02), _leg(G, 0, "to_e3", cmd_v=-0.02)]
    _write_cell(tmp_path, "FW_oe3", legs, [GF, G])
    v = fa.cell_valid(tmp_path, tmp_path / "out", "FW_oe3", "oe3")["FW_oe3"]
    assert v[f"{GF}:rev"] is False
    assert v[f"{GF}:settle"] is True and v[f"{G}:settle"] is True
    assert v[GF] is None  # g_valid 결과가 없으면 모름


# ---- Codex 검토(8d08df0c) 반영 ----
def test_seen_slowdown_fails_even_if_a_body_distance_is_unknown():
    """지적 1: 몸 거리만 모르는 구간이 있어도 재개입 · 시간에서 본 악화는 미달."""
    rows = _rows(gf_time=12.0, gf_reint=3.0, spread=0.5)
    rows[0] = {**rows[0], "body_min_m": None}
    v = _judge(rows, _rows())
    assert v["grade"] == "미달" and "4" in v["failed"] and "5" in v["failed"]


def test_unknown_rpp_value_cannot_judge():
    """지적 2: RPP 구간의 몸 거리 · 시간을 몰라도 판정 못 함."""
    rows = _rows()
    i = next(k for k, r in enumerate(rows) if r["controller"] == RPP)
    rows[i] = {**rows[i], "body_min_m": None}
    v = _judge(rows, _rows())
    assert v["grade"].startswith("판정 못 함") and not v["failed"]


def test_unknown_body_in_a_dropped_leg_cannot_pass():
    """지적 3: 버린 판의 G_fwd 몸 거리를 모르면 접촉 없음이 아니라 모름."""
    dropped = [{**_row(GF, "to_e3", 99), "body_min_m": None}]
    v = _judge(_rows(), _rows(), seen_oe3=_rows() + dropped)
    assert v["grade"].startswith("판정 못 함")


def test_shortfall_flags_a_rep_with_a_missing_leg(tmp_path):
    """지적 4: 실시간 비와 상관없이 구간이 빠진 판은 incomplete로 알린다(보충하지 않고 멈춤)."""
    legs = [_leg(c, r, d) for c in (GF, G) for r in range(10) for d in ("to_e3", "to_oout")
            if not (c == G and r == 2 and d == "to_oout")]
    _write_cell(tmp_path, "FW_oe3", legs, [GF, G])
    _, need, info = fa.shortfall(tmp_path, "FW_oe3")
    assert need == {} and info["incomplete"] == {G: True}


def test_shortfall_slow_rep_is_not_incomplete(tmp_path):
    legs = [_leg(c, r, d, rtf=0.8 if (c == GF and r == 3) else 1.0)
            for c in (GF, G) for r in range(10) for d in ("to_e3", "to_oout")]
    _write_cell(tmp_path, "FW_oe3", legs, [GF, G])
    _, need, info = fa.shortfall(tmp_path, "FW_oe3")
    assert need == {GF: 1} and info["incomplete"] == {}


def test_missing_leg_in_a_slow_rep_is_still_incomplete(tmp_path):
    """재검토 1: 남은 구간이 느려 판이 버려져도, 원자료에서 빠진 구간을 본다."""
    legs = [_leg(c, r, d, rtf=0.8 if (c == GF and r == 3) else 1.0)
            for c in (GF, G) for r in range(10) for d in ("to_e3", "to_oout")
            if not (c == GF and r == 3 and d == "to_oout")]
    _write_cell(tmp_path, "FW_oe3", legs, [GF, G])
    _, _, info = fa.shortfall(tmp_path, "FW_oe3")
    assert info["incomplete"] == {GF: True}


def test_incomplete_rep_in_r1_is_flagged(tmp_path):
    legs = [_leg(c, r, d) for c in (GF, G) for r in range(10) for d in ("to_e3", "to_oout")]
    _write_cell(tmp_path, "FW_oe3", legs, [GF, G])
    _write_cell(tmp_path, "FW_oe3_r1", [_leg(G, 0, "to_e3")], [G])
    _, _, info = fa.shortfall(tmp_path, "FW_oe3")
    assert info["incomplete"] == {G: True}


def test_unknown_time_does_not_hide_seen_reengagement_worsening():
    """재검토 2: 시간 하나를 몰라도 재개입 악화는 미달, 재개입 하나를 몰라도 시간 악화는 미달."""
    rows = _rows(gf_reint=3.0, spread=0.5)
    i = next(k for k, r in enumerate(rows) if r["controller"] == GF)
    rows[i] = {**rows[i], "time_s": None}
    v = _judge(rows, _rows())
    assert v["grade"] == "미달" and "4" in v["failed"]
    rows = _rows(gf_time=12.0, spread=0.5)
    rows[i] = {**rows[i], "reint_s": None}
    v = _judge(rows, _rows())
    assert v["grade"] == "미달" and "5" in v["failed"]


def test_settle_cmd_n_unknown_is_not_zero():
    """재검토 3: 모르는 구간이 있으면 합도 모름, RPP는 값 없음."""
    base = {"rev_n": 0, "cmd_n": 10, "w": 1.0, "w_rev": 0.0, "w_move": 1.0, "w_rev_move": 0.0}
    rows = [{**_row(GF, "to_e3", 0), **base, "settle_cmd_n": 2}, {**_row(GF, "to_e3", 1), **base, "settle_cmd_n": None},
            {**_row(RPP, "to_e3", 0), **base, "settle_cmd_n": None}]
    st = fa.reverse_stats(rows)
    assert st[GF]["settle_cmd_n"] is None and st[RPP]["settle_cmd_n"] is None


def test_reverse_stats_sums_settle_cmd_n():
    """지적 6: settle_cmd_n을 controller별로 더한다."""
    rows = [{**_row(GF, "to_e3", r), "settle_cmd_n": 2, "rev_n": 0, "cmd_n": 10, "w": 1.0, "w_rev": 0.0,
             "w_move": 1.0, "w_rev_move": 0.0} for r in range(3)]
    assert fa.reverse_stats(rows)[GF]["settle_cmd_n"] == 6
