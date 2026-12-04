"""regen2_analyze.py 시험(판 고르기, 띠, 유효 조건 읽기, (가) 판정, (나) Fisher 효과, (다) 결정성)."""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import regen2_analyze as ra  # noqa: E402

LEGS = ("to_e3", "to_oout")


def make_cell(root, name, ctls, reps, slow=(), drop_leg=None):
    d = root / name
    (d / "legs").mkdir(parents=True)
    (d / "cell.txt").write_text(f"cell {name} domain 81 config x.yaml scenario oe3 controllers {' '.join(ctls)} "
                                f"repeats {reps}\n", encoding="utf-8")
    t = 0.0
    for n in range(reps):
        for c in ctls:
            for leg in LEGS:
                if drop_leg == (c, n, leg):
                    continue
                wall = 10.0 / 0.8 if (c, n) in slow else 10.0
                rec = {"controller": c, "repeat": n, "leg": leg, "t_start": t, "t_end": t + 10.0, "wall_s": wall}
                (d / "legs" / f"oe3_{leg}_{c}_{n}.json").write_text(json.dumps(rec), encoding="utf-8")
                t += 11.0
    return d


A = [ra.RPP, ra.G, ra.GS]
B = [ra.RPP, ra.GR, ra.GSR]


# ---- 판 고르기 ----
def test_merge_drops_slow_runs_and_tops_up_in_cell_order(tmp_path):
    make_cell(tmp_path, "R2_oe3_A1", A, 10)
    make_cell(tmp_path, "R2_oe3_A2", A, 10, slow={(ra.G, 2), (ra.RPP, 4)})
    make_cell(tmp_path, "R2_oe3_A_r1", [ra.G], 2)
    used, info = ra.merge(tmp_path, "oe3", "A")
    assert info["dropped"] == [("R2_oe3_A2", ra.RPP, 4), ("R2_oe3_A2", ra.G, 2)]
    assert info["added"][ra.G] == [0] and info["added"][ra.GS] == []
    assert info["short"] == {ra.G: 0, ra.GS: 0}  # RPP는 보충 · 모자람 대상이 아니다
    g = sorted({r["repeat"] for r, _ in used if r["controller"] == ra.G})
    assert g == [*range(10), 10, 11, 13, 14, 15, 16, 17, 18, 19, 100]
    assert sum(1 for r, _ in used if r["controller"] == ra.G) == 40
    # RPP는 버린 판을 빼고 그대로 쓴다(숫자로만)
    assert sum(1 for r, _ in used if r["controller"] == ra.RPP) == 38


def test_short_lists_only_judged_controllers(tmp_path):
    make_cell(tmp_path, "R2_oe3_B1", B, 10, slow={(ra.GSR, 1), (ra.GSR, 3), (ra.RPP, 0)})
    make_cell(tmp_path, "R2_oe3_B2", B, 10)
    _, info = ra.merge(tmp_path, "oe3", "B")
    assert info["short"] == {ra.GR: 0, ra.GSR: 2}
    lines = ra.shortfall(tmp_path, "oe3", "B")
    assert "short FollowPathMPPI_G_settle_regen 2" in lines
    assert not any(x.startswith("short FollowPathGoal") for x in lines)
    assert not any(x.startswith("incomplete") for x in lines)


def test_missing_leg_is_incomplete_even_for_rpp(tmp_path):
    make_cell(tmp_path, "R2_oe3_A1", A, 10, drop_leg=(ra.RPP, 3, "to_oout"))
    make_cell(tmp_path, "R2_oe3_A2", A, 10)
    assert ("R2_oe3_A1", ra.RPP) in ra.incomplete(tmp_path, "oe3", "A")
    assert "incomplete FollowPathGoal R2_oe3_A1" in ra.shortfall(tmp_path, "oe3", "A")


def test_unknown_rtf_run_is_dropped(tmp_path):
    d = make_cell(tmp_path, "R2_oe3_A1", A, 10)
    f = d / "legs" / f"oe3_to_e3_{ra.G}_1.json"
    rec = json.loads(f.read_text(encoding="utf-8"))
    rec.pop("wall_s")
    f.write_text(json.dumps(rec), encoding="utf-8")
    make_cell(tmp_path, "R2_oe3_A2", A, 10)
    _, info = ra.merge(tmp_path, "oe3", "A")
    assert ("R2_oe3_A1", ra.G, 1) in info["dropped"]
    assert info["short"][ra.G] == 1


def test_row_name_splits_rpp_by_group():
    assert ra.row_name(ra.RPP, "R2_oe3_A1") == ra.RPP_A
    assert ra.row_name(ra.RPP, "R2_e3box_B_r1") == ra.RPP_B
    assert ra.row_name(ra.G, "R2_oe3_A2") == ra.G


# ---- 띠 ----
@pytest.mark.parametrize("goal_m, band, strict", [(0.051, True, True), (0.19, True, True), (0.249, True, True),
                                                  (0.05, False, False), (0.25, False, False), (0.6, False, False),
                                                  (None, True, False)])
def test_band(goal_m, band, strict):
    assert ra.band_of({"goal_m": goal_m}) is band
    assert ra.band_strict({"goal_m": goal_m}) is strict
    assert ra.band_of(None) is False and ra.band_strict(None) is False


def test_band_uses_unrounded_distance():
    assert ra.band_of({"goal_m": 0.05, "goal_m_raw": 0.0501}) is True
    assert ra.band_strict({"goal_m": 0.25, "goal_m_raw": 0.2499}) is True
    assert ra.band_of({"goal_m": 0.05, "goal_m_raw": 0.0499}) is False


# ---- 유효 조건 ----
def test_params_and_settle_lines():
    text = ("FollowPathMPPI_G_regen Boolean value is: True\nFollowPathMPPI_G_settle_regen unknown\n"
            "FollowPathMPPI_G Boolean value is: False\n")
    assert ra.parse_params(text) == {ra.GR: True, ra.G: False}
    on = "[warn] delay_comp_settle FollowPathMPPI_G_settle_regen: handoffs=4 settles=2 timeouts=0\n"
    assert ra.settle_ok(on, ra.GSR) is True
    assert ra.settle_ok("", ra.GSR) is None
    assert ra.settle_ok(on, ra.GR) is True
    assert ra.settle_ok("[warn] delay_comp_settle FollowPathMPPI_G_regen: handoffs=4 settles=2\n", ra.GR) is False


def test_cell_valid_ignores_rpp_and_needs_regen_true_in_b(tmp_path):
    d = make_cell(tmp_path, "R2_oe3_B1", B, 1)
    (d / "oe3").mkdir()
    (d / "oe3" / "launch_1.out").write_text(
        "delay_comp_settle FollowPathMPPI_G_settle_regen: handoffs=3 settles=1\n", encoding="utf-8")
    (d / "params.txt").write_text("FollowPathMPPI_G_regen Boolean value is: True\n"
                                  "FollowPathMPPI_G_settle_regen Boolean value is: True\n", encoding="utf-8")
    for c in (ra.GR, ra.GSR):
        (d / f"valid_{c}.json").write_text(json.dumps({"valid": {"ok": True}}), encoding="utf-8")
    v = ra.cell_valid(d, "B")
    assert ra.ok_all(v) is True
    assert not any(k.startswith(ra.RPP) for k in v)
    (d / "params.txt").write_text("FollowPathMPPI_G_regen Boolean value is: False\n", encoding="utf-8")
    v = ra.cell_valid(d, "B")
    assert v[f"{ra.GR}:regen"] is False and v[f"{ra.GSR}:regen"] is None


# ---- (가) 판정 ----
def stat(legs=40, ok=40, complete=True, out_band=0, band=0, band_strict=0, over=(10.0, 12.0, 11.0)):
    return {"legs": legs, "ok": ok, "complete": complete, "out_band": out_band, "band": band,
            "band_strict": band_strict, "over_list": list(over)}


def seen(band=0, fail=0, contact=0, unknown=0):
    return {"legs": 40, "band": band, "fail": fail, "contact": contact, "unknown": unknown}


def base():
    st = {s: {c: stat() for c in ra.ORDER} for s in ra.SCENES}
    sn = {s: {c: seen() for c in ra.ORDER} for s in ra.SCENES}
    info = {s: {g: {"short": {c: 0 for c in ra.JUDGED[g]}} for g in ra.GROUP} for s in ra.SCENES}
    valid = {"R2_oe3_A1": {"items": {ra.G: True, ra.GS: True}}, "R2_oe3_B1": {"items": {ra.GR: True, ra.GSR: True}}}
    return st, sn, valid, info


def test_judge_pass():
    st, sn, valid, info = base()
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "통과"


def test_rpp_incomplete_does_not_block_verdict():
    st, sn, valid, info = base()
    st["oe3"][ra.RPP_A] = stat(complete=False, legs=30, ok=30)
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "통과"


def test_band_stall_in_dropped_run_fails_item1():
    st, sn, valid, info = base()
    sn["e3_box"][ra.GR] = seen(band=1)
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["verdict"] == "미달" and j["failed"] == ["1_band"]
    assert ra.judge_pair(ra.GSR, ra.GS, st, sn, valid, info)["verdict"] == "통과"


def test_out_band_more_than_base_fails():
    st, sn, valid, info = base()
    st["oe3"][ra.GSR] = stat(out_band=1)
    assert ra.judge_pair(ra.GSR, ra.GS, st, sn, valid, info)["failed"] == ["2_out_band"]
    st["oe3"][ra.GS] = stat(out_band=1)
    assert ra.judge_pair(ra.GSR, ra.GS, st, sn, valid, info)["verdict"] == "통과"


def test_success_needs_all_40_per_scene():
    st, sn, valid, info = base()
    st["oe3"][ra.GR] = stat(ok=39)
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["failed"] == ["3_success"]


def test_overshoot_worse_by_more_than_2se_fails_per_scene():
    st, sn, valid, info = base()
    st["oe3"][ra.GR] = stat(over=(20.0, 21.0, 22.0))
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["failed"] == ["5_overshoot"]
    assert j["over"]["e3_box"][4] is True


def test_unknowns_give_no_verdict_but_seen_failure_wins():
    st, sn, valid, info = base()
    st["oe3"][ra.G] = stat(complete=False, legs=38, ok=38)
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "판정 못 함"
    sn["oe3"][ra.GR] = seen(contact=1)
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "미달"


def test_invalid_cell_or_incomplete_raw_gives_no_verdict():
    st, sn, valid, info = base()
    valid["R2_oe3_B1"]["items"][f"{ra.GR}:regen"] = None
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["verdict"] == "판정 못 함" and any("R2_oe3_B1" in w for w in j["why"])
    st, sn, valid, info = base()
    info["oe3"]["B"]["incomplete"] = [("R2_oe3_B1", ra.GR)]
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "판정 못 함"


def test_too_few_handoffs_gives_no_verdict():
    st, sn, valid, info = base()
    st["e3_box"][ra.G] = stat(over=(10.0,))
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "판정 못 함"


# ---- (나) Fisher 효과 ----
def test_fisher_one_sided_known_values():
    # 차 맛보기 표 [[3, 1], [1, 3]]: 한쪽 p = 17/70
    assert ra.fisher_greater(3, 4, 1, 4) == pytest.approx(17 / 70)
    assert ra.fisher_greater(0, 80, 0, 80) == pytest.approx(1.0)
    assert ra.fisher_greater(0, 80, 3, 80) == pytest.approx(1.0)
    # X 0일 때 Y k: p = C(80, k) / C(160, k)
    for k in (4, 5):
        assert ra.fisher_greater(k, 80, 0, 80) == pytest.approx(math.comb(80, k) / math.comb(160, k))
    assert ra.fisher_greater(4, 80, 0, 80) > 0.05 > ra.fisher_greater(5, 80, 0, 80)


def test_fisher_matches_brute_force_sum():
    yk, yn, xk, xn = 6, 80, 2, 80
    n, k = yn + xn, yk + xk
    want = sum(math.comb(k, i) * math.comb(n - k, yn - i) for i in range(yk, min(k, yn) + 1)) / math.comb(n, yn)
    assert ra.fisher_greater(yk, yn, xk, xn) == pytest.approx(want)


def test_effect_verdicts():
    st, _, _, _ = base()
    assert ra.effect(ra.GR, ra.G, st)["verdict"] == "비교 쪽 멈춤 재현 안 됨 → 효과 판정 못 함"
    st["oe3"][ra.G] = stat(band=3, band_strict=3)
    st["e3_box"][ra.G] = stat(band=2, band_strict=2)
    e = ra.effect(ra.GR, ra.G, st)
    assert (e["y_band"], e["y_n"], e["x_band"], e["x_n"]) == (5, 80, 0, 80)
    assert e["verdict"] == "효과 있음" and e["p"] < 0.05
    st["e3_box"][ra.G] = stat(band=1, band_strict=1)
    assert ra.effect(ra.GR, ra.G, st)["verdict"] == "효과 보이지 못함"


def test_effect_counts_unknown_place_against_the_claim():
    st, _, _, _ = base()
    # Y의 자리 모르는 멈춤은 띠 안으로 세지 않고(band_strict), X의 것은 띠 안으로 센다(band)
    st["oe3"][ra.G] = stat(band=6, band_strict=5)
    st["oe3"][ra.GR] = stat(band=1, band_strict=0)
    e = ra.effect(ra.GR, ra.G, st)
    assert (e["y_band"], e["x_band"]) == (5, 1)


def test_effect_needs_complete_legs():
    st, _, _, _ = base()
    st["oe3"][ra.G] = stat(band=5, band_strict=5, complete=False, legs=38, ok=38)
    assert ra.effect(ra.GR, ra.G, st)["verdict"] == "판정 못 함 (구간 모자람)"


# ---- (다) 결정성 ----
def row(cell, ctl, rep, leg, t, stalled=False, status="SUCCEEDED", wall=None, goal_m=0.1, ok=None):
    return {"source": cell, "controller": ctl, "cell_repeat": rep, "leg": leg, "t_start": t, "status": status,
            "ok": (status == "SUCCEEDED") if ok is None else ok,
            "wall_t0": wall if wall is not None else 1000.0 + t, "blocked": 1 if stalled else 0, "stall_far_s": 0.0,
            "place": {"goal_m": goal_m} if stalled else None, "band": stalled, "used": True}


def test_determinism_repeat_once_and_priors():
    rows = [
        row("R2_oe3_A1", ra.G, 0, "to_e3", 0.0),
        # Nav2는 SUCCEEDED지만 끝 거리 > 0.10 m라 기준 3절로는 실패(leg_metrics ok False)
        row("R2_oe3_A1", ra.G, 0, "to_oout", 10.0, status="SUCCEEDED", ok=False),
        row("R2_oe3_A1", ra.G, 5, "to_e3", 20.0, stalled=True),
        row("R2_oe3_A1", ra.GS, 7, "to_oout", 30.0, stalled=True),
        row("R2_oe3_A2", ra.G, 0, "to_e3", 0.0),
        row("R2_oe3_A2", ra.G, 5, "to_e3", 20.0, stalled=True),
        row("R2_oe3_A2", ra.GS, 7, "to_oout", 30.0),
        # B 칸과 RPP는 보지 않는다
        row("R2_oe3_B1", ra.GR, 5, "to_e3", 20.0, stalled=True),
        row("R2_oe3_A1", ra.RPP_A, 1, "to_e3", 5.0, stalled=True),
    ]
    fails = {"R2_oe3_A1": [1005.0, 1015.0], "R2_oe3_A2": []}
    d = ra.determinism({"oe3": rows}, fails)
    by = {(x["controller"], x["repeat"], x["leg"]): x for x in d["keys"]}
    assert set(by) == {("G", 5, "to_e3"), ("G_settle_v3", 7, "to_oout")}
    g = by[("G", 5, "to_e3")]
    assert g["kind"] == "되풀이" and g["scene"] == "oe3"
    a1 = next(c for c in g["cells"] if c["cell"] == "R2_oe3_A1")
    a2 = next(c for c in g["cells"] if c["cell"] == "R2_oe3_A2")
    assert (a1["stalled"], a1["prior_fail"], a1["prior_progress_fails"]) == (True, True, 2)
    assert (a2["stalled"], a2["prior_fail"], a2["prior_progress_fails"]) == (True, False, 0)
    assert g["same_prior"] is False
    s = by[("G_settle_v3", 7, "to_oout")]
    assert s["kind"] == "한 번"
    assert [c["stalled"] for c in sorted(s["cells"], key=lambda c: c["cell"])] == [True, False]
    assert d["count"] == {"되풀이": 1, "한 번": 1, "모름": 0}


def test_determinism_missing_leg_in_other_cell_is_unknown():
    # A2에 같은 (controller, 판, 방향) 구간 기록이 없으면 "한 번"이 아니라 "모름"
    rows = [row("R2_e3box_A1", ra.G, 2, "to_e3", 0.0, stalled=True),
            row("R2_e3box_A2", ra.G, 3, "to_e3", 0.0)]
    d = ra.determinism({"e3_box": rows}, {})
    k = d["keys"][0]
    assert k["kind"] == "모름" and len(k["cells"]) == 1
    assert k["cells"][0]["prior_progress_fails"] is None and k["same_prior"] is None
    assert d["count"] == {"되풀이": 0, "한 번": 0, "모름": 1}


def test_cell_fails_unknown_without_launch_log(tmp_path):
    (tmp_path / "R2_oe3_A1" / "oe3").mkdir(parents=True)
    (tmp_path / "R2_oe3_A1" / "oe3" / "launch_1.out").write_text(
        "[controller_server-9] [ERROR] [1796363577.5] [pode1.controller_server]: Failed to make progress\n",
        encoding="utf-8")
    (tmp_path / "R2_oe3_A2" / "oe3").mkdir(parents=True)  # launch 로그 없음
    fl = ra.cell_fails(tmp_path, {"oe3": ["R2_oe3_A1", "R2_oe3_A2"]})
    assert fl == {"R2_oe3_A1": [1796363577.5]}
    rows = [row("R2_oe3_A1", ra.G, 1, "to_e3", 0.0, stalled=True, wall=1796363578.0),
            row("R2_oe3_A2", ra.G, 1, "to_e3", 0.0, stalled=True)]
    k = ra.determinism({"oe3": rows}, fl)["keys"][0]
    pf = {c["cell"]: c["prior_progress_fails"] for c in k["cells"]}
    assert pf == {"R2_oe3_A1": 1, "R2_oe3_A2": None} and k["same_prior"] is None


def test_missing_main_cell_legs_is_incomplete_not_topup(tmp_path):
    make_cell(tmp_path, "R2_oe3_A1", A, 10)
    (tmp_path / "R2_oe3_A2").mkdir()  # 칸 폴더는 있으나 legs 없음
    lines = ra.shortfall(tmp_path, "oe3", "A")
    assert any(x.startswith("incomplete ") and x.endswith(" R2_oe3_A2") for x in lines)
    # 칸 폴더가 통째로 없어도 같다. 보충 칸이 없는 것은 정상
    make_cell(tmp_path, "R2_oe3_B1", B, 10)
    inc = ra.incomplete(tmp_path, "oe3", "B")
    assert [c for c, _ in inc] == ["R2_oe3_B2"]
    st, sn, valid, info = base()
    info["oe3"]["A"]["incomplete"] = ra.incomplete(tmp_path, "oe3", "A")
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "판정 못 함"


# ---- 표 ----
def test_tables_with_empty_scene():
    st, sn, valid, info = base()
    res = {"verdict": [ra.judge_pair(x, y, st, sn, valid, info) for x, y in ra.PAIRS],
           "effect": [ra.effect(x, y, st) for x, y in ra.PAIRS],
           "stats": {"oe3": {}, "e3_box": {}}, "dir_times": {}, "cell_cpu": {}, "stalls": [],
           "determinism": {"keys": [], "count": {"되풀이": 0, "한 번": 0, "모름": 0}},
           "info": {s: {g: {"dropped": [], "added": {}, "short": {}} for g in ra.GROUP} for s in ra.SCENES},
           "valid": {}, "settle_lines": {}}
    md = ra.tables(res)
    assert "(가)" in md and "(나)" in md and "(다)" in md
