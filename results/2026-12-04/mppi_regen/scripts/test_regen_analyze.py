"""regen_analyze.py 시험(판 고르기, 띠, 유효 조건 읽기, 판정 규칙)."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import regen_analyze as ra  # noqa: E402

LEGS = ("to_e3", "to_oout")


def make_cell(root, name, ctls, reps, slow=(), drop_leg=None):
    d = root / name
    (d / "legs").mkdir(parents=True)
    (d / "cell.txt").write_text(f"cell {name} domain 79 config x.yaml scenario oe3 controllers {' '.join(ctls)} "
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


def test_merge_drops_slow_runs_and_tops_up_in_cell_order(tmp_path):
    make_cell(tmp_path, "RG_oe3_A1", [ra.G, ra.GS], 5)
    make_cell(tmp_path, "RG_oe3_A2", [ra.G, ra.GS], 5, slow={(ra.G, 2)})
    make_cell(tmp_path, "RG_oe3_A_r1", [ra.G], 2)
    used, info = ra.merge(tmp_path, "oe3", "A")
    assert info["dropped"] == [("RG_oe3_A2", ra.G, 2)]
    assert info["added"] == {ra.G: [0], ra.GS: []}
    assert info["short"] == {ra.G: 0, ra.GS: 0}
    g = sorted({r["repeat"] for r, _ in used if r["controller"] == ra.G})
    assert g == [0, 1, 2, 3, 4, 10, 11, 13, 14, 100]
    assert {(r["repeat"], r["cell_repeat"], s) for r, s in used if r["controller"] == ra.G and r["repeat"] == 100} \
        == {(100, 0, "RG_oe3_A_r1")}
    # 보충 칸 판은 한 번에 두 방향 모두
    assert sum(1 for r, _ in used if r["controller"] == ra.G) == 20


def test_merge_reports_short_without_top_up(tmp_path):
    make_cell(tmp_path, "RG_oe3_B1", [ra.GR, ra.GSR], 5, slow={(ra.GSR, 1), (ra.GSR, 3)})
    make_cell(tmp_path, "RG_oe3_B2", [ra.GR, ra.GSR], 5)
    _, info = ra.merge(tmp_path, "oe3", "B")
    assert info["short"] == {ra.GR: 0, ra.GSR: 2}
    lines = ra.shortfall(tmp_path, "oe3", "B")
    assert "short FollowPathMPPI_G_settle_regen 2" in lines
    assert not any(x.startswith("incomplete") for x in lines)


def test_missing_leg_is_incomplete_and_not_used(tmp_path):
    make_cell(tmp_path, "RG_oe3_A1", [ra.G, ra.GS], 5, drop_leg=(ra.G, 3, "to_oout"))
    make_cell(tmp_path, "RG_oe3_A2", [ra.G, ra.GS], 5)
    used, info = ra.merge(tmp_path, "oe3", "A")
    assert info["short"][ra.G] == 1
    assert ("RG_oe3_A1", ra.G) in ra.incomplete(tmp_path, "oe3", "A")
    assert "incomplete FollowPathMPPI_G RG_oe3_A1" in ra.shortfall(tmp_path, "oe3", "A")
    assert not any(r["controller"] == ra.G and r["repeat"] == 3 for r, _ in used)


@pytest.mark.parametrize("goal_m, band", [(0.051, True), (0.19, True), (0.249, True), (0.05, False),
                                          (0.25, False), (0.6, False), (None, True)])
def test_band(goal_m, band):
    assert ra.band_of({"goal_m": goal_m}) is band
    assert ra.band_of(None) is False


def test_params_and_settle_lines():
    text = ("FollowPathMPPI_G_regen Boolean value is: True\nFollowPathMPPI_G_settle_regen unknown\n"
            "FollowPathMPPI_G Boolean value is: False\n")
    assert ra.parse_params(text) == {ra.GR: True, ra.G: False}
    on = "[warn] delay_comp_settle FollowPathMPPI_G_settle_regen: handoffs=4 settles=2 timeouts=0\n"
    assert ra.settle_ok(on, ra.GSR) is True
    assert ra.settle_ok("", ra.GSR) is None
    assert ra.settle_ok(on, ra.GR) is True
    assert ra.settle_ok("[warn] delay_comp_settle FollowPathMPPI_G_regen: handoffs=4 settles=2\n", ra.GR) is False


def cell_dir(tmp_path, ctls, params, valid=True):
    d = make_cell(tmp_path, "RG_oe3_B1", ctls, 1)
    (d / "oe3").mkdir()
    (d / "oe3" / "launch_1.out").write_text(
        "delay_comp_settle FollowPathMPPI_G_settle_regen: handoffs=3 settles=1\n", encoding="utf-8")
    (d / "params.txt").write_text(params, encoding="utf-8")
    for c in ctls:
        (d / f"valid_{c}.json").write_text(json.dumps({"valid": {"ok": valid}}), encoding="utf-8")
    return d


def test_cell_valid_needs_regen_true_in_b(tmp_path):
    good = "FollowPathMPPI_G_regen Boolean value is: True\nFollowPathMPPI_G_settle_regen Boolean value is: True\n"
    d = cell_dir(tmp_path, [ra.GR, ra.GSR], good)
    assert ra.ok_all(ra.cell_valid(d, "B")) is True
    (d / "params.txt").write_text("FollowPathMPPI_G_regen Boolean value is: False\n"
                                  "FollowPathMPPI_G_settle_regen unknown\n", encoding="utf-8")
    v = ra.cell_valid(d, "B")
    assert v[f"{ra.GR}:regen"] is False and v[f"{ra.GSR}:regen"] is None
    assert ra.ok_all(v) is None


def stat(legs=20, ok=20, complete=True, out_band=0, over=(10.0, 12.0, 11.0)):
    return {"legs": legs, "ok": ok, "complete": complete, "out_band": out_band, "over_list": list(over)}


def seen(band=0, fail=0, contact=0, unknown=0):
    return {"legs": 20, "band": band, "fail": fail, "contact": contact, "unknown": unknown}


def base(**kw):
    st = {s: {c: stat() for c in ra.ORDER} for s in ra.SCENES}
    sn = {s: {c: seen() for c in ra.ORDER} for s in ra.SCENES}
    info = {s: {g: {"short": {c: 0 for c in ra.GROUP[g]}} for g in ra.GROUP} for s in ra.SCENES}
    valid = {"RG_oe3_A1": {"items": {ra.G: True, ra.GS: True}}, "RG_oe3_B1": {"items": {ra.GR: True, ra.GSR: True}}}
    return st, sn, valid, info


def test_judge_pass():
    st, sn, valid, info = base()
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["verdict"] == "통과", j


def test_band_stall_in_dropped_run_fails_item1():
    st, sn, valid, info = base()
    sn["e3_box"][ra.GR] = seen(band=1)
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["verdict"] == "미달" and j["failed"] == ["1_band"]
    # 다른 쌍은 영향 없음
    assert ra.judge_pair(ra.GSR, ra.GS, st, sn, valid, info)["verdict"] == "통과"


def test_out_band_more_than_base_fails():
    st, sn, valid, info = base()
    st["oe3"][ra.GSR] = stat(out_band=1)
    j = ra.judge_pair(ra.GSR, ra.GS, st, sn, valid, info)
    assert j["failed"] == ["2_out_band"]
    st["oe3"][ra.GS] = stat(out_band=1)
    assert ra.judge_pair(ra.GSR, ra.GS, st, sn, valid, info)["verdict"] == "통과"


def test_overshoot_worse_by_more_than_2se_fails_per_scene():
    st, sn, valid, info = base()
    st["oe3"][ra.GR] = stat(over=(20.0, 21.0, 22.0))
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["failed"] == ["5_overshoot"]
    assert j["over"]["e3_box"][4] is True


def test_unknowns_give_no_verdict_but_seen_failure_wins():
    st, sn, valid, info = base()
    st["oe3"][ra.G] = stat(complete=False, legs=18, ok=18)
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["verdict"] == "판정 못 함"
    sn["oe3"][ra.GR] = seen(contact=1)
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "미달"


def test_invalid_cell_gives_no_verdict():
    st, sn, valid, info = base()
    valid["RG_oe3_B1"]["items"][f"{ra.GR}:regen"] = None
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["verdict"] == "판정 못 함"
    assert any("RG_oe3_B1" in w for w in j["why"])


def test_too_few_handoffs_gives_no_verdict():
    st, sn, valid, info = base()
    st["e3_box"][ra.G] = stat(over=(10.0,))
    assert ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)["verdict"] == "판정 못 함"


def test_unknown_rtf_run_is_dropped(tmp_path):
    d = make_cell(tmp_path, "RG_oe3_A1", [ra.G, ra.GS], 5)
    f = d / "legs" / f"oe3_to_e3_{ra.G}_1.json"
    rec = json.loads(f.read_text(encoding="utf-8"))
    rec.pop("wall_s")
    f.write_text(json.dumps(rec), encoding="utf-8")
    make_cell(tmp_path, "RG_oe3_A2", [ra.G, ra.GS], 5)
    _, info = ra.merge(tmp_path, "oe3", "A")
    assert ("RG_oe3_A1", ra.G, 1) in info["dropped"]
    assert info["short"][ra.G] == 1


def test_band_uses_unrounded_distance():
    assert ra.band_of({"goal_m": 0.05, "goal_m_raw": 0.0501}) is True
    assert ra.band_of({"goal_m": 0.25, "goal_m_raw": 0.2499}) is True
    assert ra.band_of({"goal_m": 0.05, "goal_m_raw": 0.0499}) is False


def test_incomplete_raw_gives_no_verdict():
    st, sn, valid, info = base()
    info["oe3"]["B"]["incomplete"] = [("RG_oe3_B1", ra.GR)]
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["verdict"] == "판정 못 함"
    assert any("구간이 빠진" in w for w in j["why"])


def test_progress_fail_lines():
    text = ("[controller_server-9] [ERROR] [1796363577.715489702] [pode1.controller_server]: Failed to make progress\n"
            "[controller_server-9] [WARN] [1796363578.0] [pode1.controller_server]: other\n"
            "[controller_server-9] [ERROR] [1796363588.145394547] [pode1.controller_server]: Failed to make progress\n")
    assert ra.progress_fails(text) == [1796363577.715489702, 1796363588.145394547]


def test_out_band_with_incomplete_base_is_unknown():
    st, sn, valid, info = base()
    st["oe3"][ra.GR] = stat(out_band=1)
    st["oe3"][ra.G] = stat(complete=False, legs=18, ok=18)
    j = ra.judge_pair(ra.GR, ra.G, st, sn, valid, info)
    assert j["items"]["2_out_band"] is None
    assert j["verdict"] == "판정 못 함"


def test_tables_with_empty_scene():
    st, sn, valid, info = base()
    res = {"verdict": [ra.judge_pair(x, y, st, sn, valid, info) for x, y in ra.PAIRS],
           "stats": {"oe3": {}, "e3_box": {}}, "dir_times": {}, "cell_cpu": {}, "stalls": [], "a_repeats": [],
           "info": {s: {g: {"dropped": [], "added": {}, "short": {}} for g in ra.GROUP} for s in ra.SCENES},
           "valid": {}, "settle_lines": {}}
    assert "판정" in ra.tables(res)
