"""a4_analyze.py 판정 함수 시험(Codex 검토 12-03 03시 지적). python3 -m pytest -q test_a4_analyze.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import a4_analyze as A  # noqa: E402


def h(n, **ratio):
    r = {k: 0.0 for k in A.CLASSES}
    r.update(ratio)
    return {"n": n, "ratio": r}


def s(reint, dori=(1.0, 1.0)):
    m = sum(reint) / len(reint) if reint else None
    return {"reint": list(reint), "reint_mean": m, "dori": list(dori), "dori_mean": sum(dori) / len(dori)}


def test_ratio_gap_of_exactly_ten_points_passes():
    # 6/20 − 4/20 = 0.09999999999999998 in float
    H = {("D1", A.L1): h(20, slow=6 / 20), ("D1", A.P): h(20, slow=4 / 20)}
    S = {("D1", A.L1): s([1.0, 1.0]), ("D1", A.P): s([1.0, 1.0])}
    assert A.verdicts(H, S)["d"]["cls_ok"] is True


def test_a_does_not_crash_when_d1_has_no_reintervention_values():
    H = {(c, A.L1): h(20, overshoot=x) for c, x in (("D0", 0.1), ("D1", 0.2), ("D2", 0.4))}
    S = {("D0", A.L1): s([0.1, 0.2]), ("D1", A.L1): s([]), ("D2", A.L1): s([3.0, 3.2])}
    v = A.verdicts(H, S)["a"]
    assert v["re_full"] is False and v["grade"] == "약함"


def test_reproduce_with_few_sim_handoffs_is_not_judged_on_classes():
    real = h(26, overshoot=0.65, attach=0.15, slow=0.15, other=0.05)
    out = A.reproduce(h(0, **{k: None for k in A.CLASSES}), s([3.0, 3.4]), real)
    assert out["grade"].startswith("판정 못 함") and out["c"][2] is True


def test_p_final_needs_both_extra_scenes():
    passes = {A.P: {"pass": True, "P_c_moving": {"ok": True}}}
    # main()의 합치기 규칙을 그대로 부른다
    A.finalize_p(passes)
    assert passes[A.P]["final"].startswith("판정 못 함")
    passes = {A.P: {"pass": True, "P_c_moving": {"ok": True}, "P_e3box": {"ok": False}}}
    A.finalize_p(passes)
    assert passes[A.P]["final"] is False


def test_topup_repeat_missing_a_leg_is_not_used(tmp_path):
    def leg(cell, ctl, rep, leg, rtf):
        d = tmp_path / cell / "legs"
        d.mkdir(parents=True, exist_ok=True)
        (d / f"{ctl}_{rep}_{leg}.json").write_text(json.dumps(
            {"controller": ctl, "repeat": rep, "leg": leg, "t_start": 0.0, "t_end": 10.0 * rtf, "wall_s": 10.0}))
    for rep in range(2):
        for lg in ("to_e3", "to_oout"):
            leg("D1", A.L1, rep, lg, 0.5 if rep == 1 else 1.0)
    leg("D1_r1", A.L1, 0, "to_e3", 1.0)  # 반쪽 판
    leg("D1_r1", A.L1, 1, "to_e3", 1.0)
    leg("D1_r1", A.L1, 1, "to_oout", 1.0)
    used, info = A.merge_cell(tmp_path, "D1")
    assert info["added"][A.L1] == [1] and info["short"][A.L1] == 0
    assert sorted((r["repeat"], r["leg"]) for r, _ in used) == [(0, "to_e3"), (0, "to_oout"), (101, "to_e3"),
                                                                (101, "to_oout")]


def test_p_fails_when_one_extra_scene_fails_even_if_other_is_missing():
    passes = {A.P: {"pass": True, "P_c_moving": {"ok": False}}}
    A.finalize_p(passes)
    assert passes[A.P]["final"] is False
    passes = {A.P: {"P_e3box": {"ok": False}}}  # D1 칸 없음
    A.finalize_p(passes)
    assert passes[A.P]["final"] is False


def test_oe3_topup_needs_both_directions_even_if_main_lost_one(tmp_path):
    def leg(cell, rep, lg, rtf):
        d = tmp_path / cell / "legs"
        d.mkdir(parents=True, exist_ok=True)
        (d / f"{rep}_{lg}.json").write_text(json.dumps(
            {"scenario": "oe3", "controller": A.L1, "repeat": rep, "leg": lg, "t_start": 0.0, "t_end": 10.0 * rtf,
             "wall_s": 10.0}))
    leg("D1", 0, "to_e3", 1.0)
    leg("D1", 1, "to_e3", 0.5)  # 본 칸에 to_oout 기록이 하나도 없다
    leg("D1_r1", 0, "to_e3", 1.0)
    used, info = A.merge_cell(tmp_path, "D1")
    assert info["added"][A.L1] == [] and info["short"][A.L1] == 1
