import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import noshim_analyze as na  # noqa: E402

CTLS = [na.RPP, na.G, na.NS, na.L1NS]


def row(ctl, leg, rep, scen="oe3", **kw):
    r = {"scenario": scen, "controller": ctl, "leg": leg, "repeat": rep, "ok": True, "time_s": 10.0 + 0.1 * (rep % 3),
         "body_min_m": 0.05, "blocked": 0, "stall_far_s": 0.0, "rtf": 1.0, "missed_loops": 0,
         "big_turn_s": 2.0, "big_turn_n": 1, "overshoot_deg": [3.0], "overshoot_unknown": 0,
         "err_abs_mean": 0.1, "err_abs_p95": 0.2, "err_over_s": 0.0, "err_flips": 0, "compute_ms": [1.0, 2.0]}
    r.update(kw)
    return r


def rows(scen="oe3", times=None, **kw):
    """controller마다 10판 × 두 방향. times = {controller: 더할 초}."""
    out = []
    for c in CTLS:
        for rep in range(10):
            for leg in ("to_e3", "to_oout"):
                extra = (times or {}).get(c, 0.0)
                r = row(c, leg, rep, scen, **(kw.get(c) or {}))
                r["time_s"] += extra
                out.append(r)
    return out


def stats(scen="oe3", **kw):
    return na.ctl_stats(rows(scen, **kw), scen)


GOOD = {"NS_oe3": {na.G: True, na.NS: True, na.L1NS: True}, "NS_e3box": {na.G: True, na.NS: True, na.L1NS: True}}


def test_pass_needs_all_four_items():
    v = na.judge(stats(times={na.NS: -0.5}), stats("e3_box"), GOOD)
    assert v["grade"] == "통과" and v["items"] == {"1": True, "2": True, "3": True, "4": True}


def test_equal_time_passes_and_slower_fails_item_4():
    assert na.judge(stats(), stats("e3_box"), GOOD)["grade"] == "통과"  # 같으면 이하
    v = na.judge(stats(times={na.NS: 0.01}), stats("e3_box"), GOOD)
    assert v["grade"] == "미달" and v["failed"] == ["4"]


def bad(scen, **ctl_kw):
    r = rows(scen)
    for x in r:
        if x["controller"] == na.NS and x["repeat"] == 3 and x["leg"] == "to_oout":
            x.update(ctl_kw)
    return na.ctl_stats(r, scen)


def test_a_failure_stall_or_contact_in_either_cell_fails():
    for kw, item in (({"ok": False}, "1"), ({"blocked": 1}, "2"), ({"stall_far_s": 10.5}, "2"),
                     ({"body_min_m": 0.005}, "3")):
        v = na.judge(stats(), bad("e3_box", **kw), GOOD)
        assert v["grade"] == "미달" and item in v["failed"], kw
        v = na.judge(bad("oe3", **kw), stats("e3_box"), GOOD)
        assert v["grade"] == "미달" and item in v["failed"], kw
    # 10.0 s 멈춤은 넘지 않는다
    assert na.judge(bad("oe3", stall_far_s=10.0), stats("e3_box"), GOOD)["grade"] == "통과"


def test_seen_failure_is_failure_even_with_unknown_values():
    r = rows()
    for x in r:
        if x["controller"] == na.NS and x["repeat"] == 0:
            x["body_min_m"] = None
        if x["controller"] == na.NS and x["repeat"] == 1:
            x["blocked"] = 1
    assert na.judge(na.ctl_stats(r, "oe3"), stats("e3_box"), GOOD)["grade"] == "미달"


def test_unknowns_missing_cells_and_invalid_cells_are_not_judged():
    r = rows()
    for x in r:
        if x["controller"] == na.NS and x["repeat"] == 0:
            x["body_min_m"] = None
    assert na.judge(na.ctl_stats(r, "oe3"), stats("e3_box"), GOOD)["grade"].startswith("판정 못 함")
    assert na.judge(stats(), None, GOOD)["grade"].startswith("판정 못 함")
    assert na.judge(stats(), None, GOOD)["items"]["1"] is None
    # 본 실패 없이 구간만 모자라면 판정 못 함(1번 · 4번은 모름)
    short = [x for x in rows() if not (x["controller"] == na.NS and x["repeat"] == 9)]
    v = na.judge(na.ctl_stats(short, "oe3"), stats("e3_box"), GOOD)
    assert v["grade"].startswith("판정 못 함") and v["items"]["1"] is None and v["items"]["4"] is None
    # 모자라도 본 실패가 있으면 미달
    next(x for x in short if x["controller"] == na.NS)["ok"] = False
    assert na.judge(na.ctl_stats(short, "oe3"), stats("e3_box"), GOOD)["grade"] == "미달"
    # 어느 칸에서든 다른 controller(RPP 포함)가 빠지거나 모자라면 판정 못 함
    for c in (na.RPP, na.G, na.L1NS):
        box = [x for x in rows("e3_box") if x["controller"] != c]
        assert na.judge(stats(), na.ctl_stats(box, "e3_box"), GOOD)["grade"].startswith("판정 못 함"), c
        part = [x for x in rows() if not (x["controller"] == c and x["repeat"] == 0 and x["leg"] == "to_e3")]
        assert na.judge(na.ctl_stats(part, "oe3"), stats("e3_box"), GOOD)["grade"].startswith("판정 못 함"), c
    # G가 모자라면 4번을 견줄 수 없다
    g_short = [x for x in rows() if not (x["controller"] == na.G and x["repeat"] == 9)]
    assert na.judge(na.ctl_stats(g_short, "oe3"), stats("e3_box"), GOOD)["grade"].startswith("판정 못 함")
    for c in (na.G, na.NS, na.L1NS):
        for val in (False, None):
            v = {**GOOD, "NS_oe3": {**GOOD["NS_oe3"], c: val}}
            assert na.judge(stats(), stats("e3_box"), v)["grade"].startswith("판정 못 함"), (c, val)


def test_l1_word_reproduces_on_failure_stall_or_slowness():
    assert na.l1_word(stats(), stats("e3_box")) == "재현 안 됨"
    assert na.l1_word(stats(times={na.L1NS: 5.0}), stats("e3_box")) == "옛 실패 재현"
    r = rows("e3_box")
    for x in r:
        if x["controller"] == na.L1NS and x["repeat"] == 2:
            x["stall_far_s"] = 30.0
    assert na.l1_word(stats(), na.ctl_stats(r, "e3_box")) == "옛 실패 재현"


def test_stats_split_directions_and_count_missed_on_fast_legs_only():
    r = rows()
    for x in r:
        if x["controller"] == na.NS:
            x["err_flips"] = 2 if x["leg"] == "to_e3" else 0
            if x["repeat"] == 0:
                x["rtf"], x["missed_loops"] = 0.5, 99
            elif x["repeat"] == 1:
                x["missed_loops"] = 1
    s = na.ctl_stats(r, "oe3")[na.NS]
    assert s["dir"]["to_e3"]["flips"] == 2 and s["dir"]["to_oout"]["flips"] == 0
    assert s["dir"]["to_e3"]["flips_sum"] == 20
    assert (s["missed"], s["missed_legs"]) == (2, 18)
    assert s["over_n"] == 20 and s["comp_max"] == 2.0


def test_l1_summary_needs_calls_and_no_prediction():
    line = "[WARN] [1.0] [pode1.controller_server]: delay_comp FollowPathMPPI_L1_noshim: calls={} predicted={} unknown_cmd=0"
    assert na.l1_summary_ok(line.format(100, 0)) is True
    assert na.l1_summary_ok(line.format(100, 5)) is False
    assert na.l1_summary_ok(line.format(0, 0)) is False
    assert na.l1_summary_ok("delay_comp FollowPathMPPI_G_noshim: calls=10 predicted=10") is None


def test_cell_rows_merge_slow_repeats_and_use_each_cells_logs(tmp_path, monkeypatch):
    def leg(ctl, rep, leg_name, rtf=1.0):
        return {"scenario": "oe3", "controller": ctl, "repeat": rep, "leg": leg_name, "t_start": 0.0,
                "t_end": 10.0, "wall_s": 10.0 / rtf, "goal": {"x": 0.64, "y": 0.24, "yaw_deg": 0.0},
                "truth": [[0.0, 0.18, 0.62, 0.0]], "compute": []}
    for cell, reps, slow in (("NS_oe3", range(2), {1}), ("NS_oe3_r1", range(1), set())):
        (tmp_path / cell / "legs").mkdir(parents=True)
        (tmp_path / cell / "oe3").mkdir()
        (tmp_path / cell / "oe3" / "launch_1.out").write_text(cell, encoding="utf-8")
        (tmp_path / cell / "cell.txt").write_text(f"cell {cell} domain 74 config x scenario oe3 controllers {na.NS} repeats 2\n",
                                                  encoding="utf-8")
        for rep in reps:
            for name in ("to_e3", "to_oout"):
                rec = leg(na.NS, rep, name, 0.5 if rep in slow else 1.0)
                (tmp_path / cell / "legs" / f"{name}_{rep}.json").write_text(json.dumps(rec), encoding="utf-8")
    seen = []
    monkeypatch.setattr(na.tr, "cell_missed", lambda d: seen.append(Path(d).parent.name) or [])
    monkeypatch.setattr(na.mt, "leg_metrics", lambda rec, *a, **k: {"controller": rec["controller"],
                                                                     "repeat": rec["repeat"], "leg": rec["leg"]})
    scen, out, info = na.cell_rows(tmp_path, "NS_oe3")
    assert scen == "oe3" and info["dropped"] == [(na.NS, 1)]
    assert sorted((r["repeat"], r["source"]) for r in out) == [(0, "NS_oe3"), (0, "NS_oe3"), (100, "NS_oe3_r1"),
                                                                (100, "NS_oe3_r1")]
    assert sorted(seen) == ["NS_oe3", "NS_oe3_r1"]


def test_cell_valid_checks_all_three_and_the_supplement_cell(tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    line = "delay_comp FollowPathMPPI_L1_noshim: calls={} predicted={}"
    for cell, ctls, calls in (("NS_oe3", f"{na.RPP} {na.G} {na.NS} {na.L1NS}", 50), ("NS_oe3_r1", f"{na.NS} {na.L1NS}", 0)):
        (tmp_path / cell / "oe3").mkdir(parents=True)
        (tmp_path / cell / "cell.txt").write_text(f"cell {cell} domain 74 config x scenario oe3 controllers {ctls} repeats 1\n",
                                                  encoding="utf-8")
        (tmp_path / cell / "oe3" / "launch_1.out").write_text(line.format(calls, 0), encoding="utf-8")
    for name, ok in ((f"valid_{na.G}.json", True), (f"valid_{na.NS}.json", True), (f"valid_r1_{na.NS}.json", False)):
        (out / name).write_text(json.dumps({"valid": {"ok": ok}}), encoding="utf-8")
    v = na.cell_valid(tmp_path, out, "NS_oe3", "oe3")
    assert v == {"NS_oe3": {na.G: True, na.NS: True, na.L1NS: True},
                 "NS_oe3_r1": {na.NS: False, na.L1NS: False, "odom": None}}
    # 보충 칸에 L1_noshim만 있어도 odom 간격을 본다
    (out / f"valid_r1_{na.NS}.json").write_text(json.dumps({"valid": {"ok": True}}), encoding="utf-8")
    (tmp_path / "NS_oe3_r1" / "oe3" / "launch_1.out").write_text(line.format(5, 0), encoding="utf-8")
    (out / "valid_r1_odom.json").write_text(json.dumps({"valid": {"odom_interval": False}}), encoding="utf-8")
    v = na.cell_valid(tmp_path, out, "NS_oe3", "oe3")
    assert v["NS_oe3_r1"] == {na.NS: True, na.L1NS: True, "odom": False}
    assert na.judge(stats(), stats("e3_box"), {**GOOD, **v})["grade"].startswith("판정 못 함")
    (out / "valid_r1_odom.json").write_text(json.dumps({"valid": {"odom_interval": True}}), encoding="utf-8")
    assert na.judge(stats(), stats("e3_box"), {**GOOD, **na.cell_valid(tmp_path, out, "NS_oe3", "oe3")})["grade"] == "통과"
    assert na.judge(stats(), stats("e3_box"), {**GOOD, **v})["grade"].startswith("판정 못 함")
    (out / f"valid_{na.G}.json").unlink()
    assert na.cell_valid(tmp_path, out, "NS_oe3", "oe3")["NS_oe3"][na.G] is None
