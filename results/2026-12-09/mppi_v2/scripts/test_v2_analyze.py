import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import v2_analyze as va  # noqa: E402

RPP, BASE, A1 = va.RPP, va.BASE, va.A1
C1, C2, C3, A3 = BASE + "_A2_40", BASE + "_A2_30", BASE + "_A2p", BASE + "_A3"
DIRS = ("to_e3", "to_oout")


def _row(ctl, leg, rep, time_s=10.0, ok=True, turn=2.0, contact=False, blocked=0, stall=0.0):
    return {"controller": ctl, "leg": leg, "repeat": rep, "ok": ok, "time_s": time_s, "turn_s": turn,
            "body_min_m": 0.0 if contact else 0.05, "blocked": blocked, "stall_far_s": stall, "rtf": 1.0,
            "missed_loops": 0, "compute_ms": [5.0, 6.0], "reint_s": 0.5 if ctl != RPP else None}


def _rows(ctls, **per):
    """per = {controller: {열: 값}}. 방향마다 10판."""
    rows = []
    for c in (RPP, *ctls):
        for d in DIRS:
            for r in range(10):
                rows.append(_row(c, d, r, **per.get(c, {})))
    return rows


def _hand(over_deg):
    return [{"overshoot_size": str(v * 3.141592653589793 / 180)} for v in over_deg]


def _stats(ctls, per=None, rpp_over=(5.0,), over=None, scene="oe3", rows=None):
    rows = rows or _rows(ctls, **(per or {}))
    over = over or {}
    h = {RPP: _hand(rpp_over), **{c: _hand(over.get(c, (1.0,))) for c in ctls}}
    return va.ctl_stats(rows, scene, h)


SC = ("oe3", "e3_box")


def _two(ctls, per=None, **kw):
    return {"oe3": _stats(ctls, per, **kw), "e3_box": _stats(ctls, per, scene="e3_box", **kw)}


def _judge(stats, cand=C1, valid=None):
    return va.judge_cand(cand, stats, valid or {}, SC)


def test_pass_all_four():
    j = _judge(_two([C1]))
    assert j["grade"] == "통과", j


def test_each_item_fails():
    # 1 성공
    j = _judge(_two([C1], {C1: {"ok": False}}))
    assert j["grade"] == "미달" and j["failed_items"] == ["1"]
    # 2 10 s 멈춤
    j = _judge(_two([C1], {C1: {"stall": 11.0}}))
    assert j["failed_items"] == ["2"]
    # 3 접촉
    j = _judge(_two([C1], {C1: {"contact": True}}))
    assert j["failed_items"] == ["3"]
    # 4 지나침이 RPP보다 큼
    j = _judge(_two([C1], over={C1: (6.0,)}))
    assert j["grade"] == "미달" and j["failed_items"] == ["4"]
    # 4 회전 시간이 RPP보다 큼(RPP 2.0, 후보 2.1)
    j = _judge(_two([C1], {C1: {"turn": 2.1}}))
    assert j["grade"] == "미달" and j["failed_items"] == ["4"]
    assert j["scenes"]["oe3"]["detail"]["turn_ok"] is False


def test_item4_equal_passes():
    j = _judge(_two([C1], {C1: {"turn": 2.0}}, over={C1: (5.0,)}))
    assert j["grade"] == "통과", j


def test_no_handoffs_cand_unknown_rpp_zero():
    # 후보의 잰 넘김 0개 → 4번 모름(기준 3절), RPP 0개 → RPP 지나침 0
    rows = _rows([C1])
    st = va.ctl_stats(rows, "oe3", {RPP: [], C1: []}, {C1: 3})
    assert st[C1]["handoff_n"] == 0 and st[C1]["handoff_skip"] == 3 and st[RPP]["over_mean"] == 0.0
    j = _judge({"oe3": st, "e3_box": va.ctl_stats(rows, "e3_box", {RPP: [], C1: []})})
    assert j["grade"].startswith("판정 못 함") and j["scenes"]["oe3"]["items"]["4"] is None
    st2 = va.ctl_stats(rows, "oe3", {RPP: [], C1: _hand((0.0,))})
    j2 = _judge({"oe3": st2, "e3_box": va.ctl_stats(rows, "e3_box", {RPP: [], C1: _hand((0.0,))})})
    assert j2["grade"] == "통과"


def test_no_handoff_flag_makes_item4_unknown():
    st = va.ctl_stats(_rows([C1]), "oe3", None)
    j = _judge({"oe3": st, "e3_box": va.ctl_stats(_rows([C1]), "e3_box", None)})
    assert j["grade"].startswith("판정 못 함") and j["scenes"]["oe3"]["items"]["4"] is None


def test_classify_runs_for_rpp(tmp_path, monkeypatch):
    called = []

    def fake_run(cmd, **kw):
        called.append(cmd[cmd.index("--out") + 1])
        Path(cmd[cmd.index("--out") + 1]).write_text("overshoot_size\n0.1\n", encoding="utf-8")

        class P:
            returncode, stdout, stderr = 0, "", ""
        return P()

    monkeypatch.setattr(va.subprocess, "run", fake_run)
    used = [({"controller": c, "repeat": 0, "t_start": 0, "t_end": 1}, "cell") for c in (RPP, C1)]
    out = va.classify(tmp_path, "oe3", used, tmp_path)
    assert set(out) == {RPP, C1} and any(RPP in p for p in called)
    assert abs(va.overshoot_deg(out[RPP])[0] - 5.7296) < 1e-3


def test_short_legs_cannot_judge_but_real_failure_is_miss():
    rows = [r for r in _rows([C1]) if not (r["controller"] == C1 and r["repeat"] >= 5)]
    j = _judge(_two([C1], rows=rows))
    assert j["grade"].startswith("판정 못 함")
    # 같은 모자람에 접촉이 있으면 미달
    rows2 = [dict(r, body_min_m=0.0) if r["controller"] == C1 and r["repeat"] == 0 else r for r in rows]
    j = _judge(_two([C1], rows=rows2))
    assert j["grade"] == "미달" and j["failed_items"] == ["3"]


def test_invalid_cell_is_not_judged_but_failure_wins():
    valid = {"oe3": {"V2_oe3": {C1: {"dc": False, "settle": True}}}}
    assert _judge(_two([C1]), valid=valid)["grade"].startswith("판정 못 함")
    j = _judge(_two([C1], {C1: {"contact": True}}), valid=valid)
    assert j["grade"] == "미달"


def test_a3_valid_needs_arrive_line():
    valid = {"oe3": {"V3_oe3": {A3: {"dc": True, "settle": True, "arrive": None}}}}
    assert _judge(_two([A3]), A3, valid)["grade"].startswith("판정 못 함")
    valid = {"oe3": {"V3_oe3": {A3: {"dc": True, "settle": True, "arrive": True}}}}
    assert _judge(_two([A3]), A3, valid)["grade"] == "통과"


def test_parse_arrive_and_settle():
    t = f"x delay_comp_arrive {A3}: enters=3 arrive_cycles=42 rotate=1\nbar delay_comp_settle {BASE}: handoffs=4 settles=2"
    assert va.arrive_state(t, A3) is True
    assert va.parse_kv(f"delay_comp_arrive {A3}: arrive_cycles 0", "delay_comp_arrive", A3)["arrive_cycles"] == 0
    assert va.arrive_state(f"delay_comp_arrive {A3}: arrive_cycles 0", A3) is False
    assert va.arrive_state("nothing", A3) is None
    assert va.settle_state(t, BASE) is True
    assert va.settle_state(t, A1) is None  # 이름이 접두어여도 다른 줄이다


def _two_with(base_per, a1_per):
    rows = _rows([BASE, A1], **{BASE: base_per, A1: a1_per})
    return {sc: va.ctl_stats(rows, sc, None) for sc in SC}


def test_v1_adopt_and_not():
    st = _two_with({"turn": 3.0}, {"turn": 2.0})
    assert va.stage_v1(st, {}, SC)["adopt"] is True
    assert va.stage_v1(_two_with({"turn": 3.0}, {"turn": 3.0}), {}, SC)["adopt"] is False  # 같으면 미채택
    assert va.stage_v1(_two_with({"turn": 3.0}, {"turn": 2.0, "contact": True}), {}, SC)["adopt"] is False
    # 멈춤: 바탕과 같으면 채택(둘 다 멈춤이 있어도), 바탕보다 많으면 미채택
    both = _two_with({"turn": 3.0, "stall": 11.0}, {"turn": 2.0, "stall": 11.0})
    assert va.stage_v1(both, {}, SC)["adopt"] is True
    assert va.stage_v1(_two_with({"turn": 3.0}, {"turn": 2.0, "stall": 11.0}), {}, SC)["adopt"] is False
    # 성공 20/20은 절대 기준: 바탕도 같이 실패해도 미채택
    assert va.stage_v1(_two_with({"turn": 3.0, "ok": False}, {"turn": 2.0, "ok": False}), {}, SC)["adopt"] is False
    # 바탕에 접촉이 있어도 A1은 접촉 0이어야 함
    assert va.stage_v1(_two_with({"turn": 3.0, "contact": True}, {"turn": 2.0, "contact": True}), {}, SC)["adopt"] is False


def _v1_mixed(short_per, full_per, drop=(9,)):
    """oe3는 A1 판이 모자라고(drop), e3_box는 다 있음."""
    short_rows = [r for r in _rows([BASE, A1], **short_per) if not (r["controller"] == A1 and r["repeat"] in drop)]
    full = _rows([BASE, A1], **full_per)
    return {"oe3": va.ctl_stats(short_rows, "oe3", None), "e3_box": va.ctl_stats(full, "e3_box", None)}


def test_v1_definite_fail_beats_unknown():
    good = {BASE: {"turn": 3.0}, A1: {"turn": 2.0}}
    # 다 있는 장면에서 회전 시간이 바탕보다 작지 않으면, 다른 장면을 몰라도 미채택
    r = va.stage_v1(_v1_mixed(good, {BASE: {"turn": 3.0}, A1: {"turn": 3.5}}), {}, SC)
    assert r["adopt"] is False and r["text"].startswith("A1 미채택"), r
    # 모자란 장면이라도 본 접촉 · 실패 구간은 미채택
    r = va.stage_v1(_v1_mixed({BASE: {"turn": 3.0}, A1: {"turn": 2.0, "contact": True}}, good), {}, SC)
    assert r["adopt"] is False, r
    r = va.stage_v1(_v1_mixed({BASE: {"turn": 3.0}, A1: {"turn": 2.0, "ok": False}}, good), {}, SC)
    assert r["adopt"] is False, r
    # 다 있는 장면이 모두 좋고 한 장면이 모자라면 여전히 모름
    r = va.stage_v1(_v1_mixed(good, good), {}, SC)
    assert r["adopt"] is None and r["text"].startswith("모름"), r
    # 모자란 장면의 회전 시간이 나빠도 모자라면 확정하지 않음(모름)
    r = va.stage_v1(_v1_mixed({BASE: {"turn": 3.0}, A1: {"turn": 3.5}}, good), {}, SC)
    assert r["adopt"] is None, r


def test_v1_definite_fail_edges():
    good = {BASE: {"turn": 3.0}, A1: {"turn": 2.0}}
    full_good = va.ctl_stats(_rows([BASE, A1], **good), "e3_box", None)
    # 바탕이 다 있고 A1 멈춤이 이미 더 많으면, A1이 모자라도 미채택
    st = _v1_mixed({BASE: {"turn": 3.0}, A1: {"turn": 2.0, "stall": 11.0}}, good)
    assert va.stage_v1(st, {}, SC)["adopt"] is False
    # extra 판(정한 수보다 많음)에만 접촉이 있으면 어느 판으로 셀지 몰라 확정하지 않음
    rows = _rows([BASE, A1], **good) + [_row(A1, d, 10, turn=2.0, contact=True) for d in DIRS]
    st = {"oe3": va.ctl_stats(rows, "oe3", None), "e3_box": full_good}
    r = va.stage_v1(st, {}, SC)
    assert r["adopt"] is None, r
    # 바탕이 없는 장면이라도 본 A1 접촉은 미채택
    rows = [r for r in _rows([BASE, A1], **{BASE: {"turn": 3.0}, A1: {"turn": 2.0, "contact": True}})
            if r["controller"] != BASE]
    st = {"oe3": va.ctl_stats(rows, "oe3", None), "e3_box": full_good}
    r = va.stage_v1(st, {}, SC)
    assert r["adopt"] is False, r
    # 유효 조건이 못 채움 · 모름인 칸의 접촉은 확정에 쓰지 않음
    st = _v1_mixed({BASE: {"turn": 3.0}, A1: {"turn": 2.0, "contact": True}}, good)
    for x in (False, None):
        r = va.stage_v1(st, {"oe3": {"V1_oe3": {A1: {"dc": x}}}}, SC)
        assert r["adopt"] is None, (x, r)


def test_v1_without_a1_is_unknown():
    st = _two([BASE])
    r = va.stage_v1(st, {}, SC)
    assert r["adopt"] is None and r["text"].startswith("모름")


def test_v2_pick_fastest_among_passes():
    per = {C1: {"time_s": 9.0}, C2: {"time_s": 8.0}, C3: {"time_s": 7.0, "contact": True}}
    st = _two([C1, C2, C3], per)
    cands = va.judge_all(st, {}, SC)
    res = va.pick_v2(va.stage_v2(cands), cands, st)
    assert res["pick"] == C2 and res["passed"] == [C1, C2]


def test_v2_run_a3_when_no_123():
    st = _two([C1, C2], {C1: {"stall": 11.0}, C2: {"ok": False}})
    assert va.stage_v2(va.judge_all(st, {}, SC))["text"].startswith("A3를 돈다")


def test_v2_run_a3_when_only_item4_fails():
    # 809a94d7: A2 · A2' 가운데 통과가 없으면 A3를 돈다(④만 못 채워도)
    st = _two([C1, C2], {C1: {"turn": 2.5}, C2: {"stall": 11.0}})
    cands = va.judge_all(st, {}, SC)
    assert va.stage_v2(cands)["text"].startswith("A3를 돈다")


def test_v2_unsure_needs_fill_first():
    rows = [r for r in _rows([C1, C2], **{C2: {"time_s": 8.0}}) if not (r["controller"] == C1 and r["repeat"] == 9)]
    st = {"oe3": _stats([C1, C2], rows=rows), "e3_box": _stats([C1, C2], scene="e3_box")}
    cands = va.judge_all(st, {}, SC)
    assert cands[C1]["grade"].startswith("판정 못 함") and cands[C2]["grade"] == "통과"
    r = va.stage_v2(cands)
    assert r["text"].startswith("판정 못 함: 보충 칸 먼저") and va.pick_v2(r, cands, st).get("pick") is None
    r2 = va.pick_v2(va.stage_v2(cands, after_fill=True), cands, st)
    assert r2["pick"] == C2
    # 보충 뒤에도 모두 판정 못 함 · 미달이면 A3
    cands[C2]["grade"] = "미달"
    assert va.stage_v2(cands, after_fill=True)["text"].startswith("A3를 돈다")


def test_v2_tie_break():
    st = _two([C1, C2, C3], {C1: {"turn": 2.0}, C2: {"turn": 1.5}, C3: {"turn": 1.5}})
    cands = va.judge_all(st, {}, SC)
    assert va.pick_v2(va.stage_v2(cands), cands, st)["pick"] == C2  # 시간 같음 → 회전 작음 → A2_30이 A2p 앞


def test_v3_same_failure_twice(tmp_path):
    v2 = _two([C1, C2], {C1: {"stall": 11.0}, C2: {"stall": 11.0}})
    prev = {"verdict": {"cands": va.judge_all(v2, {}, SC)}}
    v3 = _two([A3], {A3: {"stall": 11.0}})
    v1b_bad = {"verdict": {"stage": {"pick": None, "cand": V1B}, "cands": {V1B: {"grade": "미달"}}}}
    res = va.stage_v3(va.judge_all(v3, {}, SC, demo=True), prev, v1b_bad)
    assert res.get("same_twice") and "같은 실패 두 번" in res["text"]
    # 이전 판 하나가 다른 항목이면 아님
    prev["verdict"]["cands"][C2]["failed_items"] = ["3"]
    assert not va.stage_v3(va.judge_all(v3, {}, SC, demo=True), prev, v1b_bad).get("same_twice")
    # A3 통과(시연 기준)
    assert va.stage_v3(va.judge_all(_two([A3]), {}, SC, demo=True), prev)["pick"] == A3
    # V3 후보가 접촉(시연 2번)으로만 못 채우면 같은 실패 아님
    v3c = _two([A3], {A3: {"contact": True}})
    prev["verdict"]["cands"][C2]["failed_items"] = ["2"]
    assert not va.stage_v3(va.judge_all(v3c, {}, SC, demo=True), prev, v1b_bad).get("same_twice")


def _one(c, scene, **kw):
    rows = [_row(RPP, "", r) for r in range(10)] + [_row(c, "", r, **kw) for r in range(10)]
    return _stats([c], scene=scene, rows=rows)


def test_v4_demo_criteria():
    sc = ("c_moving",)
    st = {"c_moving": _one(C1, "c_moving")}
    r = va.stage_v4(va.judge_all(st, {}, sc, demo=True), sc)
    assert r["text"].endswith("통과") and r["pick"] == C1, r
    # 성공 9/10이면 미달(시연 기준 1번)
    st2 = {"c_moving": _one(C1, "c_moving", ok=False)}
    r2 = va.stage_v4(va.judge_all(st2, {}, sc, demo=True), sc)
    assert "미달" in r2["text"] and r2["pick"] is None
    # RPP가 없으면 4번 모름 → 판정 못 함
    st3 = {"c_moving": _stats([C1], scene="c_moving", rows=[_row(C1, "", r) for r in range(10)])}
    assert "판정 못 함" in va.stage_v4(va.judge_all(st3, {}, sc, demo=True), sc)["text"]


def test_slow_rtf_leg_replaced_by_supplement_cell(tmp_path):
    def leg(ctl, rep, leg_, wall):
        return {"controller": ctl, "repeat": rep, "leg": leg_, "scenario": "oe3", "t_start": 0.0, "t_end": 10.0,
                "wall_s": wall}

    for cell, legs in (("C", [leg(C1, 0, d, 20.0) for d in DIRS] + [leg(C1, 1, d, 10.0) for d in DIRS]),
                       ("C_r1", [leg(C1, 0, d, 10.0) for d in DIRS])):
        (tmp_path / cell / "legs").mkdir(parents=True)
        for i, r in enumerate(legs):
            (tmp_path / cell / "legs" / f"{i}.json").write_text(json.dumps(r), encoding="utf-8")
    used, info = va.a4.merge_cell(tmp_path, "C")
    assert info["dropped"] == [(C1, 0)] and info["added"] == {C1: [0]}
    assert sorted((r["repeat"], s) for r, s in used if r["leg"] == "to_e3") == [(1, "C"), (100, "C_r1")]


def test_skip_counts_reads_controller_from_file_name(tmp_path):
    for name, n in (("summary_V2_oe3_FollowPathGoal.json", 2), ("summary_V2_oe3_r1_FollowPathMPPI_G_settle_A2_40.json", 1),
                    ("summary_V2_oe3_FollowPathMPPI_G_settle_A2_40.json", 3)):
        (tmp_path / name).write_text(json.dumps({"skipped": {"window_short": n, "no_path": 1, "outside_windows": 9}}))
    sk = va.skip_counts(tmp_path)
    assert sk[RPP] == 3 and sk[C1] == 6


def test_missing_candidate_is_unknown():
    st = _two([C1, C2], {C2: {"time_s": 8.0}})
    cands = va.judge_all(st, {}, SC, [C1, C2, C3])
    assert cands[C3]["grade"].startswith("판정 못 함")
    assert va.stage_v2(cands)["text"].startswith("판정 못 함")


def test_v3_without_a3_is_unknown():
    res = va.stage_v3(va.judge_all(_two([BASE]), {}, SC))
    assert res["text"].startswith("판정 못 함") and "pick" not in res


def test_v4_needs_one_same_candidate_in_every_scene():
    sc = ("c_moving", "e_corridor")
    ok = {"c_moving": _one(C1, "c_moving"), "e_corridor": _one(C1, "e_corridor")}
    assert va.stage_v4(va.judge_all(ok, {}, sc, demo=True), sc)["text"].endswith("통과")
    diff = {"c_moving": _one(C1, "c_moving"), "e_corridor": _one(C2, "e_corridor")}
    assert va.stage_v4(va.judge_all(diff, {}, sc, demo=True), sc)["text"].startswith("판정 못 함")


def test_rpp_invalid_odom_blocks_pass():
    st = _two([C1])
    valid = {"oe3": {"V2_oe3_r1": {RPP: {"odom": False}}}}
    assert _judge(st, valid=valid)["grade"].startswith("판정 못 함")


def _leg(ctl, leg, rep, wall=10.0):
    return {"controller": ctl, "leg": leg, "repeat": rep, "t_start": 0.0, "t_end": 10.0, "wall_s": wall,
            "scenario": "oe3"}


def test_fill_missing_whole_repeats(tmp_path, monkeypatch):
    for d in ("V2_oe3", "V2_oe3_r1"):
        (tmp_path / d / "legs").mkdir(parents=True)
    monkeypatch.setattr(va.sa, "cell_scene", lambda d: "oe3")
    monkeypatch.setattr(va.sa, "cell_ctls", lambda d: [RPP, C1])
    # C1은 8판만(8, 9번 판 통째로 없음)
    main = [(_leg(c, l, r), "V2_oe3") for c in (RPP, C1) for l in DIRS for r in range(10) if not (c == C1 and r >= 8)]
    top = [_leg(C1, l, 0, wall=20.0 if l == "to_e3" else 10.0) for l in DIRS]  # 0번: 한 방향 실시간 비 0.5 → 안 씀
    top += [_leg(C1, l, n) for n in (1, 2, 3) for l in DIRS]
    top += [_leg(C1, "to_e3", 4)]  # 짝 없음 → 안 씀
    for i, r in enumerate(top):
        (tmp_path / "V2_oe3_r1" / "legs" / f"{i}.json").write_text(json.dumps(r))
    info = {}
    used = va.fill_missing(tmp_path, "V2_oe3", list(main), info)
    got = sorted((r["repeat"], r["leg"]) for r, s in used if s == "V2_oe3_r1")
    assert got == [(201, "to_e3"), (201, "to_oout"), (202, "to_e3"), (202, "to_oout")]
    assert info["filled"] == {C1: [1, 2]} and info["orphans"] == {}
    from collections import Counter
    rows = [r for r, _ in used if r["controller"] == C1]
    assert va.tp.complete(rows, va.tp.SCENE_LEGS["oe3"], 10) and len(rows) == 20


def test_fill_missing_skips_orphan_controller(tmp_path, monkeypatch):
    for d in ("V2_oe3", "V2_oe3_r1"):
        (tmp_path / d / "legs").mkdir(parents=True)
    monkeypatch.setattr(va.sa, "cell_scene", lambda d: "oe3")
    monkeypatch.setattr(va.sa, "cell_ctls", lambda d: [C1])
    main = [(_leg(C1, l, r), "V2_oe3") for l in DIRS for r in range(10) if not (l == "to_e3" and r == 9)]
    for i, l in enumerate(DIRS):
        (tmp_path / "V2_oe3_r1" / "legs" / f"{i}.json").write_text(json.dumps(_leg(C1, l, 1)))
    info = {}
    used = va.fill_missing(tmp_path, "V2_oe3", list(main), info)
    assert len(used) == len(main) and info["orphans"] == {C1: ["V2_oe3:9"]}


def test_expect_v2_adds_missing_candidate():
    got = va.expect_v2([C1, C2])
    assert got[-1] == "(빠짐)_A2p" and len(got) == 3
    st = _two([C1, C2])
    cands = va.judge_all(st, {}, SC, got)
    assert cands["(빠짐)_A2p"]["grade"].startswith("판정 못 함") and va.stage_v2(cands)["text"].startswith("판정 못 함")


def test_scope_rpp_valid_only_used_sources():
    v = {"V2_oe3": {RPP: {"odom": True}, C1: {"dc": True}}, "V2_oe3_r1": {RPP: {"odom": False}, C1: {"dc": True}}}
    used = [({"controller": RPP}, "V2_oe3"), ({"controller": C1}, "V2_oe3_r1")]
    out = va.scope_rpp_valid(v, used)
    assert RPP in out["V2_oe3"] and RPP not in out["V2_oe3_r1"] and C1 in out["V2_oe3_r1"]
    st = _two([C1])
    assert _judge(st, valid={"oe3": out})["grade"] == "통과"


V1B = BASE + "_V1b"


def test_wobble_counts_flips_after_handoff():
    # 제자리 회전 뒤 넘김(0.2 s), 2 s 안에서 + (작은 w 건너뜀) - + → 2회, 2.5 s는 창 밖
    cmd = [[0.0, 0.0, 1.0], [0.1, 0.0, 1.0], [0.2, 0.1, 0.3], [0.3, 0.1, 0.01], [0.4, 0.1, -0.2],
           [0.5, 0.1, 0.2], [2.5, 0.1, -0.3]]
    assert va.wobble(cmd) == [2]
    # v 0 · w 0 뒤 출발은 넘김 아님
    assert va.wobble([[0.0, 0.0, 0.0], [0.1, 0.1, 0.5], [0.2, 0.1, -0.5]]) == []
    # 넘김 뒤 셀 명령이 없으면 0회, 3절과 같이 아주 작은 w도 회전 조각
    assert va.wobble([[0.0, 0.0, 0.005], [0.1, 0.1, 0.0]]) == [0]
    # 넘김 두 번
    cmd2 = [[0.0, 0.0, 1.0], [0.1, 0.1, 0.5], [0.2, 0.1, -0.5], [3.0, 0.0, -1.0], [3.1, 0.1, -0.4]]
    assert va.wobble(cmd2) == [1, 0]


def test_ctl_stats_wobble():
    rows = _rows([V1B])
    for r in rows:
        r["wobble"] = [1, 0] if r["controller"] == V1B else []
    st = va.ctl_stats(rows, "oe3", None)
    assert st[V1B]["wob_n"] == 40 and st[V1B]["wob_mean"] == 0.5 and st[V1B]["wob_any"] == 0.5
    assert st[RPP]["wob_n"] == 0 and st[RPP]["wob_mean"] is None
    assert va.ctl_stats(_rows([V1B]), "oe3", None)[V1B]["wob_n"] is None  # 기록이 없으면 모름


def test_demo_bounds():
    j = va.judge_cand(C1, _two([C1], {C1: {"turn": 2.9}}), {}, SC, demo=True)  # RPP 2.0 + 1.0 안
    assert j["grade"] == "통과", j
    j = va.judge_cand(C1, _two([C1], {C1: {"turn": 3.1}}), {}, SC, demo=True)
    assert j["grade"] == "미달" and j["failed_items"] == ["4"]
    j = va.judge_cand(C1, _two([C1], over={C1: (14.0,)}), {}, SC, demo=True)  # RPP 5°보다 커도 15° 안
    assert j["grade"] == "통과"
    j = va.judge_cand(C1, _two([C1], over={C1: (16.0,)}), {}, SC, demo=True)
    assert j["failed_items"] == ["5"]
    assert va.judge_cand(C1, _two([C1], {C1: {"contact": True}}), {}, SC, demo=True)["failed_items"] == ["2"]
    assert va.judge_cand(C1, _two([C1], {C1: {"stall": 11.0}}), {}, SC, demo=True)["failed_items"] == ["3"]
    assert va.judge_cand(C1, _two([C1], {C1: {"ok": False}}), {}, SC, demo=True)["failed_items"] == ["1"]
    # 잰 넘김 0개면 5번 모름, RPP가 없어도 5번은 판정
    j = va.judge_cand(C1, _two([C1], over={C1: ()}), {}, SC, demo=True)
    assert j["grade"].startswith("판정 못 함")
    # 4절(기존)로는 같은 회전 2.9가 미달
    assert va.judge_cand(C1, _two([C1], {C1: {"turn": 2.9}}), {}, SC)["grade"] == "미달"


def test_stage_v1b_and_ask_07():
    st = _two([V1B], {V1B: {"turn": 2.5}})
    for sc in st:
        st[sc][V1B]["wob_mean"] = 0.2
    cands = va.judge_all(st, {}, SC, demo=True)
    r = va.stage_v1b(cands, st, SC)
    assert r["pick"] == V1B and r.get("ask_07") is True, r
    for sc in st:
        st[sc][V1B]["wob_mean"] = 0.8
    assert not va.stage_v1b(cands, st, SC).get("ask_07")
    # 회전이 RPP 이하면 묻지 않음
    st_fast = _two([V1B], {V1B: {"turn": 1.5}})
    for sc in st_fast:
        st_fast[sc][V1B]["wob_mean"] = 0.0
    assert not va.stage_v1b(va.judge_all(st_fast, {}, SC, demo=True), st_fast, SC).get("ask_07")
    st2 = _two([V1B], {V1B: {"contact": True}})
    r2 = va.stage_v1b(va.judge_all(st2, {}, SC, demo=True), st2, SC)
    assert r2["pick"] is None and "미달" in r2["text"]
    assert va.stage_v1b({}, {}, SC)["text"].startswith("판정 못 함")


def test_pick_v4():
    def summ(pick, cand, times, turn=2.0):
        st = {cand: {"times": times, "turn_mean": turn}} if cand else {}
        return {"verdict": {"stage": {"pick": pick}}, "cells": {"c": {"stats": st}}}
    v2 = summ(C1, C1, [10.0, 12.0])
    v1b = summ(V1B, V1B, [9.0, 11.0])
    assert va.pick_v4(v2, v1b) == V1B
    assert va.pick_v4(summ(None, C1, [1.0]), v1b) == V1B
    assert va.pick_v4(summ(None, None, []), summ(None, V1B, [1.0])) is None
    # 같으면 회전, 그래도 같으면 V2 후보
    assert va.pick_v4(summ(C1, C1, [10.0]), summ(V1B, V1B, [10.0], turn=1.0)) == V1B
    assert va.pick_v4(summ(C1, C1, [10.0]), summ(V1B, V1B, [10.0])) == C1
    # V3 통과가 먼저
    assert va.pick_v4(v2, v1b, summ(A3, A3, [20.0])) == A3


def test_v3_same_twice_but_v1b_passed_goes_v4():
    v2 = _two([C1, C2], {C1: {"stall": 11.0}, C2: {"stall": 11.0}})
    prev = {"verdict": {"cands": va.judge_all(v2, {}, SC)}}
    v3 = va.judge_all(_two([A3], {A3: {"stall": 11.0}}), {}, SC, demo=True)
    v1b_ok = {"verdict": {"stage": {"pick": V1B}}}
    res = va.stage_v3(v3, prev, v1b_ok)
    assert not res.get("same_twice") and "V4로 감" in res["text"] and "v2 멈춤" not in res["text"], res
    # V1b가 통과가 아니면 그대로 멈춤
    res2 = va.stage_v3(v3, prev, {"verdict": {"stage": {"pick": None, "cand": V1B}, "cands": {V1B: {"grade": "미달"}}}})
    assert res2.get("same_twice")


def test_v3_same_twice_needs_definite_v1b_fail():
    v2 = _two([C1, C2], {C1: {"stall": 11.0}, C2: {"stall": 11.0}})
    prev = {"verdict": {"cands": va.judge_all(v2, {}, SC)}}
    v3 = va.judge_all(_two([A3], {A3: {"stall": 11.0}}), {}, SC, demo=True)
    # V1b 결과를 안 주면 멈춤으로 단정하지 않음
    r = va.stage_v3(v3, prev, None)
    assert not r.get("same_twice") and "V1b" in r["text"], r
    # V1b가 판정 못 함(보충 전)이면 멈춤이 아님
    unk = {"verdict": {"stage": {"pick": None, "cand": V1B},
                       "cands": {V1B: {"grade": "판정 못 함(구간 모자람)"}}}}
    r = va.stage_v3(v3, prev, unk)
    assert not r.get("same_twice") and "보충" in r["text"], r
    # 보충 뒤에도 판정 못 함이면 통과로 치지 않고 멈춤(10.2절)
    unk["after_fill"] = True
    assert va.stage_v3(v3, prev, unk).get("same_twice")
    # V1b 미달로 확정이면 멈춤
    bad = {"verdict": {"stage": {"pick": None, "cand": V1B}, "cands": {V1B: {"grade": "미달"}}}}
    assert va.stage_v3(v3, prev, bad).get("same_twice")


# ---- V4s (11절, 정적 시연 카트) ----
def _v4s(scene, a3=None, ref=None, ctls=(A3, C1)):
    rows = [_row(RPP, "", r) for r in range(10)]
    for c, kw in ((A3, a3), (C1, ref)):
        if c in ctls:
            rows += [_row(c, "", r, **(kw or {})) for r in range(10)]
    return _stats([c for c in ctls], scene=scene, rows=rows)


V4S = ("v4s_hall", "v4s_wide")


def test_v4s_registered():
    assert va.STAGE_SCENES["V4s"] == V4S and va.STAGE_CELLS["V4s"] == ["V4s_hall", "V4s_wide"]
    assert "V4s" in va.DEMO_STAGES
    assert va.sa.SCENES["v4s_hall"].name == va.sa.SCENES["v4s_wide"].name == "mppi_v2_v4s_2026-12-10.yaml"


def test_v4s_verdict_is_a3_only():
    # A3 통과면 A2_40(참고)이 떨어져도 통과
    st = {sc: _v4s(sc, ref={"contact": True}) for sc in V4S}
    r = va.stage_v4s(va.judge_all(st, {}, V4S, demo=True), V4S)
    assert r["pick"] == A3 and r["text"].startswith("G_settle_A3 통과"), r
    assert "참고 G_settle_A2_40 미달" in r["text"]
    # A3가 한 장면에서 접촉이면 미달, A2_40이 통과해도 고르지 않음
    st2 = {"v4s_hall": _v4s("v4s_hall", a3={"contact": True}), "v4s_wide": _v4s("v4s_wide")}
    r2 = va.stage_v4s(va.judge_all(st2, {}, V4S, demo=True), V4S)
    assert r2["pick"] is None and r2["text"].startswith("G_settle_A3 미달") and "참고 G_settle_A2_40 통과" in r2["text"]


def test_v4s_unknown_cases():
    # A3가 없으면 판정 못 함
    st = {sc: _v4s(sc, ctls=(C1,)) for sc in V4S}
    assert va.stage_v4s(va.judge_all(st, {}, V4S, demo=True), V4S)["text"].startswith("판정 못 함")
    # 한 장면 칸이 없으면 판정 못 함(통과로 치지 않음)
    st2 = {"v4s_hall": _v4s("v4s_hall")}
    r = va.stage_v4s(va.judge_all(st2, {}, V4S, demo=True), V4S)
    assert r["pick"] is None and "판정 못 함" in r["text"] and "v4s_wide" in r["text"]


def test_ctl_stats_body_gap_range():
    rows = [_row(RPP, "", r) for r in range(10)] + [_row(A3, "", r, contact=(r == 3)) for r in range(10)]
    rows[0]["body_min_m"] = 0.07
    rows[15]["body_min_m"] = None
    st = va.ctl_stats(rows, "v4s_hall", None)
    assert st[RPP]["gap_min"] == 0.05 and st[RPP]["gap_max"] == 0.07
    assert st[A3]["gap_min"] == 0.0 and st[A3]["gap_max"] == 0.05


def test_v4s_fill_follows_a3_only():
    # A2_40(참고)만 판정 못 함이면 보충 칸을 지시하지 않는다
    st = {sc: _v4s(sc, ref={}) for sc in V4S}
    st["v4s_wide"] = _v4s("v4s_wide", ctls=(A3,))
    r = va.stage_v4s(va.judge_all(st, {}, V4S, demo=True), V4S)
    assert "참고 G_settle_A2_40 판정 못 함" in r["text"] and r["pick"] == A3
    assert va.needs_fill("V4s", r) is False
    # A3가 판정 못 함이면 보충 칸
    st2 = {"v4s_hall": _v4s("v4s_hall")}
    r2 = va.stage_v4s(va.judge_all(st2, {}, V4S, demo=True), V4S)
    assert va.needs_fill("V4s", r2) is True
    # 다른 단계는 예전처럼 문장으로 본다
    assert va.needs_fill("V3", {"text": "판정 못 함(x)"}) is True and va.needs_fill("V3", {"text": "A3 통과"}) is False
    assert va.needs_fill("V2", {"text": "판정 못 함(x)"}) is False  # 4절 단계는 대상 아님


# ---- V4s_two (11.3절, 카트 둘) ----
CARTS2 = [("v4s_cart", "가운데", (0.79, 0.634, 0.91, 0.734), (0.404, 0.754)),
          ("v4s_cart_south", "남쪽", (0.799, 0.244, 0.919, 0.344), (0.0, 0.364))]
SQ = [(-0.05, -0.05), (0.05, -0.05), (0.05, 0.05), (-0.05, 0.05)]  # 시험용 몸 0.1 m 사각형


def _line(y, x0=0.5, x1=1.3, n=81):
    return [(i * 0.1, x0 + (x1 - x0) * i / (n - 1), y, 0.0) for i in range(n)]


def test_v4s_two_registered():
    assert va.STAGE_SCENES["V4s_two"] == ("v4s_two",) and va.STAGE_CELLS["V4s_two"] == ["V4s_two"]
    assert "V4s_two" in va.DEMO_STAGES and va.sa.SCENES["v4s_two"].name == "mppi_v2_v4s_two_2026-12-10.yaml"
    names = [c[0] for c in va.v4s_two_carts("v4s_two")]
    assert names == ["v4s_cart", "v4s_cart_south"]
    assert va.v4s_two_carts("v4s_two")[1][2] == (0.799, 0.244, 0.919, 0.344)


def test_cart_pass_by_aisle():
    mid = va.cart_pass(_line(0.52), CARTS2, SQ)
    assert mid["pass_by"] and mid["aisle"] == "가운데" and abs(mid["cart_gap_m"] - (0.634 - 0.57)) < 1e-9
    south = va.cart_pass(_line(0.12), CARTS2, SQ)
    assert south["pass_by"] and south["aisle"] == "남쪽" and abs(south["cart_gap_m"] - (0.244 - 0.17)) < 1e-9
    # 북쪽 급행 차선(y 0.88)으로 지나가면 통과 아님
    north = va.cart_pass(_line(0.88), CARTS2, SQ)
    assert not north["pass_by"] and north["aisle"] == "없음"
    # x 범위에 들어갔다가 되돌아 나오면 통과 아님
    back = _line(0.52, 0.5, 0.85, 40) + [(10 + i * 0.1, 0.85 - i * 0.01, 0.52, 0.0) for i in range(40)]
    assert not va.cart_pass(back, CARTS2, SQ)["pass_by"]
    # x 범위 안에서 띠를 벗어나면(카트 높이에서 진열대 위로 넘어가는 꼴) 통과 아님
    out = [(i * 0.1, 0.5 + 0.01 * i, 0.52 if not (0.82 <= 0.5 + 0.01 * i <= 0.86) else 0.39, 0.0) for i in range(81)]
    assert not va.cart_pass(out, CARTS2, SQ)["pass_by"]
    # 표본 하나가 x 범위를 건너뛰어도 앞뒤 두 점이 띠 안이면 통과
    jump = [(0.0, 0.6, 0.52, 0.0), (1.0, 0.7, 0.52, 0.0), (2.0, 1.0, 0.52, 0.0), (3.0, 1.2, 0.52, 0.0)]
    assert va.cart_pass(jump, CARTS2, SQ)["aisle"] == "가운데"


def _two_stats(a3_pass=10, rpp_pass=10, a3=None):
    rows = [_row(RPP, "", r) for r in range(10)] + [_row(A3, "", r, **(a3 or {})) for r in range(10)]
    for r in rows:
        k = a3_pass if r["controller"] == A3 else rpp_pass
        r.update(pass_by=r["repeat"] < k, aisle="남쪽" if r["repeat"] < k else "없음", cart_gap_m=0.06)
    return {"v4s_two": _stats([A3], scene="v4s_two", rows=rows)}


def test_v4s_two_gate():
    sc = ("v4s_two",)
    st = _two_stats()
    assert st["v4s_two"][A3]["passby_n"] == 10 and st["v4s_two"][A3]["aisles"] == {"남쪽": 10}
    assert st["v4s_two"][A3]["cart_gap_min"] == 0.06
    r = va.stage_v4s_two(va.judge_all(st, {}, sc, demo=True), st, sc)
    assert r["pick"] == A3 and r["text"].startswith("G_settle_A3 통과") and va.needs_fill("V4s_two", r) is False
    # 8/10은 넘김, 7/10은 판정 못 함(보충 칸이 아니라 멈추고 보고)
    st8 = _two_stats(a3_pass=8)
    assert va.stage_v4s_two(va.judge_all(st8, {}, sc, demo=True), st8, sc)["pick"] == A3
    for st7 in (_two_stats(a3_pass=7), _two_stats(rpp_pass=7)):
        c7 = va.judge_all(st7, {}, sc, demo=True)
        r7 = va.stage_v4s_two(c7, st7, sc)
        assert r7["pick"] is None and r7["text"].startswith("G_settle_A3 판정 못 함(카트 옆 통과 판") and r7["stop"]
        assert va.needs_fill("V4s_two", r7) is False and c7[A3]["grade"].startswith("판정 못 함(카트 옆 통과 판")
    # 통과 판이 모자라도 본 실패(접촉)는 함께 적는다
    stc = _two_stats(a3_pass=7, a3={"contact": True})
    rc = va.stage_v4s_two(va.judge_all(stc, {}, sc, demo=True), stc, sc)
    assert "본 실패" in rc["text"] and "v4s_two:2" in rc["text"]
    # 통과 판 기록이 없으면(분석 전) 판정 못 함
    stn = _two_stats()
    stn["v4s_two"][A3]["passby_n"] = None
    assert va.stage_v4s_two(va.judge_all(stn, {}, sc, demo=True), stn, sc)["pick"] is None


def test_cart_pass_aisle_recorded_without_pass():
    # 남쪽 통로로 들어가 카트 x 범위 안에서 멈춘 판: 통과 아님, 쓴 통로는 남쪽
    stuck = _line(0.12, 0.5, 0.85, 40)
    r = va.cart_pass(stuck, CARTS2, SQ)
    assert not r["pass_by"] and r["aisle"] == "남쪽"
    back = _line(0.52, 0.5, 0.85, 40) + [(10 + i * 0.1, 0.85 - i * 0.01, 0.52, 0.0) for i in range(40)]
    assert va.cart_pass(back, CARTS2, SQ)["aisle"] == "가운데"


def test_v4s_two_gate_waits_for_fill_when_runs_short():
    sc = ("v4s_two",)
    # 실시간 비로 3판이 빠져 7판만 있고 모두 통과: 아직 판정하지 않고 보충 칸
    st = _two_stats()
    s = st["v4s_two"][A3]
    s.update(legs=7, passby_n=7, complete=False)
    r = va.stage_v4s_two(va.judge_all(st, {}, sc, demo=True), st, sc)
    assert not r["stop"] and r["pick"] is None and va.needs_fill("V4s_two", r) is True
    # 7판 중 4판만 통과면 보충해도 8을 못 넘으므로 판정 못 함 · 멈춤
    st2 = _two_stats()
    st2["v4s_two"][A3].update(legs=7, passby_n=4, complete=False)
    r2 = va.stage_v4s_two(va.judge_all(st2, {}, sc, demo=True), st2, sc)
    assert r2["stop"] and va.needs_fill("V4s_two", r2) is False


def test_v4s_two_unknown_pass_is_not_called_short():
    sc = ("v4s_two",)
    st = _two_stats()
    st["v4s_two"][A3]["passby_n"] = None
    r = va.stage_v4s_two(va.judge_all(st, {}, sc, demo=True), st, sc)
    assert "카트 옆 통과 판 모름" in r["text"] and "미만" not in r["text"] and r["stop"]


# ---- 11.5절 A3d ----
def test_v4s_d_registered_with_rpp_reuse():
    assert va.STAGE_CELLS["V4s_d"] == ["V4s_two_d", "V4s_wide_d", "V4s_hall_d"]
    assert va.STAGE_SCENES["V4s_d"] == ("v4s_two", "v4s_wide", "v4s_hall")
    assert {k: va.REF_RPP[k] for k in va.STAGE_CELLS["V4s_d"]} == {"V4s_two_d": "V4s_two", "V4s_wide_d": "V4s_wide", "V4s_hall_d": "V4s_hall"}
    assert "V4s_d" in va.DEMO_STAGES and va.V4SD_MAIN.endswith("_A3_d")


def _d_cand(failed=(), grade="통과"):
    return {va.V4SD_MAIN: {"grade": grade, "failed": list(failed), "why": [], "scenes": {}}}


def _d_stats(n_a3d=10, n_rpp=10, legs=10):
    return {"v4s_two": {va.V4SD_MAIN: {"passby_n": n_a3d, "legs": legs}, va.RPP: {"passby_n": n_rpp, "legs": legs}}}


def test_v4s_d_pass_and_definite_fail_stops():
    ok = va.stage_v4s_d(_d_cand(), _d_stats(), ("v4s_two",))
    assert ok["pick"] == va.V4SD_MAIN and not ok["stop"]
    bad = va.stage_v4s_d(_d_cand(["v4s_two:3"], "미달"), _d_stats(), ("v4s_two",))
    assert bad["stop"] and bad["pick"] is None


def test_v4s_d_passby_lack_stops_and_short_runs_wait():
    lack = va.stage_v4s_d(_d_cand(), _d_stats(n_a3d=5), ("v4s_two",))
    assert lack["stop"] and "8/10 미만" in lack["text"]
    wait = va.stage_v4s_d(_d_cand(), _d_stats(n_a3d=7, legs=8), ("v4s_two",))
    assert not wait["stop"] and wait["unsure"]


def test_v4s_d_passby_only_on_the_two_cart_scene():
    res = va.stage_v4s_d(_d_cand(), {"v4s_wide": {va.V4SD_MAIN: {"passby_n": None, "legs": 10}}}, ("v4s_wide",))
    assert res["pick"] == va.V4SD_MAIN


def test_gate_stops_on_fail_or_stop():
    import v2_gate as vg
    summ = lambda res, cands: {"verdict": {"stage": res, "cands": cands, "headline": ""}}  # noqa: E731
    assert vg.decide(summ({"stop": False}, _d_cand())) == 0
    assert vg.decide(summ({"stop": True}, _d_cand())) == 1
    assert vg.decide(summ({"stop": False}, _d_cand(["v4s_two:3"], "미달"))) == 1
    assert vg.decide(summ({"stop": False}, _d_cand(grade="판정 못 함(x)"))) == 0


# ---- 11.6절 A3e · A3f ----
def test_v4s_e_f_registered_in_order_with_rpp_reuse():
    for st, x, main in (("V4s_e", "e", "_A3_e"), ("V4s_f", "f", "_A3_e_f")):
        assert va.STAGE_CELLS[st] == [f"V4s_wide_{x}", f"V4s_two_{x}", f"V4s_hall_{x}"]
        assert va.STAGE_SCENES[st] == ("v4s_wide", "v4s_two", "v4s_hall")
        assert st in va.DEMO_STAGES and va.CAND_STAGES[st][0] == va.BASE + main
        assert [va.REF_RPP[c] for c in va.STAGE_CELLS[st]] == ["V4s_wide", "V4s_two", "V4s_hall"]


def test_v4s_e_judges_its_own_candidate():
    m = va.CAND_STAGES["V4s_e"][0]
    cands = {m: {"grade": "통과", "failed": [], "why": [], "scenes": {}}}
    st = {"v4s_two": {m: {"passby_n": 10, "legs": 10}, va.RPP: {"passby_n": 10, "legs": 10}}}
    ok = va.stage_v4s_d(cands, st, ("v4s_wide", "v4s_two", "v4s_hall"), "V4s_e")
    assert ok["pick"] == m and "A3e" in ok["rule"] and "11.6절" in ok["rule"]
    assert va.stage_v4s_d(_d_cand(), st, ("v4s_two",), "V4s_e")["unsure"]  # A3d만 있으면 판정 못 함


def _summ(stage, failed=(), grade="통과", stop=False, pick=True):
    m = va.CAND_STAGES[stage][0]
    return {"verdict": {"stage": {"stop": stop, "pick": m if pick else None}, "headline": "",
                        "cands": {m: {"grade": grade, "failed": list(failed)}}}}


def test_gate_moves_to_the_next_candidate_on_fail_and_stops_after_a_pass():
    import v2_gate as vg
    assert vg.verdict(_summ("V4s_e", ["v4s_wide:4"], "미달", stop=True, pick=False), "V4s_e") == "fail"
    assert vg.to_skip("V4s_e", "V4s_wide_e", "fail") == ["V4s_two_e", "V4s_hall_e"]
    assert vg.to_skip("V4s_e", "V4s_hall_e", "pass") == ["V4s_wide_f", "V4s_two_f", "V4s_hall_f"]
    assert vg.to_skip("V4s_f", "V4s_two_f", "fail") == ["V4s_hall_f"]
    assert vg.to_skip("V4s_f", "V4s_hall_f", "pass") == []
    assert vg.verdict(_summ("V4s_e", grade="판정 못 함(x)", pick=False), "V4s_e") == "go"
    assert vg.verdict(_summ("V4s_e", grade="판정 못 함(카트 옆 통과 판 8/10 미만)", stop=True, pick=False), "V4s_e") == "stop"
    assert vg.verdict(_summ("V4s_e"), "V4s_e") == "pass"
    assert vg.stage_of("V4s_two_f") == "V4s_f" and vg.stage_of("V4s_two") is None


def test_gate_writes_the_skip_file(monkeypatch, tmp_path):
    import json
    import v2_gate as vg
    monkeypatch.setattr(vg, "OUT", tmp_path)
    monkeypatch.setenv("GATE_SKIP_FILE", str(tmp_path / "skip.txt"))

    def fake_main(argv):
        out = Path(argv[argv.index("--out") + 1])
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.json").write_text(json.dumps(_summ("V4s_e", ["v4s_wide:4"], "미달", stop=True, pick=False)))
        return 0

    monkeypatch.setattr(vg.va, "main", fake_main)
    assert vg.main(["V4s_wide_e"]) == 0
    assert (tmp_path / "skip.txt").read_text().split() == ["V4s_two_e", "V4s_hall_e"]
    monkeypatch.delenv("GATE_SKIP_FILE")
    assert vg.main(["V4s_wide_e"]) == 3  # 건너뜀 파일 없이는 오류(멈춤과 다른 값)


def test_gate_stops_when_the_last_scene_is_still_unknown():
    import v2_gate as vg
    assert vg.settle("V4s_e", "V4s_hall_e", "go") == "stop"  # 세 장면 뒤 모름 → 다음 후보로 가지 않고 멈추고 보고
    assert vg.settle("V4s_e", "V4s_two_e", "go") == "go"
    assert vg.settle("V4s_e", "V4s_hall_e", "pass") == "pass"
