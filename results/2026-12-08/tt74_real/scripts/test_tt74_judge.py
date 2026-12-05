"""tt74_judge.py 시험: 판 전에 만든 가짜 스택 자료로 이김 · 탈락 · 판정 못 함 · (가)/(나) 고르기를 본다. ROS 없이 돈다.
  python3 -m pytest -q results/2026-12-08/tt74_real/scripts/test_tt74_judge.py
"""
import copy
import json
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tt74_judge as tj  # noqa: E402

G, RPP = tj.G, tj.RPP
ORDER = {"A1": "RCRCRC", "B2": "RCRCRC", "B1": "CRCRCR", "A2": "CRCRCR"}
SUMMARY = {"calls": 1000, "predicted": 980, "unknown_cmd": 3, "predict_us_mean": 9.0, "predict_over_500us": 2}
SETTLE = {"handoffs": 10, "settles": 9, "timeouts": 1}


def leg(idx, pair, ctl, d, **kw):
    base = {"idx": idx, "pair": pair, "controller": ctl, "leg": d, "status": "SUCCEEDED", "counted": True,
            "redo_of": "", "selection_ok": True, "d1_note": False, "d1_bag": False, "d4_note": False,
            "s2": False, "s4": False, "stall_far_s": 0.0, "data_ok": True, "cli_s": 30.0}
    if ctl == G:
        base.update(q1_overshoot=0, rot_odom_s=3.0, hes_s=0.3, low_v_s=0.2, q4_wobble=0, missed=0, n_handoff=2,
                    reint_s=0.5, compute_ms=[8.0] * 50 + [20.0] * 2)
    else:
        base.update(q1_overshoot=1, rot_odom_s=4.0, hes_s=0.2, low_v_s=0.1, q4_wobble=0, missed=0, n_handoff=2,
                    reint_s=None, compute_ms=[])
    base.update(kw)
    return base


def stack(name, tag=None, **kw):
    legs = [leg(0, 0, RPP, "start", counted=False)]
    i = 1
    for p, ch in enumerate(ORDER[name], 1):
        for d in ("to_e3", "to_oout"):
            legs.append(leg(i, p, G if ch == "C" else RPP, d))
            i += 1
    s = {"scene": "R1", "stack": name, "tag": tag or f"1208_{name}", "param_ok": True, "over_slow_stop": False,
         "d2": "ok", "summary": dict(SUMMARY), "settle_summary": dict(SETTLE), "pred_count": 990,
         "compute_count_g": 1000, "settle_cmd_n": 30, "cpu_mean": 60.0 if name[0] == "A" else 62.0,
         "handoff_bag_total": 10, "legs": legs}
    s.update(kw)
    return s


def order(ctl, **kw):
    o = {"controller": ctl, "shipped_at_p1": True, "goal_status": ["SUCCEEDED", "SUCCEEDED"], "stall_far_s": [0, 0],
         "s2": False, "s4": False, "compute_ms": [9.0] * 40 if ctl == G else [], "over_slow_stop": False,
         "summary": dict(SUMMARY) if ctl == G else None, "param_ok": True,
         "settle_summary": dict(SETTLE) if ctl == G else None, "pred_count": 990 if ctl == G else 0,
         "compute_count_g": 1000 if ctl == G else 0}
    o.update(kw)
    return o


ABBA = {"A1": (RPP, G, G, RPP), "B2": (RPP, G, G, RPP), "B1": (G, RPP, RPP, G), "A2": (G, RPP, RPP, G)}


def r2_all(per_stack=4):
    """2.4절: 스택마다 주문 4건 ABBA(후보마다 4건, RPP 8건 = 6.2절 최소). per_stack=2는 그 앞 두 건만."""
    return [{"scene": "R2", "stack": s, "tag": f"1209_{s}", "orders": [order(c) for c in ABBA[s][:per_stack]]}
            for s in ("A1", "B1", "B2", "A2")]


def four(**per):
    return [per.get(n, stack(n)) for n in ("A1", "B1", "B2", "A2")]


def g_legs(s):
    return [x for x in s["legs"] if x["controller"] == G]


# ---- 이김과 고르기 ----
def test_both_win_and_equal_quality_picks_ga():
    res = tj.judge(four(), r2_all())
    assert res["candidates"]["ga"]["verdict"] == "이김"
    assert res["candidates"]["na"]["verdict"] == "이김"
    assert res["candidates"]["ga"]["quality"]["n"] == 12 and res["rpp"]["n"] == 24
    assert res["decision"]["pick"] == "ga" and not res["decision"]["provisional"]


def test_na_is_picked_only_when_q1_is_strictly_better_and_cpu_p95_are_close():
    b1, b2 = stack("B1"), stack("B2")
    for s in (b1, b2):
        for x in g_legs(s):
            x["q1_overshoot"] = 0
    a1, a2 = stack("A1"), stack("A2")
    for s in (a1, a2):
        for x in g_legs(s)[:2]:
            x["q1_overshoot"] = 1  # (가) Q1 평균 > 0, 그래도 RPP(1) 이하라 이김
    res = tj.judge(four(A1=a1, A2=a2, B1=b1, B2=b2), r2_all())
    assert res["candidates"]["ga"]["verdict"] == res["candidates"]["na"]["verdict"] == "이김"
    assert res["decision"]["pick"] == "na"
    # CPU가 5 %p보다 더 들면 (가)
    b1["cpu_mean"] = b2["cpu_mean"] = 65.5
    assert tj.judge(four(A1=a1, A2=a2, B1=b1, B2=b2), r2_all())["decision"]["pick"] == "ga"


def test_na_q1_tie_uses_reint():
    b1, b2 = stack("B1"), stack("B2")
    for s in (b1, b2):
        for x in g_legs(s):
            x["reint_s"] = 0.2
    res = tj.judge(four(B1=b1, B2=b2), r2_all())
    assert res["decision"]["pick"] == "na"


def test_only_one_wins():
    a1 = stack("A1")
    for x in g_legs(a1):
        x["rot_odom_s"] = 9.0  # W2 미달
    res = tj.judge(four(A1=a1), r2_all())
    assert res["candidates"]["ga"]["verdict"] == "이기지 못함"
    assert res["candidates"]["ga"]["wins"]["W2"] is False
    assert res["decision"]["pick"] == "na"


def test_no_winner_keeps_rpp():
    s = four()
    for st in s:
        for x in g_legs(st):
            x["q1_overshoot"] = 1  # RPP와 같음: W1 채움
            x["rot_odom_s"] = 4.0
            x["hes_s"], x["low_v_s"] = 0.2, 0.1
    res = tj.judge(s, r2_all())
    for c in ("ga", "na"):
        assert res["candidates"][c]["wins"]["W6"] is False
        assert res["candidates"][c]["verdict"] == "이기지 못함"
    assert res["decision"]["result"] == "RPP 유지"


def test_w5_uses_rpp_per_leg_mean_times_12_plus_3():
    s = four()
    for st in s:
        for x in st["legs"]:
            if x["controller"] == RPP and x["counted"]:
                x["missed"] = 1  # RPP 평균 1 -> 상한 15
    for st in (s[0], s[3]):
        for x in g_legs(st):
            x["missed"] = 2  # (가) 합 24 > 15
    res = tj.judge(s, r2_all())
    assert res["candidates"]["ga"]["wins"]["W5"] is False
    assert res["candidates"]["na"]["wins"]["W5"] is True


# ---- 탈락 ----
@pytest.mark.parametrize("change, key", [
    (lambda x: x.update(stall_far_s=11.0), "S3_r1"),
    (lambda x: x.update(s4=True), "S4_r1"),
    (lambda x: x.update(compute_ms=[8.0] * 10 + [51.0]), "C1_r1"),
])
def test_a_safety_failure_eliminates(change, key):
    a1 = stack("A1")
    change(g_legs(a1)[3])
    res = tj.judge(four(A1=a1), r2_all())
    assert res["candidates"]["ga"]["verdict"] == "탈락"
    assert key in res["candidates"]["ga"]["fail"]
    assert res["candidates"]["na"]["verdict"] == "이김"


def test_contact_in_a_discarded_leg_still_eliminates():
    a1 = stack("A1")
    x = g_legs(a1)[0]
    x["d4_note"], x["s2"] = True, True
    res = tj.judge(four(A1=a1), r2_all())
    assert res["candidates"]["ga"]["verdict"] == "탈락" and "S2_r1" in res["candidates"]["ga"]["fail"]


def test_over_slow_stop_eliminates_and_the_other_candidate_needs_only_12_rpp_legs():
    a1 = stack("A1", over_slow_stop=True)
    a1["legs"] = a1["legs"][:5]  # 짝 둘만 돌고 멈춤
    res = tj.judge([a1, stack("B1"), stack("B2")], r2_all())
    assert res["candidates"]["ga"]["verdict"] == "탈락" and "C1_r1" in res["candidates"]["ga"]["fail"]
    assert res["rpp"]["n"] == 2 + 6 + 6
    assert res["candidates"]["na"]["verdict"] == "이김", res["candidates"]["na"]["unsure"]


def test_c2_prediction_time_over_the_bar_eliminates():
    a2 = stack("A2")
    a2["summary"]["predict_us_mean"] = 120.0
    res = tj.judge(four(A2=a2), r2_all())
    assert res["candidates"]["ga"]["verdict"] == "탈락" and "C2_r1" in res["candidates"]["ga"]["fail"]
    b1 = stack("B1")
    b1["summary"]["predict_over_500us"] = 30  # 1000+1000 calls의 1 % = 20
    res = tj.judge(four(B1=b1), r2_all())
    assert res["candidates"]["na"]["verdict"] == "탈락"


def test_r2_failure_eliminates():
    r2 = r2_all()
    r2[1]["orders"][0]["shipped_at_p1"] = False  # B1 후보 주문
    res = tj.judge(four(), r2)
    assert res["candidates"]["na"]["verdict"] == "탈락" and "S1_r2" in res["candidates"]["na"]["fail"]


def test_a_failed_leg_is_not_discarded_even_with_d4():
    a1 = stack("A1")
    x = g_legs(a1)[2]
    x["d4_note"], x["status"] = True, "ABORTED"
    res = tj.judge(four(A1=a1), r2_all())
    assert res["candidates"]["ga"]["verdict"] == "탈락" and "S1_r1" in res["candidates"]["ga"]["fail"]
    assert res["candidates"]["ga"]["dropped"] == []


# ---- 판정 못 함 ----
def test_missing_summary_line_means_unsure_c2():
    a1 = stack("A1", summary=None)
    res = tj.judge(four(A1=a1), r2_all())
    assert res["candidates"]["ga"]["verdict"] == "판정 못 함"
    assert any("C2" in u for u in res["candidates"]["ga"]["unsure"])


def test_param_check_missing_makes_the_stack_invalid():
    b2 = stack("B2", param_ok=None)
    res = tj.judge(four(B2=b2), r2_all())
    assert res["candidates"]["na"]["verdict"] == "판정 못 함"
    assert any("6.3" in u for u in res["candidates"]["na"]["unsure"])


def test_no_settle_evidence_makes_the_stack_invalid():
    b2 = stack("B2", settle_summary=None, settle_cmd_n=0)
    assert tj.judge(four(B2=b2), r2_all())["candidates"]["na"]["verdict"] == "판정 못 함"


def test_rpp_failure_makes_both_unsure():
    b1 = stack("B1")
    [x for x in b1["legs"] if x["controller"] == RPP and x["counted"]][0]["stall_far_s"] = 12.0
    res = tj.judge(four(B1=b1), r2_all())
    for c in ("ga", "na"):
        assert res["candidates"][c]["verdict"] == "판정 못 함"
        assert any("6.6" in u for u in res["candidates"][c]["unsure"])


def test_d2_stack_is_dropped_so_legs_are_short():
    res = tj.judge(four(A2=stack("A2", d2="bad")), r2_all())
    assert res["excluded_stacks"] == ["1208_A2"]
    assert res["candidates"]["ga"]["verdict"] == "판정 못 함"
    assert res["candidates"]["na"]["verdict"] == "판정 못 함"  # RPP 18 < 24


def test_too_few_handoffs_is_unsure():
    s = four()
    for st in s:
        for x in st["legs"]:
            x["n_handoff"] = 0
    res = tj.judge(s, r2_all())
    assert all(res["candidates"][c]["verdict"] == "판정 못 함" for c in ("ga", "na"))


def test_settle_timeouts_over_half_make_both_unsure():
    a1 = stack("A1", settle_summary={"handoffs": 10, "settles": 8, "timeouts": 5})
    res = tj.judge(four(A1=a1), r2_all())
    assert all(any("6.5" in u for u in res["candidates"][c]["unsure"]) for c in ("ga", "na"))


# ---- 버릴 구간과 다시 돌기 ----
def test_d4_pair_is_replaced_by_its_redo_pair():
    a1 = stack("A1")
    for x in [x for x in a1["legs"] if x["pair"] == 2]:
        x["d4_note"] = True
    a1["legs"] += [leg(13, "r1", G, "to_e3", redo_of="2"), leg(14, "r1", G, "to_oout", redo_of="2")]
    res = tj.judge(four(A1=a1), r2_all())
    v = res["candidates"]["ga"]
    assert v["quality"]["n"] == 12 and v["verdict"] == "이김"
    assert [d["why"] for d in v["dropped"]] == ["D4", "D4"]


def test_d1_without_bag_evidence_is_kept_and_the_redo_pair_is_not_counted():
    a1 = stack("A1")
    for x in [x for x in a1["legs"] if x["pair"] == 2]:
        x["d1_note"] = True
    a1["legs"] += [leg(13, "r1", G, "to_e3", redo_of="2"), leg(14, "r1", G, "to_oout", redo_of="2")]
    res = tj.judge(four(A1=a1), r2_all())
    v = res["candidates"]["ga"]
    assert v["quality"]["n"] == 12 and v["dropped"] == []
    assert any("bag에서 보이지 않아" in n for n in res["notes"])
    # bag에도 보이면 버리고 다시 돌기로 메운다
    for x in [x for x in a1["legs"] if x["pair"] == 2]:
        x["d1_bag"] = True
    v = tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]
    assert v["quality"]["n"] == 12 and [d["why"] for d in v["dropped"]] == ["D1", "D1"]


def test_selection_mismatch_d5_without_redo_leaves_legs_short():
    b1 = stack("B1")
    g_legs(b1)[0]["selection_ok"] = False
    res = tj.judge(four(B1=b1), r2_all())
    assert res["candidates"]["na"]["verdict"] == "판정 못 함"


# ---- R2 덜 돔 ----
def test_four_abba_orders_per_stack_meet_the_r2_minimum():
    res = tj.judge(four(), r2_all())
    assert res["candidates"]["ga"]["r2_orders"] == {"x": 4, "x_goals": 8, "rpp": 8}
    assert res["candidates"]["ga"]["r2_done"] is True and res["decision"]["provisional"] is False


def test_two_orders_per_stack_is_short_of_the_r2_minimum():
    # 스택마다 주문 2건(RPP 1 · 후보 1)이면 후보 2건 · RPP 4건이라 6.2절 최소(4 · 8)에 못 미친다
    res = tj.judge(four(), r2_all(per_stack=2))
    assert res["candidates"]["ga"]["r2_orders"] == {"x": 2, "x_goals": 4, "rpp": 4}
    assert res["decision"]["provisional"] is True


def test_without_r2_a_winner_is_provisional():
    res = tj.judge(four(), None)
    assert res["decision"]["provisional"] is True and "잠정" in res["decision"]["result"]


def test_cli_writes_json_and_markdown(tmp_path):
    files = []
    for s in four():
        p = tmp_path / f"{s['tag']}.json"
        p.write_text(json.dumps(s), encoding="utf-8")
        files.append(str(p))
    r2 = []
    for s in r2_all():
        p = tmp_path / f"r2_{s['stack']}.json"
        p.write_text(json.dumps(s), encoding="utf-8")
        r2.append(str(p))
    run = subprocess.run([sys.executable, str(HERE / "tt74_judge.py"), "--r1", *files, "--r2", *r2,
                          "--out", str(tmp_path / "v.json"), "--md", str(tmp_path / "v.md")],
                         capture_output=True)
    assert run.returncode == 0, run.stderr.decode(errors="replace")
    assert json.loads((tmp_path / "v.json").read_text(encoding="utf-8"))["decision"]["pick"] == "ga"
    assert "결정" in (tmp_path / "v.md").read_text(encoding="utf-8")


def test_judge_does_not_change_its_input():
    s = four()
    before = copy.deepcopy(s)
    tj.judge(s, r2_all())
    assert s == before


# ---- tt74_judge_all.sh: TAG에서 스택을 읽어 분석 · 판정을 잇는다(분석은 가짜) ----
STUB_ANALYZE = r'''
import json, sys
sys.path.insert(0, sys.argv[0].rsplit("/", 1)[0])
import test_fixture as fx
a = dict(zip(sys.argv[2::2], sys.argv[3::2]))
scene, stack, tag = sys.argv[1], a["--stack"], a["--tag"]
data = fx.stack(stack, tag) if scene == "r1" else [s for s in fx.r2_all() if s["stack"] == stack][0]
open(a["--out"], "w").write(json.dumps(data))
'''


def test_judge_all_reads_stacks_from_tags(tmp_path):
    import shutil
    s = tmp_path / "tt74_real" / "scripts"
    s.mkdir(parents=True)
    for f in ("tt74_judge_all.sh", "tt74_judge.py"):
        shutil.copy(HERE / f, s)
    shutil.copy(HERE / "test_tt74_judge.py", s / "test_fixture.py")
    (s / "tt74_analyze.py").write_text(STUB_ANALYZE)
    tags = ["1208_r1_A1", "1208_r1_B1", "1208_r1_B2_r", "1208_r1_A2"]
    run = subprocess.run(["bash", str(s / "tt74_judge_all.sh"), "--r1", *tags, "--r2", "1209_r2_A1", "1209_r2_B1",
                          "1209_r2_B2", "1209_r2_A2"], capture_output=True)
    assert run.returncode == 0, (run.stdout + run.stderr).decode(errors="replace")
    v = json.loads((tmp_path / "tt74_real" / "analysis" / "verdict.json").read_text(encoding="utf-8"))
    assert v["decision"]["pick"] == "ga" and v["candidates"]["na"]["stacks"] == ["1208_r1_B1", "1208_r1_B2_r"]
    bad = subprocess.run(["bash", str(s / "tt74_judge_all.sh"), "--r1", "1208_x"], capture_output=True)
    assert bad.returncode == 2


# ---- C2 범위: 스택 전체 ----
def test_c2_is_judged_per_stack_not_over_the_candidate():
    # A1 혼자 1 % 넘음(15/1000), A2와 합치면 15/2000으로 1 % 안이지만 스택마다 재므로 탈락
    a1 = stack("A1")
    a1["summary"]["predict_over_500us"] = 15
    a2 = stack("A2")
    a2["summary"]["predict_over_500us"] = 0
    res = tj.judge(four(A1=a1, A2=a2), r2_all())
    v = res["candidates"]["ga"]
    assert "C2_r1" in v["fail"] and v["c2_r1"]["scope"] == "스택 전체"
    assert v["c2_r1"]["stacks"]["1208_A1"]["over_frac"] == 0.015


def test_r2_c2_sums_the_order_processes_of_a_stack():
    # A1의 G 주문 두 프로세스: 15/1000과 0/1000 -> 합 15/2000 = 0.75 %로 1 % 안, 평균은 calls로 가중
    r2 = r2_all()
    xo = [o for o in r2[0]["orders"] if o["controller"] == G]
    xo[0]["summary"].update(predict_over_500us=15, predict_us_mean=40.0)
    xo[1]["summary"].update(predict_over_500us=0, predict_us_mean=20.0, calls=3000, predicted=2950)
    res = tj.judge(four(), r2)
    v = res["candidates"]["ga"]
    st = v["c2_r2"]["stacks"]["1209_A1"]
    assert st["calls"] == 4000 and st["predict_over_500us"] == 15 and st["predict_us_mean"] == 25.0
    assert v["safety"]["C2_r2"] is True and v["verdict"] == "이김"


def test_r2_c2_unknown_when_one_order_process_has_no_summary():
    r2 = r2_all()
    [o for o in r2[3]["orders"] if o["controller"] == G][1]["summary"] = None  # A2의 두 번째 G 주문
    res = tj.judge(four(), r2)
    v = res["candidates"]["ga"]
    assert v["safety"]["C2_r2"] is None and v["verdict"] == "판정 못 함"
    assert v["c2_r2"]["stacks"]["1209_A2"] == {"known": False}


def test_markdown_states_the_c2_scope():
    assert "C2 범위: 스택 전체" in tj.to_md(tj.judge(four(), r2_all()))


# ---- Codex 1회차 지적(12-05) ----
def _orders(r2, stack, ctl):
    return [o for s in r2 if s["stack"] == stack for o in s["orders"] if o["controller"] == ctl]


@pytest.mark.parametrize("ctl", [G, RPP])
def test_r2_order_whose_params_differ_makes_the_candidate_unsure(ctl):
    r2 = r2_all()
    _orders(r2, "A1", ctl)[0]["param_ok"] = False
    v = tj.judge(four(), r2)["candidates"]["ga"]
    assert v["verdict"] == "판정 못 함" and any("6.3" in u and "R2" in u for u in v["unsure"])


def test_r2_order_with_too_few_predictions_or_no_settle_mark_is_unsure():
    r2 = r2_all()
    _orders(r2, "B1", G)[0]["summary"]["predicted"] = 500
    v = tj.judge(four(), r2)["candidates"]["na"]
    assert v["verdict"] == "판정 못 함" and any("6.3" in u and "predicted" in u for u in v["unsure"])
    r2 = r2_all()
    _orders(r2, "B2", G)[1]["settle_summary"] = None
    v = tj.judge(four(), r2)["candidates"]["na"]
    assert v["verdict"] == "판정 못 함" and any("6.3" in u and "정착" in u for u in v["unsure"])


@pytest.mark.parametrize("change", [lambda o: o.update(shipped_at_p1=False), lambda o: o.update(s4=True),
                                    lambda o: o.update(stall_far_s=[0, 10.0]), lambda o: o.update(s2=True),
                                    lambda o: o.update(goal_status=["SUCCEEDED", "ABORTED"])])
def test_r2_rpp_failure_makes_both_unsure(change):
    r2 = r2_all()
    change(_orders(r2, "A2", RPP)[0])
    res = tj.judge(four(), r2)
    for c in ("ga", "na"):
        assert res["candidates"][c]["verdict"] == "판정 못 함"
        assert any("6.6" in u and "R2" in u for u in res["candidates"][c]["unsure"])


def test_r2_order_without_goal_windows_is_not_a_success_and_r2_is_not_done():
    r2 = r2_all()
    _orders(r2, "A1", G)[0].update(goal_status=[], stall_far_s=[])
    v = tj.judge(four(), r2)["candidates"]["ga"]
    assert v["safety"]["S1_r2"] is not True
    assert v["verdict"] == "판정 못 함" and any("6.4" in u and "R2" in u for u in v["unsure"])
    assert v["r2_done"] is False


def test_r2_needs_eight_nav2_goal_windows_for_the_candidate():
    r2 = r2_all()
    _orders(r2, "A2", G)[0].update(goal_status=["SUCCEEDED"], stall_far_s=[0])
    v = tj.judge(four(), r2)["candidates"]["ga"]
    assert v["r2_orders"]["x_goals"] == 7 and v["r2_done"] is False


def test_d6_discards_the_batch_where_the_bit_was_seen_and_everything_after():
    a1 = stack("A1")
    legs = [x for x in a1["legs"] if x["counted"]]
    for x in legs[6:8]:  # 짝 4(G) 뒤에서 비트를 봤다
        x["d6_note"] = True
    res = tj.judge(four(A1=a1), r2_all())
    dropped = res["candidates"]["ga"]["dropped"]
    assert [(d["idx"], d["why"]) for d in dropped] == [(i, "D6") for i in (7, 8, 9, 10, 11, 12)]
    assert res["rpp"]["n"] == 24 - 2  # 짝 5(RPP)도 버린다


def test_failures_in_a_d2_stack_still_count_for_safety():
    a2 = stack("A2", d2="bad")
    g_legs(a2)[1]["s2"] = True
    res = tj.judge(four(A2=a2), r2_all())
    assert "S2_r1" in res["candidates"]["ga"]["fail"] and res["candidates"]["ga"]["verdict"] == "탈락"
    a2 = stack("A2", d2="bad")
    g_legs(a2)[0]["status"] = "ABORTED"
    assert "S1_r1" in tj.judge(four(A2=a2), r2_all())["candidates"]["ga"]["fail"]


def test_a_stall_of_exactly_10_s_fails():
    a1 = stack("A1")
    g_legs(a1)[3]["stall_far_s"] = 10.0
    assert "S3_r1" in tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]["fail"]
    r2 = r2_all()
    _orders(r2, "B1", G)[0]["stall_far_s"] = [0, 10.0]
    assert "S3_r2" in tj.judge(four(), r2)["candidates"]["na"]["fail"]


def test_no_compute_ms_is_unsure_not_a_failure():
    a1, a2 = stack("A1"), stack("A2")
    for x in g_legs(a1) + g_legs(a2):
        x["compute_ms"] = []
    v = tj.judge(four(A1=a1, A2=a2), r2_all())["candidates"]["ga"]
    assert v["safety"]["C1_r1"] is None and "C1_r1" not in v["fail"]
    assert v["verdict"] == "판정 못 함" and any("C1" in u for u in v["unsure"])


def test_two_tags_of_one_stack_name_are_not_two_stacks():
    a1 = stack("A1")
    a1r = stack("A1", tag="1208_A1_r")
    res = tj.judge([a1, a1r, stack("B1"), stack("B2")], r2_all())
    assert any("6.1 스택" in u for u in res["candidates"]["ga"]["unsure"])


# ---- Codex 2회차(12-05) ----
@pytest.mark.parametrize("timeouts, unsure", [(5, False), (6, True)])
def test_r2_settle_timeouts_over_half_make_both_unsure(timeouts, unsure):
    r2 = r2_all()
    _orders(r2, "A1", G)[0]["settle_summary"] = {"handoffs": 10, "settles": 10, "timeouts": timeouts}
    res = tj.judge(four(), r2)
    for c in ("ga", "na"):
        assert any("6.5" in u and "R2" in u for u in res["candidates"][c]["unsure"]) is unsure


def test_r2_goal_windows_must_be_two_in_every_order():
    r2 = r2_all()
    xo = _orders(r2, "A1", G) + _orders(r2, "A2", G)
    for o, n in zip(xo, (1, 3, 2, 2)):
        o["goal_status"], o["stall_far_s"] = ["SUCCEEDED"] * n, [0.0] * n
    v = tj.judge(four(), r2)["candidates"]["ga"]
    assert v["r2_orders"]["x_goals"] == 8  # 합은 8이지만
    assert v["r2_done"] is False and any("6.4" in u and "goal 구간" in u for u in v["unsure"])


def test_r2_rpp_order_with_a_wrong_goal_count_is_not_counted():
    r2 = r2_all()
    o = _orders(r2, "B2", RPP)[0]
    o["goal_status"], o["stall_far_s"] = ["SUCCEEDED"] * 3, [0.0] * 3
    res = tj.judge(four(), r2)
    assert res["candidates"]["ga"]["r2_done"] is False and res["candidates"]["na"]["r2_done"] is False


@pytest.mark.parametrize("ctl", [G, RPP])
def test_r2_window_without_odom_is_missing_data_not_no_stall(ctl):
    r2 = r2_all()
    _orders(r2, "A2", ctl)[1]["stall_far_s"] = [0.0, None]
    v = tj.judge(four(), r2)["candidates"]["ga"]
    assert v["verdict"] == "판정 못 함" and any("6.4" in u and "odom" in u for u in v["unsure"])


def test_a_link_lost_leg_is_not_counted_and_not_a_failure_but_makes_unsure():
    a1 = stack("A1")
    lost = leg(13, 6, G, "to_e3", status="LINK_LOST", link_lost=True, data_ok=False, rot_odom_s=None, hes_s=None,
               low_v_s=None, q1_overshoot=None, q4_wobble=None, missed=None, n_handoff=None, compute_ms=[])
    a1["legs"].append(lost)
    v = tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]
    assert "S1_r1" not in v["fail"] and v["quality"]["n"] == 12
    assert v["verdict"] == "판정 못 함" and any("6.4" in u and "연결" in u for u in v["unsure"])


# ---- Codex 3회차(12-05) ----
def _lost(ctl, **kw):
    return leg(13, 6, ctl, "to_e3", link_lost=True, data_ok=False, rot_odom_s=None, hes_s=None, low_v_s=None,
               q1_overshoot=None, q4_wobble=None, missed=None, n_handoff=None, compute_ms=[], **kw)


def test_a_link_lost_candidate_leg_canceled_in_the_bag_is_a_failure_not_dropped():
    # 5절: 시간 초과 · 확인된 실패는 통신 문제(D5)와 겹쳐도 버리지 않는다
    a1 = stack("A1")
    a1["legs"].append(_lost(G, status="CANCELED"))
    v = tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]
    assert "S1_r1" in v["fail"] and v["verdict"] == "탈락"
    assert v["dropped"] == [] and not any("연결" in u for u in v["unsure"])


def test_a_link_lost_candidate_leg_that_stalled_is_a_stall_failure():
    a1 = stack("A1")
    a1["legs"].append(_lost(G, status="LINK_LOST", stall_far_s=12.0))
    v = tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]
    assert "S3_r1" in v["fail"] and v["verdict"] == "탈락"


def test_a_link_lost_rpp_leg_aborted_in_the_bag_is_an_rpp_failure():
    a1 = stack("A1")
    a1["legs"].append(_lost(RPP, status="ABORTED"))
    res = tj.judge(four(A1=a1), r2_all())
    for c in ("ga", "na"):
        assert res["candidates"][c]["verdict"] == "판정 못 함"
        assert any(u.startswith("6.6 RPP 실패") for u in res["candidates"][c]["unsure"])


def test_a_link_lost_leg_without_evidence_is_dropped_as_d5():
    a1 = stack("A1")
    a1["legs"].append(_lost(G, status="LINK_LOST"))
    v = tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]
    assert [(d["idx"], d["why"]) for d in v["dropped"]] == [(13, "D5")]


@pytest.mark.parametrize("n", [0, 1, 3])
def test_r2_extra_rpp_order_with_a_wrong_goal_count_is_unsure_even_when_eight_are_fine(n):
    r2 = r2_all()
    r2[0]["orders"].append(order(RPP, order_tag="1209_A1_r_o4_RPP", goal_status=["SUCCEEDED"] * n,
                                 stall_far_s=[0.0] * n))
    res = tj.judge(four(), r2)
    for c in ("ga", "na"):
        v = res["candidates"][c]
        assert v["r2_done"] is True  # 정상 RPP 8건은 있다
        assert v["verdict"] == "판정 못 함" and any("6.4" in u and "RPP" in u and "goal 구간" in u for u in v["unsure"])


# ---- 12-05 오후 Codex 1회차(f5332845 검토) ----
def test_a_link_lost_rpp_leg_without_evidence_makes_both_candidates_unsure():
    # RPP는 두 후보가 함께 쓰므로 A1의 RPP 구간이 근거 없이 끊기면 (나)에도 6.4
    a1 = stack("A1")
    a1["legs"].append(_lost(RPP, status="LINK_LOST"))
    res = tj.judge(four(A1=a1), r2_all())
    for c in ("ga", "na"):
        v = res["candidates"][c]
        assert v["verdict"] == "판정 못 함" and any("6.4" in u and "연결" in u and "1208_A1:13" in u
                                                  for u in v["unsure"]), (c, v["unsure"])


# ---- 12-06 사용자 결정 ③: bag 없는 주문 줄은 판정 못 함 ----
def _no_bag(ctl, **kw):
    return order(ctl, order_tag="1209_A1_o9_" + ctl, no_bag=True, shipped_at_p1=False, goal_status=[], stall_far_s=[],
                 compute_ms=[], summary=None, settle_summary=None, pred_count=0, compute_count_g=0, **kw)


@pytest.mark.parametrize("ctl", [G, RPP])
def test_r2_order_row_without_a_bag_is_unsure_not_a_failure(ctl):
    r2 = r2_all()
    r2[0]["orders"].append(_no_bag(ctl))
    res = tj.judge(four(), r2)
    for c in ("ga", "na") if ctl == RPP else ("ga",):  # RPP는 두 후보가 함께 쓴다. G 주문은 그 후보만
        v = res["candidates"][c]
        assert v["verdict"] == "판정 못 함", v
        assert not v["fail"] and any("6.4" in u and "bag 없는 주문" in u for u in v["unsure"])


def test_r2_order_row_without_a_bag_does_not_hide_a_real_failure():
    r2 = r2_all()
    r2[0]["orders"].append(_no_bag(G))
    _orders(r2, "A1", G)[0].update(goal_status=["SUCCEEDED", "ABORTED"])
    assert tj.judge(four(), r2)["candidates"]["ga"]["verdict"] == "탈락"


# ---- 12-06 사용자 결정 ①: 끊긴 구간은 끝 상태 · 10 s 멈춤이 있으면 글자대로 실패 ----
def test_a_link_lost_candidate_leg_aborted_in_the_bag_is_a_failure():
    a1 = stack("A1")
    a1["legs"].append(_lost(G, status="ABORTED"))
    v = tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]
    assert "S1_r1" in v["fail"] and v["verdict"] == "탈락" and v["dropped"] == []


def test_a_link_lost_leg_stall_of_exactly_ten_seconds_is_a_failure():
    a1 = stack("A1")
    a1["legs"].append(_lost(G, status="LINK_LOST", stall_far_s=10.0))
    assert "S3_r1" in tj.judge(four(A1=a1), r2_all())["candidates"]["ga"]["fail"]
