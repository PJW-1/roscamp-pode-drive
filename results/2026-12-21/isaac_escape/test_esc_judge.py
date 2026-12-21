"""esc_judge.py 시험 (Isaac 없이)."""

import numpy as np
import pytest

import esc_judge as ej


def ev(e, k, table="t1", row=None):
    n = len(e)
    return {"dir": "x", "row": np.arange(n) if row is None else row, "E": np.array(e, float), "K": np.array(k, float),
            "table": table, "policy": None}


def base(n=400, seed=0):
    rng = np.random.default_rng(seed)
    old = ev(rng.random(n) < 0.3, rng.random(n) < 0.10)
    rule = ev(rng.random(n) < 0.5, rng.random(n) < 0.05)
    return old, rule


def test_clear_win_passes():
    old, rule = base()
    s1 = ev(np.ones(400), np.zeros(400))
    s2 = ev(np.ones(400), np.zeros(400))
    assert ej.judge({"old": old, "rule": rule, "s1": s1, "s2": s2})["verdict"] == "pass"


def test_same_as_old_fails():
    old, rule = base()
    s1 = ev(old["E"].copy(), old["K"].copy())
    s2 = ev(old["E"].copy(), old["K"].copy())
    res = ej.judge({"old": old, "rule": rule, "s1": s1, "s2": s2})
    assert res["verdict"] == "fail"
    assert not any(r["met"] for r in res["rows"] if r["metric"] == "E" and r["control"] == "old")


def test_more_contact_fails():
    old, rule = base()
    s1 = ev(np.ones(400), np.r_[np.ones(200), np.zeros(200)])
    s2 = ev(np.ones(400), np.r_[np.ones(200), np.zeros(200)])
    res = ej.judge({"old": old, "rule": rule, "s1": s1, "s2": s2})
    assert res["verdict"] == "fail"
    assert not any(r["met"] for r in res["rows"] if r["metric"] == "K")


def test_seed_spread_is_the_threshold():
    old, rule = base()
    # seed 1 은 크게 이기고 seed 2 는 대조와 거의 같다: S_X 가 커져 seed 1 도 문턱을 못 넘어야 한다
    s1 = ev(np.ones(400), np.zeros(400))
    s2 = ev(rule["E"].copy(), np.zeros(400))
    res = ej.judge({"old": old, "rule": rule, "s1": s1, "s2": s2})
    e_rule = [r for r in res["rows"] if r["metric"] == "E" and r["control"] == "rule"]
    assert e_rule[0]["T"] == pytest.approx(abs(1.0 - rule["E"].mean()))
    assert not e_rule[0]["met"] and not e_rule[1]["met"]


def test_equal_contact_at_threshold_counts_as_more():
    old, rule = base()
    s1 = ev(np.ones(400), rule["K"].copy())
    s2 = ev(np.ones(400), rule["K"].copy())
    rows = ej.judge({"old": old, "rule": rule, "s1": s1, "s2": s2})["rows"]
    k_rule = [r for r in rows if r["metric"] == "K" and r["control"] == "rule"]
    assert all(r["delta"] == 0 and r["T"] == 0 and not r["met"] for r in k_rule)


def test_different_tables_are_not_judged():
    old, rule = base()
    s1 = ev(np.ones(400), np.zeros(400), table="t2")
    res = ej.judge({"old": old, "rule": rule, "s1": s1, "s2": ev(np.ones(400), np.zeros(400))})
    assert res["verdict"] == "not judged"


def test_rows_must_match():
    old, rule = base()
    s1 = ev(np.ones(400), np.zeros(400), row=np.arange(1, 401))
    with pytest.raises(ValueError):
        ej.judge({"old": old, "rule": rule, "s1": s1, "s2": ev(np.ones(400), np.zeros(400))})
