"""judge.py 시험: 손으로 만든 결과의 판정."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge as J  # noqa: E402

N = 2000


def run(person=0.0, wall=0.0, late=0.0, scene=0):
    def share(p, lo):
        x = np.zeros(N)
        x[lo : lo + round(p * N)] = 1
        return x

    a, b, c = share(person, 0), share(wall, 1000), share(late, 1500)
    return {"person": a, "wall": b, "timeout": c, "robot": np.zeros(N), "success": 1 - a - b - c, "len": np.ones(N),
            "react": np.ones(N), "help": np.zeros(N), "scene": np.arange(N) + scene}


def data(**table):
    out = {}
    for c in J.CELLS:
        for s in (11, 12):
            out[c, "none", s], out[c, "stop3", s] = run(0.8), run(0.3)
            out[c, "table", s] = run(**{"person": 0.05, **table})
    return out


def ok(d):
    return {r: all(x[-1] for x in rows) for r, rows in J.verdict(d, (11, 12)).items()}


def test_each_condition_can_fail_and_robots_are_judged_apart():
    assert ok(data()) == {"carry": True, "clean": True}
    assert ok(data(person=0.095)) == {"carry": False, "clean": False}  # 2 SE 를 더하면 10 % 를 넘는다
    assert ok(data(late=0.12)) == {"carry": False, "clean": False}
    assert ok(data(wall=0.02)) == {"carry": False, "clean": False}
    d = data()
    d["clean_xcross", "table", 12] = run(0.5)
    assert ok(d) == {"carry": True, "clean": False}
    d = data()
    d["carry_demo1b", "table", 11] = run(0.35)
    assert ok(d) == {"carry": False, "clean": True}


def test_the_same_scenes_are_compared_in_pairs():
    a, b = run(0.05), run(0.30)
    d, se = J.diff(a, b, "person")
    assert abs(d + 0.25) < 1e-9 and se < J.diff(run(0.05, scene=1), b, "person")[1]
