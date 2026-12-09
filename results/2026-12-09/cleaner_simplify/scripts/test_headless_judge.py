"""headless_judge.py 합성 입력 시험."""
from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import headless_judge as hj  # noqa: E402


def _run(seed, layout="v7", **kw):
    r = {"layout": layout, "seed": seed, "kind": "fleet", "t_end": 400.0, "orders_end": 300.0,
         "stalled_at": None, "min_gap": 0.2, "violations_cleaner": 0, "lap_s": 350.0,
         "covered_planned": 0.9, "clean_yield_events": {"CLEAN_HOME": 1, "CLEAN_STUCK": 0}}
    r.update(kw)
    return r


def _write(tmp_path, name, runs):
    p = tmp_path / name
    p.write_text(json.dumps({"runs": [*runs, {"layout": "v7", "seed": 1, "kind": "no_cleaner"}]}))
    return p


def test_keep_passes_with_fewer_homes_and_nothing_worse(tmp_path):
    base = [_run(1), _run(2)]
    test = [_run(1, clean_yield_events={"CLEAN_HOME": 0}), _run(2, orders_end=305.0,
                                                                 clean_yield_events={})]
    assert hj.main(["keep", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "k.json", test))]) == 0


def test_keep_fails_without_fewer_homes(tmp_path):
    base = [_run(1)]
    assert hj.main(["keep", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "k.json", [_run(1)]))]) == 4


def test_keep_fails_on_a_new_stall_or_violation(tmp_path):
    base = [_run(1)]
    for bad in ({"stalled_at": 100.0}, {"violations_cleaner": 1}, {"min_gap": 0.18},
                {"orders_end": None}, {"t_end": 900.0}, {"orders_end": 311.0}):
        test = [_run(1, clean_yield_events={"CLEAN_HOME": 0}, **bad)]
        assert hj.main(["keep", str(_write(tmp_path, "m.json", base)),
                        str(_write(tmp_path, "k.json", test))]) == 4, bad


def test_box_regression_bars(tmp_path):
    base = [_run(1), _run(2)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", [_run(1), _run(2)]))]) == 0
    worse = [_run(1, covered_planned=0.85), _run(2, covered_planned=0.9)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", worse))]) == 4
    stuck = [_run(1, clean_yield_events={"CLEAN_STUCK": 1}), _run(2)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", stuck))]) == 4


def test_unpaired_seeds_are_an_input_error(tmp_path):
    assert hj.main(["keep", str(_write(tmp_path, "m.json", [_run(1)])),
                    str(_write(tmp_path, "k.json", [_run(2)]))]) == 2


def test_main_runs_outside_the_test_seeds_are_not_used(tmp_path):
    base = [_run(1), _run(2, violations_cleaner=5)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", [_run(1)]))]) == 0
