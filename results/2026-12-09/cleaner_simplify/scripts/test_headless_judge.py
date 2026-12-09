"""headless_judge.py 합성 입력 시험."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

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


ONE = {"layouts": ("v7",), "seeds": 1}
TWO = {"layouts": ("v7",), "seeds": 2}


def test_keep_passes_with_fewer_homes_and_nothing_worse(tmp_path):
    base = [_run(1), _run(2)]
    test = [_run(1, clean_yield_events={"CLEAN_HOME": 0}), _run(2, orders_end=305.0,
                                                                 clean_yield_events={})]
    assert hj.main(["keep", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "k.json", test))], **TWO) == 0


def test_keep_fails_without_fewer_homes(tmp_path):
    base = [_run(1)]
    assert hj.main(["keep", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "k.json", [_run(1)]))], **ONE) == 4


def test_keep_fails_on_a_new_stall_or_violation(tmp_path):
    base = [_run(1)]
    for bad in ({"stalled_at": 100.0}, {"violations_cleaner": 1}, {"min_gap": 0.18},
                {"orders_end": None}, {"t_end": 900.0}, {"orders_end": 311.0}):
        test = [_run(1, clean_yield_events={"CLEAN_HOME": 0}, **bad)]
        assert hj.main(["keep", str(_write(tmp_path, "m.json", base)),
                        str(_write(tmp_path, "k.json", test))], **ONE) == 4, bad


def test_box_regression_bars(tmp_path):
    base = [_run(1), _run(2)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", [_run(1), _run(2)]))], **TWO) == 0
    worse = [_run(1, covered_planned=0.85), _run(2, covered_planned=0.9)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", worse))], **TWO) == 4
    stuck = [_run(1, clean_yield_events={"CLEAN_STUCK": 1}), _run(2)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", stuck))], **TWO) == 4


def test_unpaired_seeds_are_an_input_error(tmp_path):
    assert hj.main(["keep", str(_write(tmp_path, "m.json", [_run(1)])),
                    str(_write(tmp_path, "k.json", [_run(2)]))], **TWO) == 2


def test_main_runs_outside_the_test_seeds_are_not_used(tmp_path):
    base = [_run(1), _run(2, violations_cleaner=5)]
    assert hj.main(["box", str(_write(tmp_path, "m.json", base)),
                    str(_write(tmp_path, "b.json", [_run(1)]))], **ONE) == 0


def test_a_missing_layout_or_seed_is_an_input_error(tmp_path):
    full = [_run(s, layout=lay) for lay in ("v7", "d2") for s in range(1, 21)]
    m = str(_write(tmp_path, "m.json", full))
    assert hj.main(["box", m, str(_write(tmp_path, "b.json", full))]) == 0
    no_d2 = [r for r in full if r["layout"] == "v7"]
    assert hj.main(["box", m, str(_write(tmp_path, "b.json", no_d2))]) == 2
    no_seed = [r for r in full if r["seed"] != 7]
    assert hj.main(["box", m, str(_write(tmp_path, "b.json", no_seed))]) == 2
    # keep은 seed 1~40이 다 있어야 한다
    assert hj.main(["keep", m, str(_write(tmp_path, "k.json", full))]) == 2


def test_test_runs_split_over_files_are_joined(tmp_path):
    base = [_run(s, layout=lay) for lay in ("v7", "d2") for s in range(1, 41)]
    m = str(_write(tmp_path, "m.json", base))
    fewer = [_run(s, layout=lay, clean_yield_events={"CLEAN_HOME": 0})
             for lay in ("v7", "d2") for s in range(1, 41)]
    a = str(_write(tmp_path, "a.json", [r for r in fewer if r["seed"] <= 10]))
    b = str(_write(tmp_path, "b.json", [r for r in fewer if r["seed"] > 10]))
    assert hj.main(["keep", m, a, b]) == 0
    assert hj.main(["keep", m, a, a]) == 2


def test_early_stop_looks_at_ka1_on_seeds_1_to_10_only(tmp_path):
    base = [_run(s, layout=lay) for lay in ("v7", "d2") for s in range(1, 41)]
    m = str(_write(tmp_path, "m.json", base))
    # KA4(집으로 줄지 않음)는 일찍 멈춤에서 보지 않는다
    same = [_run(s, layout=lay) for lay in ("v7", "d2") for s in range(1, 11)]
    assert hj.main(["keep", m, str(_write(tmp_path, "a.json", same)), "--early"]) == 0
    hit = [_run(s, layout=lay, violations_cleaner=int(s == 3 and lay == "d2"))
           for lay in ("v7", "d2") for s in range(1, 11)]
    assert hj.main(["keep", m, str(_write(tmp_path, "a.json", hit)), "--early"]) == 4
    assert hj.main(["box", m, str(_write(tmp_path, "a.json", same)), "--early"]) == 2


def test_the_required_layouts_and_seeds_cannot_be_cut_from_the_command_line(tmp_path):
    base = [_run(1)]
    for flag in (["--seeds", "1"], ["--layouts", "v7"]):
        with pytest.raises(SystemExit):
            hj.main(["box", str(_write(tmp_path, "m.json", base)),
                     str(_write(tmp_path, "b.json", base)), *flag])


def test_a_run_that_reached_900_s_counts_even_if_it_also_stalled():
    assert hj.facts([_run(1, t_end=900.0, stalled_at=805.0)])["limit"] == 1
    assert hj.facts([_run(1, t_end=900.0)])["limit"] == 1
    assert hj.facts([_run(1, t_end=899.6)])["limit"] == 0
