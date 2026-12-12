"""b_judge.py: python3 -m pytest -q b2140/test_b_judge.py (no ROS)."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import b_judge as bj  # noqa: E402


def raw(reasons=(), und=None, no_source=0):
    rec = {"dock": {"docked": {"WORK": 8, "OUTBOUND": 8}, "dock_front": {}, "no_source": no_source}}
    return {"reasons": list(reasons), "undetermined": und, "record": rec}


EVENTS_HEAD = "time_s,level,source,code,detail\n"
DOCKED_ROW = "10.0,INFO,pode1,DOCKED,at WORK: x -1.0 cm\n"


def run_dir(tmp_path, diff_line=bj.DF0_DIFF_LINE, events=EVENTS_HEAD + DOCKED_ROW):
    d = tmp_path / "run1"
    d.mkdir()
    if diff_line is not None:
        (d / "params_check.txt").write_text(diff_line + "\n", encoding="utf-8")
    if events is not None:
        (d / "events.csv").write_text(events, encoding="utf-8")
    return d


def test_df0_drops_only_d1(tmp_path):
    out = bj.judge_run("r5df0", raw(["dock:D1"]), run_dir(tmp_path))
    assert out["verdict"] == "PASS" and out["reasons"] == [] and out["record"]["d1_raw"] is False


def test_df0_keeps_other_failures(tmp_path):
    out = bj.judge_run("r5df0", raw(["dock:D1", "dock:D3", "g4:orders"]), run_dir(tmp_path))
    assert out["verdict"] == "FAIL" and out["reasons"] == ["dock:D3", "g4:orders"]


def test_df0_fails_when_a_front_spot_was_used(tmp_path):
    ev = EVENTS_HEAD + "9.0,INFO,pode1,DOCK_FRONT,at W_F: dock W\n" + DOCKED_ROW
    out = bj.judge_run("r5df0", raw(["dock:D1"]), run_dir(tmp_path, events=ev))
    assert out["verdict"] == "FAIL" and out["reasons"] == ["df0:dock_front_event_seen"]


def test_df0_counts_a_front_event_without_a_source(tmp_path):
    ev = EVENTS_HEAD + "9.0,INFO,,DOCK_FRONT,at W_F: dock W\n" + DOCKED_ROW
    out = bj.judge_run("r5df0", raw(["dock:D1"], no_source=1), run_dir(tmp_path, events=ev))
    assert out["verdict"] == "FAIL"
    assert out["reasons"] == ["df0:dock_event_without_source", "df0:dock_front_event_seen"]


def test_df0_keeps_the_source_part_of_d1(tmp_path):
    out = bj.judge_run("r5df0", raw(["dock:D1"], no_source=2), run_dir(tmp_path))
    assert out["verdict"] == "FAIL" and out["reasons"] == ["df0:dock_event_without_source"]


def test_df0_undetermined_without_events(tmp_path):
    out = bj.judge_run("r5df0", raw(["dock:D1"]), run_dir(tmp_path, events=None))
    assert out["verdict"] == "UNDETERMINED"


def test_df0_undetermined_without_the_params_check(tmp_path):
    out = bj.judge_run("r5df0", raw(["dock:D1"]), run_dir(tmp_path, diff_line=None))
    assert out["verdict"] == "UNDETERMINED"


def test_df0_undetermined_when_the_copy_changed_more(tmp_path):
    line = "params diff {'dock_front': (True, False), 'clean_max_laps': (0, 1)}"
    out = bj.judge_run("r5df0", raw(), run_dir(tmp_path, diff_line=line))
    assert out["verdict"] == "UNDETERMINED"


def test_df0_undetermined_without_the_source_count(tmp_path):
    r = raw()
    del r["record"]["dock"]["no_source"]
    assert bj.judge_run("r5df0", r, run_dir(tmp_path))["verdict"] == "UNDETERMINED"


def test_default_and_pk0_keep_d1(tmp_path):
    d = run_dir(tmp_path)
    assert bj.judge_run("r5def", raw(["dock:D1"]), d)["verdict"] == "FAIL"
    assert bj.judge_run("r6pk0", raw(["dock:D1"]), d)["verdict"] == "FAIL"
    assert bj.judge_run("r6pk0", raw(), d)["verdict"] == "PASS"


def test_raw_undetermined_wins(tmp_path):
    out = bj.judge_run("r6pk0", raw(["h4:clean_stuck"], und="no DONE"), run_dir(tmp_path))
    assert out["verdict"] == "UNDETERMINED"


def test_scene_rules():
    p, f, u = {"verdict": "PASS"}, {"verdict": "FAIL"}, {"verdict": "UNDETERMINED"}
    assert bj.scene_of([p, p]) == "PASS"
    assert bj.scene_of([p, f]) == "FAIL"
    assert bj.scene_of([u, f]) == "FAIL"
    assert bj.scene_of([p, u]) == "UNDETERMINED"
    assert bj.scene_of([p, None]) == "UNDETERMINED"


def write(root, v, i, verdict):
    (root / f"{v}_run{i}.json").write_text(json.dumps({"verdict": verdict, "reasons": []}), encoding="utf-8")


def test_final_e_line_needs_both_real_setting_scenes(tmp_path):
    for v in bj.VARIANTS:
        for i in bj.RUNS:
            write(tmp_path, v, i, "PASS")
    assert bj.final(tmp_path)["e_b_part_pass"] is True
    assert bj.main(["final", str(tmp_path)]) == 0
    write(tmp_path, "r6pk0", 2, "FAIL")
    assert bj.final(tmp_path)["e_b_part_pass"] is False
    assert bj.main(["final", str(tmp_path)]) == 4
    write(tmp_path, "r6pk0", 2, "PASS")
    write(tmp_path, "r5def", 2, "FAIL")          # the sim-default scene does not decide E
    assert bj.final(tmp_path)["e_b_part_pass"] is True
    (tmp_path / "r5df0_run1.json").unlink()
    assert bj.final(tmp_path)["scenes"]["r5df0"]["verdict"] == "UNDETERMINED"
    assert bj.final(tmp_path)["e_b_part_pass"] is False
