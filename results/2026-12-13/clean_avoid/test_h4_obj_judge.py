"""h4_obj_judge.py 시험(ROS 없이, 만든 자료). python3 -m pytest -q test_h4_obj_judge.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ca_judge as cj  # noqa: E402
import ca_scenes as cs  # noqa: E402
import h4_obj_judge as hj  # noqa: E402
import test_ca_judge as t  # noqa: E402 - 참 자세 · 사건 · mover를 만드는 도우미


def no_end(mov):
    """H4 실행기는 summary.json으로 끝나 mover의 end 기록이 없다."""
    return [r for r in mov if r.get("ev") != "end"]


def facts(scene, seq, ev, mov=None, **kw):
    obj = cs.SCENES[scene].objects[0]
    kw.setdefault("keepout", t.FarKeepout())
    return cj.facts_of(scene, seq, ev, t.pairs(seq), no_end(t.mover(obj)) if mov is None else mov,
                       end_why=None, lines=t.lines(), solid_gap=None, **kw)


def test_a_good_run_without_a_mover_end_record_passes():
    seq, ev = t.s1_run()
    j = hj.judge(facts("s1", seq, ev))
    assert j["verdict"] == "pass", j
    assert set(j["items"]) == set(hj.ITEMS)
    assert cj.exit_code(j["verdict"]) == 0


def test_contact_fails_a_and_b():
    seq, ev = t.s1_run(contact=True)
    j = hj.judge(facts("s1", seq, ev))
    assert j["items"]["a_object_contact_0"] is False and j["items"]["b_stop_before"] is False
    assert j["verdict"] == "fail" and cj.exit_code(j["verdict"]) == 4


def test_no_stop_event_fails_b():
    seq, ev = t.s1_run()
    ev = [e for e in ev if e[1] != "CLEAN_AVOID_STOP"]
    assert hj.judge(facts("s1", seq, ev))["items"]["b_stop_before"] is False


def test_no_laps_end_fails_e():
    seq, ev = t.s1_run()
    ev = [e for e in ev if e[1] != "CLEAN_LAPS_END"]
    assert hj.judge(facts("s1", seq, ev))["items"]["e_laps_end"] is False


def test_a_body_in_a_keepout_fails_i():
    class In:
        rects, extra = [(0.0, 0.0, 9.0, 9.0)], frozenset()

        def __call__(self, x, y, yaw):
            return [0.0]
    seq, ev = t.s1_run()
    assert hj.judge(facts("s1", seq, ev, keepout=In()))["items"]["i_keepout_body_0"] is False


def test_unplaced_or_misplaced_object_and_low_rtf_are_invalid():
    seq, ev = t.s1_run()
    obj = cs.SCENES["s1"].objects[0]
    j = hj.judge(facts("s1", seq, ev, mov=[]))
    assert j["verdict"] == "invalid" and "not placed" in j["why"][0]
    j = hj.judge(facts("s1", seq, ev, mov=no_end(t.mover(obj, dx=0.05))))
    assert j["verdict"] == "invalid" and "pose" in j["why"][0]
    f = facts("s1", seq, ev)
    f["rtf"] = 0.5
    assert hj.judge(f)["verdict"] == "invalid" and cj.exit_code("invalid") == 5


def test_a_truth_hole_after_placement_is_undetermined():
    seq, ev = t.s1_run()
    late = [s for s in seq if s[0] >= 2.0]  # 놓은 때 1.0 s, 첫 표본 2.0 s
    j = hj.judge(facts("s1", late, ev))
    assert j["items"]["a_object_contact_0"] is None and j["verdict"] == "undetermined"


def test_main_reports_a_tool_error_without_a_bag_or_mover(tmp_path):
    run = tmp_path / "1_on"
    run.mkdir()
    assert hj.main([str(run), "--scene", "s2", "--json", str(tmp_path / "j.json")]) == 5
    out = json.loads((tmp_path / "j.json").read_text(encoding="utf-8"))
    assert out["verdict"] == "tool_error" and "no bag" in out["why"][0]
    (run / "bag").mkdir()
    assert hj.main([str(run), "--scene", "s2"]) == 5


def test_a_mover_record_after_the_last_bag_sample_extends_the_run_end():
    # bag이 먼저 끊기고 mover 기록이 더 이어지면 그 사이 참 자세 구멍으로 a · i를 판정하지 못해야 한다
    seq, ev = t.s1_run()
    obj = cs.SCENES["s1"].objects[0]
    t_last = seq[-1][0]
    mov = no_end(t.mover(obj)) + [{"t": t_last + 5.0, "ev": "event", "code": "CLEAN_LAP_DONE"}]
    f = facts("s1", seq, ev, mov=mov)
    assert hj.judge(f)["verdict"] == "pass"  # facts_of만으로는 구멍을 못 본다
    f = hj.with_mover_end(f, seq, ev, mov, t.FarKeepout())
    assert f["truth_window"][1] == t_last + 5.0 and f["truth_max_gap"] >= 5.0 - 1e-9
    j = hj.judge(f)
    assert j["items"]["a_object_contact_0"] is None and j["items"]["i_keepout_body_0"] is None
    assert j["verdict"] == "undetermined"


def test_mover_records_inside_the_run_change_nothing():
    seq, ev = t.s1_run()
    obj = cs.SCENES["s1"].objects[0]
    f = facts("s1", seq, ev)
    before = dict(f)
    f = hj.with_mover_end(f, seq, ev, no_end(t.mover(obj)), t.FarKeepout())
    assert f["truth_window"] == before["truth_window"] and hj.judge(f)["verdict"] == "pass"
