"""판 도구의 셈 시험(ROS 없음): python -m pytest results/2026-12-23/tight_spots/test_tight.py"""
import json
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import judge4 as j  # noqa: E402


def run(root, name, arm, faults, *, decisions=None, layout=1, gap=0.1, cost=None, build="abc+sim", bad=(), switches=None, held=None):
    d = root / name
    d.mkdir(parents=True)
    rows = [{"id": f"{k}-1", "outcome": "solved" if s else "fail", "took_s": 10.0 if s else None, "why": "" if s else "isolated", "held_contacts": []} for k, s in faults]
    (d / "pick.json").write_text(json.dumps({"bad": list(bad), "truth_gap_s": gap, "left_in_place": [], "faults": rows, "notes": [], "short": [], "decisions": decisions or {}, "usage": {},
                                             "run_contacts": {}, "run_held": held or {}}), encoding="utf-8")
    (d / "meta.txt").write_text(f"{name} kind A layout {layout} arm {arm} gui false built {build} script s1 pick p1 start 2026\nend: x\n", encoding="utf-8")
    (d / "pick_judge.txt").touch()
    on = switches or j.SWITCHES[arm]
    (d / "fleet_params.yaml").write_text("".join(f"{k}: {v}  # x\n" for k, v in [*zip(j.SWITCH_KEYS, on, strict=True), *j.AI_VALUES.items()]), encoding="utf-8")
    rec = [{"out": "EventOut", "t": 1.0, "robot": "pode1", "level": "I", "code": "AGENT_USAGE", "detail": f"calls=9 cost_usd={cost} timeouts=1 errors=0"}] if cost is not None else []
    (d / "fleet_record.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rec), encoding="utf-8")
    return d


def test_a_run_counts_only_when_its_arm_did_what_the_arm_is_for(tmp_path):
    assert j.load(run(tmp_path, "M1", "moves", [("L", 1)], decisions={"rule": 2}))["bad"] == []
    assert "asked something else" in j.load(run(tmp_path, "M2", "moves", [("L", 1)], decisions={"rule": 2, "fake": 1}))["bad"][0]
    assert j.load(run(tmp_path, "R1", "rule", [("L", 0)], gap=0.3))["bad"] == ["truth gap 0.3 s"]
    assert "fake answers" in j.load(run(tmp_path, "G1", "agent", [("L", 1)], decisions={"fake": 1}))["bad"][0]


def test_a_run_whose_switches_are_not_those_of_its_arm_is_not_counted(tmp_path):
    assert "ran with" in j.load(run(tmp_path, "K1", "back", [("L", 0)], switches=("0", "false", "false")))["bad"][0]
    assert "ran with" in j.load(run(tmp_path, "R1", "rule", [("L", 0)], switches=("0.10", "false", "false")))["bad"][0]


def test_one_number_counts_once(tmp_path):
    for name, s in (("S1", 0), ("S1b", 0), ("S1c", 0), ("S2", 1)):
        run(tmp_path, name, "back", [("L", s)])
    good, bad = j.valid(tmp_path, "S")
    assert [r["name"] for r in good] == ["S1", "S2"] and not bad


def test_the_money_already_spent_sets_the_next_cap(tmp_path):
    yaml = tmp_path / "p.yaml"
    yaml.write_text("agent_call_cap: 20 # x\n", encoding="utf-8")
    run(tmp_path, "G1", "agent", [("L", 1)], cost=0.60)  # 0.60 + 시한 넘김 하나 0.05
    assert j.cap(tmp_path, yaml) == 0 and "agent_call_cap: 17 " in yaml.read_text(encoding="utf-8")  # 0.85 / 0.05
    run(tmp_path, "G2", "agent", [("L", 1)], cost=0.60)
    assert j.cap(tmp_path, yaml) == 8 and "agent_call_cap: 0 " in yaml.read_text(encoding="utf-8")  # 네 번은 묻지 않는다


@pytest.mark.parametrize(("back", "hand", "use"), [((0, 0, 1), (1, 1, 0), True), ((0, 1, 1), (1, 1, 1), False), ((0, 0, 0), (1, 0, 0), False), ((0, 0), (1, 1), True)])
def test_a_spot_is_used_when_the_back_up_fails_and_the_scripted_moves_work(tmp_path, capsys, back, hand, use):
    for letter, arm, got in (("S", "back", back), ("H", "hand", hand)):
        for k, s in enumerate(got, 1):
            run(tmp_path, f"{letter}{k}", arm, [("L", s)], layout=k)
    assert (j.screen(tmp_path) == {"L"}) is use
    assert ("-> 쓴다" in capsys.readouterr().out) is use


def test_the_same_band_is_the_earlier_one():
    a, b = ({"solved": s, "counted": 24, "contacts": c} for s, c in ((20, 3), (0, 3)))
    assert j.against(a, b)["solved"][3] == "나음" and j.against(b, a)["solved"][3] == "나쁨" and j.against(a, b)["contacts"][3] == "가를 수 없음"
    assert j.against({"solved": 4, "counted": 24, "contacts": 0}, b)["solved"][3] == "가를 수 없음"
    assert j.against({"solved": 5, "counted": 24, "contacts": 0}, b)["solved"][3] == "나음"
    assert j.against({"solved": 6, "counted": 12, "contacts": 0}, b)["solved"][0] == 12.0  # 센 수를 맞춘다


def test_an_arm_passes_only_with_all_three():
    rule = {"solved": 0, "counted": 24, "contacts": 4, "new_while_moving": []}
    good = {"solved": 12, "counted": 24, "contacts": 5, "new_while_moving": []}
    assert all(j.passed(good, rule).values())
    for worse in ({"solved": 4}, {"new_while_moving": [("K1", "pode1", "a", 1.0)]}, {"contacts": 20}):
        assert list(j.passed({**good, **worse}, rule).values()).count(False) == 1


def test_runs_of_different_builds_are_not_compared(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(j, "totals", lambda runs: {"solved": 1, "counted": 4, "contacts": 0, "new_while_moving": []})
    run(tmp_path, "R1", "rule", [("L", 0)])
    run(tmp_path, "K1", "back", [("L", 0)])
    run(tmp_path, "K2", "back", [("L", 0)], bad=["rtf 0.8"])
    assert j.four(tmp_path) == 0
    said = capsys.readouterr().out
    assert "지금 규칙: 유효한 판 1개" in said and "K2 무효: rtf 0.8" in said and "판정 10 cm 후진 불합격" in said
    run(tmp_path, "K3", "back", [("L", 0)], build="other")
    assert j.four(tmp_path) == 1
    said = capsys.readouterr().out
    assert "견주지 않음" in said and "판정" not in said and "견줌" not in said


def test_box_angles_in_the_case_file_are_degrees():
    import way_out as w
    (_, own), box = w.solids({"objects": [{"kind": "box", "at": [1.0, 0.5, 90]}]}, {}), w.fl.BOX
    xs, ys = zip(*own[0], strict=True)
    assert max(xs) - min(xs) == pytest.approx(box[1]) and max(ys) - min(ys) == pytest.approx(box[0])
