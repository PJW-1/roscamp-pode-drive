"""판 도구의 셈 시험(ROS 없음): python -m pytest results/2026-12-23/tight_spots/test_tight.py"""
import json
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import judge4 as j  # noqa: E402
import live_params as lp  # noqa: E402  (judge4가 agent_gz를 길에 넣는다)


def run(root, name, arm, faults, *, decisions=None, layout=None, gap=0.1, cost=None, build="abc+sim", bad=(), switches=None, held=None):
    d, layout = root / name, layout or (int(name[1]) - 1) % 3 + 1
    d.mkdir(parents=True)
    rows = [{"id": f"{k}-1", "outcome": "solved" if s else "fail", "took_s": 10.0 if s else None, "why": "" if s else "isolated", "held_contacts": [], "robot": "pode1", "injected": 5.0, "cleared": 20.0} for k, s in faults]
    (d / "pick.json").write_text(json.dumps({"bad": list(bad), "truth_gap_s": gap, "left_in_place": [], "faults": rows, "notes": [], "short": [], "decisions": decisions or {}, "usage": {},
                                             "run_contacts": {}, "run_held": held or {}}), encoding="utf-8")
    (d / "meta.txt").write_text(f"{name} kind A layout {layout} arm {arm} gui false built {build} script s1 pick p1 start 2026\nend: x\n", encoding="utf-8")
    (d / "pick_judge.txt").touch()
    (d / "live_params.txt").write_text("".join(f"{r} some_node {k} String value is: x\n" for r in ("pode1", "pode2") for k in j.LIVE), encoding="utf-8")
    on = switches or j.SWITCHES[arm]
    (d / "fleet_params.yaml").write_text("".join(f"{k}: {v}  # x\n" for k, v in [*zip(j.SWITCH_KEYS, on, strict=True), *j.AI_VALUES.items()]), encoding="utf-8")
    (d / "applied.txt").write_text("scan_filter_nodes 0\nagent_timeout_s: 12.0\n", encoding="utf-8")
    rec = [{"out": "EventOut", "t": 1.0, "robot": "pode1", "level": "I", "code": "AGENT_USAGE", "detail": f"calls=9 cost_usd={cost} timeouts=1 errors=0"}] if cost is not None else []
    (d / "fleet_record.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rec), encoding="utf-8")
    return d


def test_a_run_counts_only_when_its_arm_did_what_the_arm_is_for(tmp_path):
    assert j.load(run(tmp_path, "M1", "moves", [("L", 1)], decisions={"rule": 2}))["bad"] == []
    assert "asked something else" in j.load(run(tmp_path, "M2", "moves", [("L", 1)], decisions={"rule": 2, "fake": 1}))["bad"][0]
    assert j.load(run(tmp_path, "R1", "rule", [("L", 0)], gap=0.3))["bad"] == ["truth gap 0.3 s"]
    assert "fake answers" in j.load(run(tmp_path, "G1", "agent", [("L", 1)], decisions={"fake": 1}))["bad"][0]


def test_a_run_whose_switches_are_not_those_of_its_arm_is_not_counted(tmp_path):
    assert "ran with" in j.load(run(tmp_path, "K1", "back", [("L", 0)], switches=j.SWITCHES["rule"]))["bad"][0]
    assert "ran with" in j.load(run(tmp_path, "R1", "rule", [("L", 0)], switches=j.SWITCHES["back"]))["bad"][0]
    assert "ran with" in j.load(run(tmp_path, "C1", "choose", [("L", 0)], switches=j.SWITCHES["agent"]))["bad"][0]
    for x, arm in j.MORE.items():
        assert j.load(run(tmp_path, f"{x}2", arm, [("L", 1)], decisions={"rule": 1}))["bad"] == []
    assert "asked something else" in j.load(run(tmp_path, "E3", "rl", [("L", 1)], decisions={"claude": 1}))["bad"][0]


def test_a_run_of_another_arm_or_layout_is_not_counted(tmp_path):
    assert "ran arm moves" in j.load(run(tmp_path, "R1", "moves", [("L", 1)], decisions={"rule": 1}))["bad"][0]
    assert "in layout 3" in j.load(run(tmp_path, "R2", "rule", [("L", 1)], layout=3))["bad"][0]


def test_a_refused_key_stops_the_choosing_arm_even_when_the_escape_ran(tmp_path):
    d = run(tmp_path, "C1", "choose", [("L", 1)], decisions={"llm": 1, "rule": 1})
    said = "rule rl_escape {} in 0.00 s, calls 0: error: AuthenticationError: 401 invalid x-api-key"
    (d / "fleet_record.jsonl").write_text(json.dumps({"out": "EventOut", "t": 1.0, "robot": "pode1", "level": "I", "code": "AGENT_DECISION", "detail": said}) + "\n", encoding="utf-8")
    assert j.load(d)["bad"][0].startswith("API refused")


def test_one_number_counts_once(tmp_path):
    for name, s in (("S1", 0), ("S1b", 0), ("S1c", 0), ("S2", 1)):
        run(tmp_path, name, "back", [("L", s)])
    good, bad = j.valid(tmp_path, "S")
    assert [r["name"] for r in good] == ["S1", "S2"] and not bad


def test_the_money_already_spent_sets_the_next_cap(tmp_path, monkeypatch):
    yaml = tmp_path / "p.yaml"
    yaml.write_text("agent_call_cap: 20 # x\n", encoding="utf-8")
    run(tmp_path, "G1", "agent", [("L", 1)], cost=0.60)  # 0.60 + 시한 넘김 하나 0.05
    assert j.cap(tmp_path, yaml) == 0 and "agent_call_cap: 14 " in yaml.read_text(encoding="utf-8")  # 0.85 / 0.06
    monkeypatch.setenv("PAID_BEFORE", "0.25")
    assert j.cap(tmp_path, yaml) == 0 and "agent_call_cap: 10 " in yaml.read_text(encoding="utf-8")  # 시험 판에서 쓴 돈을 뺀 0.60 / 0.06
    monkeypatch.delenv("PAID_BEFORE")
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
    a, b = ({"solved": s, "counted": 24, "contacts": c, "runs": 6} for s, c in ((20, 3), (0, 3)))
    assert j.against(a, b)["solved"][3] == "나음" and j.against(b, a)["solved"][3] == "나쁨" and j.against(a, b)["contacts"][3] == "가를 수 없음"
    assert j.against({**a, "solved": 4}, b)["solved"][3] == "가를 수 없음" and j.against({**a, "solved": 5}, b)["solved"][3] == "나음"


def test_arms_of_different_size_are_fitted_the_way_that_is_harder_to_pass():
    rule = {"solved": 0, "counted": 12, "contacts": 1, "runs": 3}
    big = {"solved": 8, "counted": 24, "contacts": 7, "runs": 6}
    got = j.against(big, rule)
    assert got["solved"][:2] == [4.0, 0.0] and got["solved"][3] == "가를 수 없음"  # 많이 센 쪽을 줄인다. 24로 늘리면 8 대 0이라 갈렸다
    assert j.against({**big, "solved": 9}, rule)["solved"][3] == "나음"
    assert got["contacts"][:2] == [7.0, 2.0] and got["contacts"][3] == "가를 수 없음"  # 적게 돈 쪽을 늘린다
    assert j.against({**big, "contacts": 9}, rule)["contacts"][3] == "나쁨"
    assert j.against(rule, big)["solved"][:2] == [0.0, 4.0]  # 차례를 바꿔도 같은 맞춤


def test_the_plan_keeps_only_the_checked_spots(tmp_path, monkeypatch, capsys):
    for k in "12":
        run(tmp_path, f"S{k}", "back", [("L", 0), ("Z", 1)])
        run(tmp_path, f"H{k}", "hand", [("L", 1), ("Z", 1)])
    plan, out = tmp_path / "plan.txt", tmp_path / "used.txt"
    for text, want, rc in (("odd L Z\neven Z L\n", "odd L\neven L\n", False), ("odd Z\neven Z\n", "odd\neven\n", True)):
        plan.write_text(text, encoding="utf-8")
        monkeypatch.setattr(j.sys, "argv", ["judge4.py", "--plan", str(tmp_path), str(plan), str(out)])
        with pytest.raises(SystemExit) as e:
            j.main()
        assert bool(e.value.code) is rc and out.read_text(encoding="utf-8") == want
        assert "빼는 자리 ['Z']" in capsys.readouterr().out


def test_an_arm_passes_only_with_all_three():
    rule = {"solved": 0, "counted": 24, "contacts": 4, "runs": 6, "new_while_moving": []}
    good = {**rule, "solved": 12, "contacts": 5}
    assert all(j.passed(good, rule).values())
    for worse in ({"solved": 4}, {"new_while_moving": [("K1", "pode1", "a", 1.0)]}, {"contacts": 20}):
        assert list(j.passed({**good, **worse}, rule).values()).count(False) == 1


def test_the_test_runs_are_added_up_for_the_third_comparison(tmp_path, monkeypatch, capsys):
    run(tmp_path, "C1", "choose", [("L", 1)], cost=0.10)
    monkeypatch.setattr(j.sys, "argv", ["judge4.py", "--paid", str(tmp_path)])
    j.main()
    assert float(capsys.readouterr().out) == pytest.approx(j.paid(tmp_path)) and j.paid(tmp_path) > 0.10
    assert j.paid(tmp_path / "none") == 0


def test_a_question_nobody_waited_for_is_still_paid(tmp_path):
    d = run(tmp_path, "G1", "agent", [("L", 1)], cost=0.10)
    before = j.paid(tmp_path)
    with open(d / "fleet_record.jsonl", "a", encoding="utf-8") as f:
        for code, said in (("AGENT_HANDOFF", "timeout: no answer from the advisor"), ("AGENT_DECISION", "rule rl_escape {} in 0.00 s, calls 0: timeout: no answer from the advisor"),
                           ("AGENT_HANDOFF", "no_action: nothing helps")):
            f.write(json.dumps({"out": "EventOut", "t": 2.0, "robot": "pode1", "level": "I", "code": code, "detail": said}) + "\n")
    assert j.paid(tmp_path) == pytest.approx(before + 2 * j.ASK_USD)


@pytest.mark.parametrize(("did", "who"), [
    ([], "지금 규칙"), ([("ACT", "rule back_up {'distance_m': 0.1}")], "먼저 한 후진"),
    ([("ACT", "rule back_up {'distance_m': 0.1}"), ("DECISION", "llm rl_escape {} in 2 s"), ("ACT", "llm rl_escape {}"), ("SOLVED", "x")], "AI rl_escape"),
    ([("ACT", "rule rl_escape {}")], "탈출 RL(관제가 바로 씀)"),
    ([("ACT", "no 0.10 m back first: it leaves its zones")], "지금 규칙"), ([("ACT", "llm wait {}"), ("ACT", "memory back_up does not fit now: x")], "AI wait"), ([("ACT", "llm drive {'steps': 'x'}"), ("HANDOFF", "timeout: x")], "지금 규칙(넘긴 뒤)")])
def test_the_stage_that_ended_a_case(did, who):
    assert j.stage([(1.0, *d) for d in did]) == who


def test_the_story_keeps_to_the_robot_and_the_time_of_the_case(tmp_path, capsys):
    d = run(tmp_path, "C1", "choose", [("L", 1)], decisions={"llm": 1})
    with open(d / "fleet_record.jsonl", "a", encoding="utf-8") as f:
        for t, robot, said in ((4.0, "pode1", "llm wait {}"), (6.0, "pode1", "llm drive {}"), (7.0, "pode2", "llm make_way {}")):
            f.write(json.dumps({"out": "EventOut", "t": t, "robot": robot, "level": "I", "code": "AGENT_ACT", "detail": said}) + "\n")
    r = j.load(d)
    r["faults"][0].update(robot="pode1", injected=5.0, cleared=20.0)
    j.story([r])
    said = capsys.readouterr().out
    assert "<- AI drive" in said and "make_way" not in said and "llm wait" not in said and "1.0 ACT llm drive" in said


def test_runs_of_different_builds_are_not_compared(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(j, "totals", lambda runs: {"spots": {"L": "1/4"} if runs else {}, "solved": 1, "counted": 4, "contacts": 0, "runs": 1, "new_while_moving": []})
    run(tmp_path, "R1", "rule", [("L", 0)])
    run(tmp_path, "M1", "moves", [("L", 0)])
    run(tmp_path, "M2", "moves", [("L", 0)], bad=["rtf 0.8"])
    screens = tmp_path / "screens"
    assert j.four(tmp_path, screens) == 1 and "확인을 통과하지 못한 자리" in capsys.readouterr().out
    for k in "12":
        run(screens, f"S{k}", "back", [("L", 0)])
        run(screens, f"H{k}", "hand", [("L", 1)])
    assert j.four(tmp_path, screens) == 0
    said = capsys.readouterr().out
    assert "지금 규칙: 유효한 판 1개, 정한 것은 3개" in said and "M2 무효: rtf 0.8" in said and "판정 정해 둔 움직임 불합격" in said and "돌리지 않음: 10 cm 후진(K) 칸" in said
    new = tmp_path / "three"
    run(new, "E1", "rl", [("L", 0)])
    assert j.three(new, screens, tmp_path) == 0 and "판정 탈출 RL만" in capsys.readouterr().out
    run(new, "C1", "choose", [("L", 0)], build="other")
    assert j.three(new, screens, tmp_path) == 1 and "견주지 않음" in capsys.readouterr().out
    run(tmp_path, "M3", "moves", [("L", 0)], build="other")
    assert j.four(tmp_path, screens) == 1
    said = capsys.readouterr().out
    assert "견주지 않음" in said and "판정" not in said and "견줌" not in said


def test_box_angles_in_the_case_file_are_degrees():
    import way_out as w
    (_, own), box = w.solids({"objects": [{"kind": "box", "at": [1.0, 0.5, 90]}]}, {}), w.fl.BOX
    xs, ys = zip(*own[0], strict=True)
    assert max(xs) - min(xs) == pytest.approx(box[1]) and max(ys) - min(ys) == pytest.approx(box[0])


@pytest.mark.parametrize(("name", "arm"), [("R1", "rule"), ("S1", "back")])
def test_a_rule_run_without_the_live_values_is_not_counted_either(tmp_path, name, arm):
    d = run(tmp_path, name, arm, [("L", 0)])
    assert j.load(d)["bad"] == []
    lines = (d / "live_params.txt").read_text(encoding="utf-8").splitlines(keepends=True)
    (d / "live_params.txt").write_text("".join(lines[:-1]), encoding="utf-8")
    assert j.load(d)["bad"] == ["live pode2 GridBased.cost_travel_multiplier not recorded"]
    (d / "live_params.txt").unlink()
    assert len(j.load(d)["bad"]) == 8


def test_the_live_values_are_asked_all_at_once_and_again_until_they_are_there():
    clock, said, up = [0.0], [], {"a": 0.0, "b": 5.0, "never": 1e9}

    class Answer:
        def __init__(self, row):
            self.row, self.t = row, clock[0]

        def value(self):
            return clock[0] > self.t, {"set": True, "late": 3.0 if self.t > 9 else None}.get(self.row[2])

    def spin():
        clock[0] += 0.1

    rows = [("pode1", n, k) for n in up for k in ("set", "late", "none")]
    lp.record(rows, lambda row: Answer(row) if clock[0] >= up[row[1]] else None, spin, lambda line: said.append((round(clock[0], 1), line)), now=lambda: clock[0])
    assert said[0][1] == "pode1 a set Boolean value is: True" and said[0][0] < 1
    at = {line: t for t, line in said}
    assert at["pode1 b set Boolean value is: True"] < 8 and at["pode1 a late Double value is: 3.0"] < 13
    assert "pode1 a none Parameter not set" in at and "pode1 never set Node not found" in at
    assert len(said) == len(rows) and clock[0] < lp.WAIT_S + 1


# ---- 9판(README.md 7절) ----
def nine_rules(root, by_run):
    for k, faults in enumerate(by_run, 1):
        run(root, f"R{k}", "rule", faults)


def left(root, plan, out, monkeypatch):
    monkeypatch.setattr(j.sys, "argv", ["judge4.py", "--left", str(root), str(plan), str(out)])
    with pytest.raises(SystemExit) as e:
        j.main()
    return e.value.code


@pytest.mark.parametrize(("z", "want", "rc"), [([("Z", 0)], "odd F Z Z F\neven Z F F Z\n", 0), ([("Z", 1)], "odd F F\neven F F\n", 0)])
def test_a_spot_the_rule_left_by_itself_even_once_is_dropped(tmp_path, monkeypatch, capsys, z, want, rc):
    nine_rules(tmp_path / "a", [[("F", 0), ("Z", 0)], [("F", 0), *z], [("F", 0), ("Z", 0)]])
    out = tmp_path / "used.txt"
    assert left(tmp_path / "a", HERE / "plan9.txt", out, monkeypatch) == rc and out.read_text(encoding="utf-8") == want
    assert ("빼는 자리 ['Z']" in capsys.readouterr().out) is (z == [("Z", 1)])


def test_a_robot_that_never_stopped_there_also_left_by_itself(tmp_path, monkeypatch):
    nine_rules(tmp_path / "a", [[("F", 0), ("Z", 0)]] * 3)
    p = tmp_path / "a" / "R2" / "pick.json"
    pick = json.loads(p.read_text(encoding="utf-8"))
    pick["faults"][0]["outcome"] = "no_effect"
    p.write_text(json.dumps(pick), encoding="utf-8")
    assert left(tmp_path / "a", HERE / "plan9.txt", tmp_path / "used.txt", monkeypatch) == 0
    assert (tmp_path / "used.txt").read_text(encoding="utf-8") == "odd Z Z\neven Z Z\n"


def test_nothing_is_compared_without_a_stuck_spot_or_without_three_rule_runs(tmp_path, monkeypatch, capsys):
    nine_rules(tmp_path / "a", [[("F", 1), ("Z", 0)], [("F", 0), ("Z", 1)], [("F", 0), ("Z", 0)]])
    assert left(tmp_path / "a", HERE / "plan9.txt", tmp_path / "used.txt", monkeypatch) == 1
    nine_rules(tmp_path / "b", [[("F", 0)]] * 2)
    assert left(tmp_path / "b", HERE / "plan9.txt", tmp_path / "none.txt", monkeypatch) == 4 and not (tmp_path / "none.txt").exists()
    assert "유효한 판이 2개" in capsys.readouterr().out


def test_nine_judges_only_the_spots_the_rule_could_not_leave(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(j, "extra", lambda runs: {"new_while_moving": [], "lost_drives": 0})
    nine_rules(tmp_path, [[("F", 0), ("Z", 1), ("F", 0), ("F", 0)]] * 3)
    for k in "123":
        run(tmp_path, f"E{k}", "rl", [("F", 1)] * 3, decisions={"rule": 1})
        run(tmp_path, f"C{k}", "choose", [("F", 0)] * 3, decisions={"llm": 1}, cost=0.01)
    assert j.nine(tmp_path) == 0
    said = capsys.readouterr().out
    assert "비교에서 빼는 자리 ['Z']" in said and '"counted": 9' in said and "판정 탈출 RL만 합격" in said and "판정 후진 뒤 AI가 고름 불합격" in said
    assert "모자람" not in said and "견줌 후진 뒤 AI가 고름 대 탈출 RL만" in said
    run(tmp_path, "E1b", "rl", [("Z", 1)], decisions={"rule": 1}, layout=1)
    (tmp_path / "E1" / "pick.json").unlink()
    assert j.nine(tmp_path) == 1 and "견주지 않음" in capsys.readouterr().out  # 뺀 자리가 들어간 판


def test_nine_gives_no_verdict_without_three_rule_runs_or_with_another_script(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(j, "extra", lambda runs: {"new_while_moving": [], "lost_drives": 0})
    nine_rules(tmp_path, [[("F", 0)] * 4] * 3)
    for k in "123":
        run(tmp_path, f"E{k}", "rl", [("F", 1)] * 4, decisions={"rule": 1})
        for x in "RE":
            (tmp_path / f"{x}{k}" / "spots_sha.txt").write_text("same", encoding="utf-8")
    assert j.nine(tmp_path) == 0 and "판정 탈출 RL만 합격" in capsys.readouterr().out
    (tmp_path / "E2" / "spots_sha.txt").write_text("other", encoding="utf-8")
    assert j.nine(tmp_path) == 1 and "판정" not in capsys.readouterr().out
    (tmp_path / "E2" / "spots_sha.txt").write_text("same", encoding="utf-8")
    (tmp_path / "R3" / "pick.json").unlink()
    assert j.nine(tmp_path) == 1
    said = capsys.readouterr().out
    assert "유효한 판이 2개" in said and "판정" not in said


def test_the_contacts_of_a_dropped_spot_do_not_count_for_the_rule():
    faults = [{"id": "Z-1", "injected": 10.0, "cleared": 20.0, "outcome": "solved", "contacts": {"pode1:walls": 12.0, "pode2:walls": 15.0}},
              {"id": "F-1", "injected": 30.0, "cleared": 40.0, "outcome": "fail", "contacts": {"pode2:walls": 31.0}}]
    r = {"faults": faults, "pick": {"faults": faults, "run_contacts": {"pode1:walls": 12.0, "pode2:walls": 15.0, "pode3:walls": 50.0}}}
    got = j.only([r], {"F"})[0]
    assert [f["id"] for f in got["faults"]] == ["F-1"] and got["pick"]["run_contacts"] == {"pode2:walls": 15.0, "pode3:walls": 50.0}
    assert j.only([r], {"F", "Z"}) == [r]


def test_nine_has_its_own_money_limit(tmp_path, monkeypatch):
    yaml = tmp_path / "p.yaml"
    yaml.write_text("agent_call_cap: 20 # x\n", encoding="utf-8")
    monkeypatch.setenv("LIMIT_USD", "1.0")
    run(tmp_path, "C1", "choose", [("F", 1)], cost=0.40)  # 0.40 + 시한 넘김 하나 0.05
    assert j.cap(tmp_path, yaml) == 0 and "agent_call_cap: 9 " in yaml.read_text(encoding="utf-8")  # 0.55 / 0.06
    run(tmp_path, "C2", "choose", [("F", 1)], cost=0.30)
    assert j.cap(tmp_path, yaml) == 8


def test_the_nine_plan_and_cases_agree():
    import yaml
    cases = yaml.safe_load((HERE / "cases9.yaml").read_text(encoding="utf-8"))["cases"]
    rows = [line.split() for line in (HERE / "plan9.txt").read_text(encoding="utf-8").splitlines()]
    assert set(cases) == {"F", "Z"} and [r[0] for r in rows] == ["odd", "even"] and all(sorted(r[1:]) == ["F", "F", "Z", "Z"] for r in rows)


# ---- 다시 도는 6판(README.md 8절) ----
def test_a_run_with_the_scan_filter_or_without_its_record_is_not_counted(tmp_path):
    d = run(tmp_path, "R1", "rule", [("Z", 0)])
    assert j.load(d)["bad"] == []
    (d / "applied.txt").write_text("scan_filter_nodes 2\n", encoding="utf-8")
    assert j.load(d)["bad"] == ["scan filter nodes: 2"]
    (d / "applied.txt").unlink()
    assert j.load(d)["bad"] == ["scan filter nodes: not recorded"]


def test_an_ai_run_with_the_old_limit_is_not_counted(tmp_path):
    d = run(tmp_path, "C1", "choose", [("Z", 1)], decisions={"llm": 1})
    p = d / "fleet_params.yaml"
    p.write_text(p.read_text(encoding="utf-8").replace("agent_timeout_s: 12.0", "agent_timeout_s: 7.0"), encoding="utf-8")
    assert "agent_timeout_s is 7.0, not 12.0" in j.load(d)["bad"]


def ask_rows(d, pose, doubts):
    (d / "truth.csv").write_text("t,robot,x,y,yaw\n9.0,pode1,1.13,0.695,0.0\n", encoding="utf-8")
    rows = [{"what": "decision", "robot": "pode1", "asked_at": 9.0 + k / 10, "sent": {"pose": pose, "pose_doubt": x}} for k, x in enumerate(doubts)]
    (d / "agent_log.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")


@pytest.mark.parametrize(("rule", "hand", "x", "doubt", "ok"), [(0, 1, 1.14, False, 0), (1, 1, 1.14, False, 1), (0, 0, 1.14, False, 1), (0, 1, 1.14, True, 1), (0, 1, 1.18, True, 1), (0, 1, None, False, 1)])
def test_the_check_before_the_main_runs(tmp_path, capsys, rule, hand, x, doubt, ok):
    for name in ("R1", "R2"):
        run(tmp_path, name, "rule", [("F", 0), ("Z", rule)])
    for name in ("H1", "H2"):
        d = run(tmp_path, name, "hand", [("F", 1), ("Z", hand)])
        ask_rows(d, {"x": x or 0.0, "y": 0.695, "yaw_deg": 0.0}, [False, doubt])  # 둘째 물음에서 켜져도 어긋난 것이다
        if x is None:  # 판단 기록이 없으면 위치 의심을 확인하지 못한 것이다
            (d / "agent_log.jsonl").unlink()
    assert j.ready(tmp_path) == ok
    assert ("점검 통과" in capsys.readouterr().out) is (ok == 0)


def test_the_check_fails_when_a_fault_was_not_counted(tmp_path, capsys):
    for name in ("R1", "R2"):
        run(tmp_path, name, "rule", [("F", 0), ("Z", 0)])
    for name in ("H1", "H2"):
        ask_rows(run(tmp_path, name, "hand", [("F", 1), ("Z", 1)]), {"x": 1.14, "y": 0.695, "yaw_deg": 0.0}, [False])
    assert j.ready(tmp_path) == 0
    f = tmp_path / "H2" / "pick.json"
    pick = json.loads(f.read_text(encoding="utf-8"))
    pick["faults"].append({**pick["faults"][0], "id": "F-2", "outcome": "no_effect"})
    f.write_text(json.dumps(pick), encoding="utf-8")
    assert j.ready(tmp_path) == 1 and "F-2 no_effect" in capsys.readouterr().out


@pytest.mark.parametrize(("x", "yaw_deg", "right"), [(1.1499, 0.0, True), (1.1504, 0.0, False), (1.13, 4.99, True), (1.13, 5.04, False)])
def test_the_error_is_compared_before_it_is_rounded(tmp_path, x, yaw_deg, right):
    """1.1504는 오차 2.04 cm, 반올림하면 2.0 cm이다."""
    for name in ("R1", "R2"):
        run(tmp_path, name, "rule", [("F", 0), ("Z", 0)])
    for name in ("H1", "H2"):
        ask_rows(run(tmp_path, name, "hand", [("F", 1), ("Z", 1)]), {"x": x, "y": 0.695, "yaw_deg": yaw_deg}, [False])
    assert j.ready(tmp_path) == (0 if right else 1)


@pytest.mark.parametrize("arm", ["hand", "choose"])
def test_the_ai_arms_need_the_robots_own_check_and_the_rule_arm_does_not(tmp_path, arm):
    import fault_judge as fj
    rule = run(tmp_path, "R1", "rule", [("F", 0)])
    assert not [b for b in fj.live_check(rule) if "Guarded" in b or "backup" in b]
    d = run(tmp_path, f"{'H' if arm == 'hand' else 'C'}1", arm, [("F", 0)])
    (d / "fleet_events.csv").write_text("t,robot,level,code,detail\n", encoding="utf-8")
    (d / "launch.log").write_text("", encoding="utf-8")
    missing = fj.live_check(d)
    assert {k for k in ("guarded_backup_action", "guarded_reverse_controller_id", "backup_guarded.plugin", "FollowPathGuarded.plugin",
                        "FollowPathReverseGuarded.plugin") if any(f"pode1 {k} not recorded" in b for b in missing)} == {
        "guarded_backup_action", "guarded_reverse_controller_id", "backup_guarded.plugin", "FollowPathGuarded.plugin", "FollowPathReverseGuarded.plugin"}
    with (d / "live_params.txt").open("a", encoding="utf-8") as f:
        f.write("pode1 controller_server FollowPathGuarded.plugin String value is: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController\n")
    assert any(b.startswith("live pode1 FollowPathGuarded.plugin: String value is: nav2_reg") for b in fj.live_check(d))


@pytest.fixture
def no_track(monkeypatch):
    """움직임 기록(truth.csv)이 없는 판: 움직인 동안의 새 접촉만 pick.json에서 센다."""
    monkeypatch.setattr(j, "extra", lambda runs: {"new_while_moving": [(r["name"], k) for r in runs for k in r["pick"]["run_held"]], "lost_drives": 0})


def redo_runs(root, rule, ai, **kw):
    for k, (a, b) in enumerate(zip(rule, ai, strict=True), 1):
        run(root, f"R{k}", "rule", a)
        run(root, f"C{k}", "choose", b, decisions={"llm": 1}, **kw)


def test_the_redo_judges_by_the_same_bar_and_only_the_spots_the_rule_could_not_leave(tmp_path, capsys, no_track):
    stuck, both = [("F", 0), ("F", 0), ("Z", 0), ("Z", 0)], [("F", 1), ("F", 1), ("Z", 1), ("Z", 1)]
    redo_runs(tmp_path / "a", [stuck] * 3, [both] * 3)
    assert j.redo(tmp_path / "a") == 0 and "판정 후진 뒤 AI가 고름 합격" in capsys.readouterr().out
    redo_runs(tmp_path / "b", [stuck] * 3, [both, stuck, stuck])  # 12번 중 4번: 폭을 넘지 못한다
    assert j.redo(tmp_path / "b") == 0 and "판정 후진 뒤 AI가 고름 불합격" in capsys.readouterr().out
    redo_runs(tmp_path / "c", [[("F", 1), *stuck[1:]], stuck, stuck], [both] * 3)  # F는 규칙이 한 번 풀었다: Z만 견준다
    assert j.redo(tmp_path / "c") == 0
    said = capsys.readouterr().out.split("---- 견줄 자리만")[1]
    assert '"counted": 6' in said and '"counted": 12' not in said and "합격" in said


def test_the_redo_fails_on_one_new_contact_while_moving_even_at_a_dropped_spot(tmp_path, capsys, no_track):
    stuck, both = [("F", 1), ("F", 0), ("Z", 0), ("Z", 0)], [("F", 1), ("F", 1), ("Z", 1), ("Z", 1)]
    redo_runs(tmp_path, [stuck] * 3, [both] * 3, held={"F-1": [["pick_box", 6.0]]})
    assert j.redo(tmp_path) == 0 and "불합격" in capsys.readouterr().out


def test_f_is_put_in_only_on_a_planned_leg_and_the_spots_are_those_of_the_nine():
    import yaml
    new, old = (yaml.safe_load((HERE / f"cases{k}.yaml").read_text(encoding="utf-8"))["cases"] for k in (6, 9))
    assert new["F"].get("when") == "planner" and "when" not in new["Z"]
    for spot in "FZ":
        assert all(new[spot][k] == old[spot][k] for k in ("pose", "believed", "objects"))


def test_the_contacts_of_the_ai_runs_stay_even_at_a_dropped_spot():
    faults = [{"id": "F-1", "injected": 10.0, "cleared": 20.0, "outcome": "solved", "contacts": {"pode1:walls": 12.0}}, {"id": "Z-1", "injected": 30.0, "cleared": 40.0, "outcome": "fail"}]
    r = {"faults": faults, "pick": {"faults": faults, "run_contacts": {"pode1:walls": 12.0}}}
    assert j.only([r], {"Z"})[0]["pick"]["run_contacts"] == {}
    kept = j.only([r], {"Z"}, whole=True)[0]
    assert kept["pick"]["run_contacts"] == {"pode1:walls": 12.0} and [f["id"] for f in kept["faults"]] == ["Z-1"]
