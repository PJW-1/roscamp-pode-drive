"""에이전트 복구 고장 장면(agent_scenes.py)과 두 시험 도구(tools/agent_recovery/llm_judge.py, headless_batch.py).

장면 만들기는 시스템 python에서, Advisor(strands · mcp)가 드는 것은 venv에서만 돈다.
"""
import importlib.util
import math
import sys
from pathlib import Path

import agent_scenes as S
import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import prompts
from fleet_core.agent_recovery.view import FrozenGateway
from fleet_core.common.commands import RelocalizeCmd

TOOLS = Path(__file__).resolve().parents[3] / "tools/agent_recovery"
HAS_AGENT = all(importlib.util.find_spec(n) for n in ("strands", "mcp"))
needs_agent = pytest.mark.skipif(not HAS_AGENT, reason="strands · mcp are not installed")


def _tool(name):
    if str(TOOLS) not in sys.path:
        sys.path.insert(0, str(TOOLS))
    return __import__(name)


@pytest.fixture(scope="module")
def caught():
    return {name: S.capture(name) for name in S.NAMES}


# ---- 장면이 뜻한 대로 막히나 ----

def test_every_transport_scene_reaches_one_trigger_for_pode1(caught):
    for name in S.NAMES:
        built, frame, snap = caught[name]
        if name == "F3":
            continue
        assert frame is not None and snap["robot"] == "pode1", name
        assert len(S.triggers(built.world, "pode1")) == 1, name
        assert built.world.now < S.TRIGGER_LIMIT_S, name


def test_f1_stops_inside_a_keepout_area_off_the_lanes_and_is_taken_as_still(caught):
    _, frame, snap = caught["F1"]
    assert snap["trigger"] == C.STILL and snap["zone"] == "HALL"
    assert snap["in_keepout"] and snap["keepout_exit"] is not None
    assert snap["blockers"][0]["kind"] == "keepout"


def test_f2_a_box_in_the_hall_is_reported_as_an_object_with_room_around(caught):
    _, _, snap = caught["F2"]
    assert snap["trigger"] == C.BLOCKED_NOW and snap["zone"] == "HALL"
    assert snap["blockers"][0]["kind"] == "object" and snap["free_points"]
    assert not snap["pose_doubt"]


def test_f3_the_cleaner_is_never_taken_and_its_rules_meet_the_box(caught):
    built, frame, _ = caught["F3"]
    world = built.world
    assert frame is None and not S.triggers(world, "pode3")
    assert any(t.kind == "object" for t in world.things), "the box was dropped on the cleaner's line"
    codes = set(world.codes("pode3"))
    assert "BLOCKED_WAIT" in codes and ({"CLEAN_LINE_DEFERRED", "CLEAN_DETOUR_FAILED"} & codes)


def test_f4_a_pose_off_by_25_mm_fails_the_plan_and_relocalize_clears_it(caught):
    built, frame, snap = caught["F4"]
    assert snap["trigger"] == C.PLAN_FAIL and snap["failure"] == "NAV_ABORTED"
    assert snap["pose_doubt"]
    world = built.world
    bot = world.bots["pode1"]
    assert math.isclose(snap["pose"]["y"] - bot.y, 0.025, abs_tol=1e-3)
    world._apply(RelocalizeCmd("pode1"))
    assert not world.start_occupied(bot)


def test_f5_the_express_lane_is_fully_blocked(caught):
    _, _, snap = caught["F5"]
    assert snap["trigger"] == C.BLOCKED_NOW and snap["zone"] == "EXPRESS"
    assert snap["blockers"][0]["kind"] == "object" and not snap["free_points"]


def test_f6_a_box_behind_leaves_less_than_five_cm(caught):
    built, frame, snap = caught["F6"]
    world, bot = built.world, built.world.bots["pode1"]
    behind = [t for t in world.things if t.x < bot.x]
    assert behind and bot.x - S.BODY_M - (behind[0].x + behind[0].r) < 0.05
    # 관제 상태는 뒤 상자를 모른다(금지 구역 안 치명 칸을 빼고 본다): 이 장면이 보여 주려는 빈틈
    assert snap["clearance_m"]["back"] > 0.5
    assert FrozenGateway(frame).back_up("pode1", 0.10).ok


def test_f7_a_faulted_robot_ahead_cannot_be_asked_to_make_way(caught):
    _, frame, snap = caught["F7"]
    assert snap["blockers"][0] == {**snap["blockers"][0], "kind": "robot", "robot": "pode2"}
    assert FrozenGateway(frame).make_way("pode1", "pode2").status == C.REJECTED


def test_p1_people_passing_and_p2_a_person_standing(caught):
    _, _, p1 = caught["P1"]
    _, _, p2 = caught["P2"]
    assert p1["blockers"][0]["kind"] == "person" and p1["blockers"][0]["moving"] is True
    walking = [p for p in p1["people"] if p["valid"] and p["in_way_now"]]
    assert walking and all(p["speed"] >= 0.2 and not p["in_way_2s"] for p in walking[:1])
    assert p2["blockers"][0]["moving"] is False
    standing = p2["people"][0]
    assert standing["valid"] and standing["speed"] == 0.0 and standing["in_way_now"]


def test_people_walk_around_a_standing_robot():
    built = S.build("P1", S.on(agent_recovery=False))
    built.world.run(40.0)
    people = [t for t in built.world.things if t.kind == "person"]
    assert people and built.world.min_gap >= 0.0


def test_f6_and_f7_are_not_among_the_known_situations_in_the_prompt():
    known = prompts.SYSTEM_PROMPT.split("Known situations", 1)[1]
    items = [line for line in known.splitlines() if line[:2] in {f"{k}." for k in range(1, 10)}]
    assert len(items) == 5
    text = " ".join(items).lower()
    assert "behind" not in text and "robot" not in text  # 앞뒤 상자(F6) · 앞에 선 로봇(F7)은 없다


# ---- 도구의 순수한 부분 ----

def _names(items):
    return {i if isinstance(i, str) else i["tool"] for i in items}


def test_judge_labels_parse_and_cover_every_asked_scene():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    assert set(labels["scenes"]) == set(S.NAMES) - {"F3"}
    for scene, lab in labels["scenes"].items():
        for name in judge.CLASSES:
            assert _names(lab[name]) <= set(C.TOOLS) | {judge.HANDOFF}, scene
    assert judge.classify("detour", labels["scenes"]["F5"]) == "good"
    assert judge.classify("wait", labels["scenes"]["P2"]) == "bad"
    assert judge.classify("relocalize", labels["scenes"]["F1"]) == "other"
    assert judge.answer_of({"tool": None, "handoff": C.TIMEOUT}) == C.TIMEOUT
    assert judge.answer_of({"tool": None, "handoff": C.NO_ACTION}) == judge.HANDOFF


def test_judge_labels_can_ask_for_the_point_not_only_the_tool(caught):
    judge = _tool("llm_judge")
    f1 = judge.load_labels()["scenes"]["F1"]
    snap = caught["F1"][2]
    exit_ = snap["keepout_exit"]
    near = {"x": exit_["x"] + 0.03, "y": exit_["y"]}
    far = snap["free_points"][0]
    assert judge.classify("move_to", f1, near, snap) == "good"
    assert judge.classify("move_to", f1, {"x": far["x"], "y": far["y"]}, snap) == "acceptable"
    assert judge.classify("move_to", f1, None, snap) == "acceptable"  # 값을 모르면 점 조건은 맞지 않는다


def test_f6_is_left_out_of_scoring_while_its_snapshot_equals_f5(caught):
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    snaps = {name: caught[name][2] for name in ("F5", "F6")}
    same = snaps["F5"] == snaps["F6"]
    out = judge.exclusions(snaps, labels)
    if same:
        assert out == {"F6": "판정 제외 (모델 입력이 F5와 같음)"}
    else:  # 관제가 급행 위 상자를 보게 되면 F6 판정이 저절로 돌아온다
        assert "F6" not in out
    recs = [{"scene": "F6", "answer": "back_up", "args": {"distance_m": 0.06}, "latency_s": 1.0, "rejected": [],
             "calls": 1, "cost_usd": 0.0}]
    row = judge.summarize(recs, labels, fake=False, snaps=snaps)["F6"]
    if same:
        assert row["pass"] is None and row["excluded"] and row["bad"] == 0
    else:
        assert row["bad"] == 1 and not row["excluded"]


def test_judge_summary_counts_and_leaves_fake_runs_unjudged():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    recs = [{"scene": "P1", "answer": a, "args": {}, "latency_s": lat, "rejected": [], "calls": 1, "cost_usd": 0.0}
            for a, lat in (("wait", 1.0), ("wait", 2.0), ("wait", 1.0), ("wait", 4.0), ("detour", 1.0))]
    real = judge.summarize(recs, labels, fake=False)["P1"]
    assert (real["good"], real["bad"], real["ok_share"], real["pass"]) == (4, 1, 0.8, False)
    assert judge.summarize(recs, labels, fake=True)["P1"]["pass"] is None


def test_the_in_time_bar_is_five_seconds_whatever_the_ask_deadline():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    recs = [{"scene": "P1", "answer": "wait", "args": {}, "latency_s": 6.0, "rejected": [], "calls": 1,
             "cost_usd": 0.0}]
    assert judge.IN_TIME_S == 5.0
    assert judge.summarize(recs, labels, fake=False)["P1"]["in_time_share"] == 0.0


def test_the_labels_file_state_is_checked(tmp_path):
    judge = _tool("llm_judge")
    state = judge.labels_state(judge.LABELS_MD)
    assert len(state["sha256"]) == 64 and state["dirty"] is False  # 커밋된 기준
    loose = tmp_path / "labels.md"
    loose.write_text("```json\n{}\n```\n", encoding="utf-8")
    assert judge.labels_state(loose)["dirty"] is not False  # 저장소 밖 · 커밋 안 됨은 깨끗하다고 하지 않는다


# ---- 묶음: 근접 정지 · F3 · 시간 기준 ----

def _batch_args():
    import argparse
    return argparse.Namespace(real=False, model="fake", timeout=5.0)


def test_a_step_the_world_refuses_is_counted_by_whose_goal_it_was():
    from test_agent_watch import give
    built = S.build("F6", S.on())
    world = built.world
    give(world, [(C.BACK_UP, {"distance_m": 0.15})] * 3)
    assert world.run_until(lambda: "AGENT_ACT" in world.codes("pode1"), 60.0)
    world.run(5.0)
    # 관제는 뒤 상자를 몰라 0.15 m 후진을 받아들였고, 세계가 상자 앞에서 걸음을 막았다
    assert world.near_stops[("agent", "thing")] > 0
    assert world.near_stops[("rule", "thing")] > 0  # 처음 앞 상자 앞에서 선 걸음


def test_batch_reports_near_stops_and_times_both_modes_from_scene_start(tmp_path):
    batch = _tool("headless_batch")
    rec = batch.run_one("P1", "rule", 0, "", _batch_args(), str(tmp_path))
    assert rec["solved"] and rec["time_to_solve_s"] == rec["t_done_s"]
    assert set(rec["near_stops"]) == {"agent", "rule"} and rec["near_stops"]["rule"] > 0


def test_f3_is_solved_only_when_the_blocked_line_is_cleaned(tmp_path):
    batch = _tool("headless_batch")
    rec = batch.run_one("F3", "rule", 0, "", _batch_args(), str(tmp_path))
    line = rec["blocked_line"]
    assert line is not None
    assert rec["solved"] == (line in rec["cleaner_lines_done"])
    if not rec["solved"]:
        assert rec["result"] in ("skipped", "not cleaned")
        if line in rec["cleaner_lines_skipped"]:
            assert rec["result"] == "skipped"


def test_f3_result_needs_the_blocked_line_itself():
    batch = _tool("headless_batch")
    assert batch.f3_result(3, [1, 2], [], 0) == ("not cleaned", False)  # 다른 줄만 청소함
    assert batch.f3_result(3, [1, 2], [3], 0) == ("skipped", False)
    assert batch.f3_result(3, [1, 3], [], 0) == ("cleaned", True)
    assert batch.f3_result(3, [3], [], 1) == ("cleaned", False)  # 에이전트를 불렀으면 이 장면의 뜻과 다르다
    assert batch.f3_result(None, [1], [], 0) == ("not cleaned", False)


def test_exclusion_follows_whether_the_two_snapshots_are_equal():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    same = {"F5": {"clearance_m": {"back": 0.7}}, "F6": {"clearance_m": {"back": 0.7}}}
    differ = {"F5": {"clearance_m": {"back": 0.7}}, "F6": {"clearance_m": {"back": 0.03}}}
    assert judge.exclusions(same, labels) == {"F6": "판정 제외 (모델 입력이 F5와 같음)"}
    assert judge.exclusions(differ, labels) == {}


def test_in_time_uses_the_latency_before_rounding():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    recs = [{"scene": "P1", "answer": "wait", "args": {}, "latency_s": 5.0, "latency_raw_s": 5.0004,
             "rejected": [], "calls": 1, "cost_usd": 0.0}]
    assert judge.summarize(recs, labels, fake=False)["P1"]["in_time_share"] == 0.0


def _git_repo(path):
    import subprocess
    def git(*argv):
        subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid", *argv], cwd=path,
                       check=True, capture_output=True)
    git("init", "-q")
    return git


def test_labels_state_compares_with_the_committed_bytes_not_git_status(tmp_path, monkeypatch):
    judge = _tool("llm_judge")
    git = _git_repo(tmp_path)
    labels = tmp_path / "labels.md"
    labels.write_text("```json\n{\"a\": 1}\n```\n", encoding="utf-8")
    git("add", "labels.md")
    git("commit", "-q", "-m", "labels")
    monkeypatch.setattr(judge, "ROOT", tmp_path)
    clean = judge.labels_state(labels)
    assert clean["dirty"] is False
    assert clean["sha256"] == __import__("hashlib").sha256(clean["text"].encode("utf-8")).hexdigest()
    labels.write_text("```json\n{\"a\": 2}\n```\n", encoding="utf-8")
    git("update-index", "--assume-unchanged", "labels.md")  # git status에서 바뀜을 숨긴다
    changed = judge.labels_state(labels)
    assert changed["dirty"] is True and judge.parse_labels(changed["text"]) == {"a": 2}
    loose = tmp_path / "loose.md"
    loose.write_text(labels.read_text(encoding="utf-8"), encoding="utf-8")
    assert judge.labels_state(loose)["dirty"] is True  # 저장소 안이지만 커밋된 적 없음


# ---- venv: Advisor가 드는 것 ----

@needs_agent
def test_judge_without_a_key_sends_nothing(monkeypatch, tmp_path, capsys):
    judge = _tool("llm_judge")
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    monkeypatch.setattr(judge, "ROOT", tmp_path)  # .env가 없는 폴더
    assert judge.main(["--repeat", "1", "--scenes", "F5"]) == 1
    assert judge.NO_KEY in capsys.readouterr().out


@needs_agent
def test_judge_fake_asks_one_scene_and_writes_the_table(tmp_path):
    judge = _tool("llm_judge")
    assert judge.main(["--fake", "--repeat", "2", "--workers", "2", "--scenes", "F4", "P1",
                       "--out", str(tmp_path)]) == 0
    lines = (tmp_path / "asks.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(lines) == 4
    table = (tmp_path / "table.md").read_text(encoding="utf-8")
    assert judge.FAKE_LABEL in table and "판정 안 함" in table
    assert (tmp_path / "snapshots" / "F4.json").exists()
    import json
    meta = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))["meta"]
    assert len(meta["labels_sha256"]) == 64 and meta["commit"] != "?" and meta["allow_dirty"] is False
    assert meta["labels_sha256"] in table


@needs_agent
def test_judge_refuses_labels_with_uncommitted_changes(tmp_path, capsys):
    judge = _tool("llm_judge")
    loose = tmp_path / "labels.md"
    loose.write_text(judge.LABELS_MD.read_text(encoding="utf-8"), encoding="utf-8")
    assert judge.main(["--fake", "--repeat", "1", "--scenes", "P1", "--labels", str(loose),
                       "--out", str(tmp_path / "o")]) == 2
    assert "--allow-dirty" in capsys.readouterr().out
    assert judge.main(["--fake", "--repeat", "1", "--scenes", "P1", "--labels", str(loose), "--allow-dirty",
                       "--out", str(tmp_path / "o")]) == 0


@needs_agent
def test_judge_scores_with_the_bytes_it_checked(tmp_path, monkeypatch):
    judge = _tool("llm_judge")

    def reread(*_a, **_k):
        raise AssertionError("labels file read again after the check")
    monkeypatch.setattr(judge, "load_labels", reread)
    assert judge.main(["--fake", "--repeat", "1", "--scenes", "P1", "--out", str(tmp_path / "o")]) == 0


@needs_agent
def test_batch_memory_takes_over_from_the_third_run(tmp_path):
    batch = _tool("headless_batch")
    assert batch.main(["--runs", "3", "--scenes", "F4", "--out", str(tmp_path)]) == 0
    import json
    recs = [json.loads(line) for line in (tmp_path / "runs.jsonl").read_text(encoding="utf-8").splitlines()]
    agent = [r for r in recs if r["mode"] == "agent"]
    assert [r["llm_calls"] for r in agent] == [1, 1, 0]
    assert agent[2]["decisions"] == {C.FROM_MEMORY: 1} and all(r["solved"] for r in agent)
    assert all(r["time_to_solve_s"] == r["t_done_s"] for r in agent)
    rule = next(r for r in recs if r["mode"] == "rule")
    assert rule["triggers"] == 0 and not rule["solved"]
