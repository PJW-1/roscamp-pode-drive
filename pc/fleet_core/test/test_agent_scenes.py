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

def test_judge_labels_parse_and_cover_every_asked_scene():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    assert set(labels["scenes"]) == set(S.NAMES) - {"F3"}
    for scene, lab in labels["scenes"].items():
        for name in judge.CLASSES:
            assert set(lab[name]) <= set(C.TOOLS) | {judge.HANDOFF}, scene
    assert judge.classify("detour", labels["scenes"]["F5"]) == "good"
    assert judge.classify("wait", labels["scenes"]["P2"]) == "bad"
    assert judge.classify("relocalize", labels["scenes"]["F1"]) == "other"
    assert judge.answer_of({"tool": None, "handoff": C.TIMEOUT}) == C.TIMEOUT
    assert judge.answer_of({"tool": None, "handoff": C.NO_ACTION}) == judge.HANDOFF


def test_judge_summary_counts_and_leaves_fake_runs_unjudged():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    recs = [{"scene": "P1", "answer": a, "latency_s": lat, "rejected": [], "calls": 1, "cost_usd": 0.0}
            for a, lat in (("wait", 1.0), ("wait", 2.0), ("wait", 1.0), ("wait", 4.0), ("detour", 1.0))]
    real = judge.summarize(recs, labels, 5.0, fake=False)["P1"]
    assert (real["good"], real["bad"], real["ok_share"], real["pass"]) == (4, 1, 0.8, False)
    assert judge.summarize(recs, labels, 5.0, fake=True)["P1"]["pass"] is None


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


@needs_agent
def test_batch_memory_takes_over_from_the_third_run(tmp_path):
    batch = _tool("headless_batch")
    assert batch.main(["--runs", "3", "--scenes", "F4", "--out", str(tmp_path)]) == 0
    import json
    recs = [json.loads(line) for line in (tmp_path / "runs.jsonl").read_text(encoding="utf-8").splitlines()]
    agent = [r for r in recs if r["mode"] == "agent"]
    assert [r["llm_calls"] for r in agent] == [1, 1, 0]
    assert agent[2]["decisions"] == {C.FROM_MEMORY: 1} and all(r["solved"] for r in agent)
    rule = next(r for r in recs if r["mode"] == "rule")
    assert rule["triggers"] == 0 and not rule["solved"]
