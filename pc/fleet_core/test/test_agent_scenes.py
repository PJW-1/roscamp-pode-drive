"""에이전트 복구 고장 장면(agent_scenes.py)과 두 시험 도구(tools/agent_recovery/llm_judge.py, headless_batch.py).

장면 만들기는 시스템 python에서, Advisor(strands · mcp)가 드는 것은 venv에서만 돈다.
"""
import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import agent_scenes as S
import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery import prompts
from fleet_core.agent_recovery.view import FrozenGateway
from fleet_core.common.commands import RelocalizeCmd
from test_agent_watch import codes, give, on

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


def test_f4_a_pose_off_by_60_mm_fails_the_plan_and_relocalize_clears_it(caught):
    built, frame, snap = caught["F4"]
    assert snap["trigger"] == C.PLAN_FAIL and snap["failure"] == "NAV_ABORTED"
    assert snap["pose_doubt"]
    world = built.world
    bot = world.bots["pode1"]
    assert math.isclose(snap["pose"]["y"] - bot.y, 0.06, abs_tol=1e-3)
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
    rear_gap = bot.x - S.REAR_M - (behind[0].x + behind[0].r)
    assert 0.02 < rear_gap <= S.REAR_GAP_M + 1e-6  # 로봇이 걸음 하나(최대 1.2 cm) 앞에서 서기도 한다
    # 급행은 통째로 금지 구역이지만 로봇의 local costmap에는 뒤 상자가 보인다
    assert snap["clearance_m"]["back"] <= rear_gap
    for d in (0.03, 0.06, 0.10, 0.15):
        assert FrozenGateway(frame).back_up("pode1", d).status == C.REJECTED, d


def test_f5_and_f6_are_different_inputs_and_f6_is_scored(caught):
    judge = _tool("llm_judge")
    snaps = {name: caught[name][2] for name in ("F5", "F6")}
    assert snaps["F5"]["clearance_m"]["back"] > 0.3 > snaps["F6"]["clearance_m"]["back"]
    assert FrozenGateway(caught["F5"][1]).back_up("pode1", 0.06).ok
    assert judge.exclusions(snaps, judge.load_labels()) == {}


def test_every_place_a_snapshot_offers_is_accepted_by_move_to(caught):
    for name in S.NAMES:
        _, frame, snap = caught[name]
        if frame is None:
            continue
        for p in [*snap["free_points"], *([snap["keepout_exit"]] if snap["keepout_exit"] else [])]:
            assert FrozenGateway(frame).move_to("pode1", p["x"], p["y"]).ok, (name, p)


def test_f7_a_faulted_robot_ahead_cannot_be_asked_to_make_way(caught):
    _, frame, snap = caught["F7"]
    assert snap["blockers"][0] == {**snap["blockers"][0], "kind": "robot", "robot": "pode2"}
    assert FrozenGateway(frame).make_way("pode1", "pode2", C.PARKING).status == C.REJECTED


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


def test_d2_leaves_only_a_bend_backward(caught):
    """코앞과 뒤 오른쪽에 상자(사용자 지시 12-23: 휘면서 후진도 된다)."""
    _, frame, snap = caught["D2"]
    assert snap["turn_in_place"] == {"now": False, "back_up_m": None} and not snap["free_points"]
    ok = {t: FrozenGateway(frame).drive("pode1", t).ok for t in
          ("back 0.04", "back 0.08", "back 0.08 left 25", "back 0.08 right 25", "back 0.12 right 40")}
    assert ok == {"back 0.04": False, "back 0.08": False, "back 0.08 left 25": False, "back 0.08 right 25": True,
                  "back 0.12 right 40": True}
    assert snap["moves"] and all("right" in m["steps"].split(";")[0] for m in snap["moves"])


def test_d3_needs_enough_backing_before_a_turn(caught):
    _, frame, snap = caught["D3"]
    assert snap["turn_in_place"]["now"] is False and 0.05 <= snap["turn_in_place"]["back_up_m"] <= 0.10
    assert FrozenGateway(frame).back_up("pode1", snap["turn_in_place"]["back_up_m"]).ok


def test_d4_is_d2_mirrored(caught):
    _, frame, snap = caught["D4"]
    ok = {t: FrozenGateway(frame).drive("pode1", t).ok for t in
          ("back 0.04", "back 0.08", "back 0.08 left 25", "back 0.08 right 25", "back 0.12 left 40")}
    assert ok == {"back 0.04": False, "back 0.08": False, "back 0.08 left 25": True, "back 0.08 right 25": False,
                  "back 0.12 left 40": True}
    assert snap["turn_in_place"] == {"now": False, "back_up_m": None}


# ---- 도구의 순수한 부분 ----

def _names(items):
    return {i if isinstance(i, str) else i["tool"] for i in items}


def test_judge_labels_parse_and_cover_every_asked_scene():
    judge = _tool("llm_judge")
    labels = judge.load_labels()
    assert set(labels["scenes"]) == set(S.NAMES) - {"F3", "D4"}  # D4는 셋째 시험(agent_free_drive_judge)의 것
    for scene, lab in labels["scenes"].items():
        for name in judge.CLASSES:
            assert _names(lab[name]) <= set(C.TOOLS) | {judge.HANDOFF}, scene
    assert judge.classify("detour", labels["scenes"]["F5"]) == "good"
    assert judge.classify("wait", labels["scenes"]["P2"]) == "bad"
    assert judge.classify("relocalize", labels["scenes"]["F1"]) == "other"
    assert judge.answer_of({"tool": None, "handoff": C.TIMEOUT}) == C.TIMEOUT
    assert judge.answer_of({"tool": None, "handoff": C.NO_ACTION}) == judge.HANDOFF


def test_the_third_judge_needs_room_to_turn_after_the_move(caught):
    judge = _tool("llm_judge")
    labels = judge.load_labels(judge.ROOT / "results/2026-12-23/agent_free_drive_judge/README.md")
    assert set(labels["scenes"]) == {"F2", "D2", "D3", "D4"}
    frame = caught["D2"][1]
    end, room = judge.end_of(frame, C.DRIVE, {"steps": "back 0.08 right 25"})
    assert room is True and len(end) == 3
    assert judge.end_of(frame, C.DRIVE, {"steps": "back 0.03 right 10"})[1] is False
    assert judge.end_of(frame, C.WAIT, {"seconds": 2.0}) == (None, None)

    def row(rooms):
        recs = [{"scene": "D2", "answer": "drive", "args": {"steps": "x"}, "latency_s": 1.0, "rejected": [],
                 "calls": 1, "cost_usd": 0.0, "can_turn_after": r} for r in rooms]
        return judge.summarize(recs, labels, fake=False)["D2"]
    good = row([True] * 4 + [False])
    assert good["pass"] and good["first_try"] == 5 and not row([True] * 3 + [False] * 2)["pass"]
    assert not row([True] * 4)["pass"]  # 돈의 상한에 걸려 덜 물었다
    assert judge.overall({"D2": good, "D4": good}, labels) is True
    assert judge.overall({"D2": good}, labels) is False  # 못 물은 장면은 합격이 아니다
    assert judge.overall({"D2": good}, judge.load_labels()) is None


def test_the_fourth_judge_only_changes_the_deadline(caught):
    judge = _tool("llm_judge")
    old, new = (judge.load_labels(judge.ROOT / f"results/2026-12-23/{name}/README.md")
                for name in ("agent_free_drive_judge", "agent_free_drive_judge_10s"))
    assert new["criteria"].pop("in_time_s") == 10.0 and new == old
    new["criteria"]["in_time_s"] = 10.0
    recs = [{"scene": "D2", "answer": C.DRIVE, "args": {"steps": "back 0.08 right 25"}, "rejected": [], "calls": 1,
             "latency_s": s, "cost_usd": 0.01, "can_turn_after": True} for s in (4.0, 5.0, 6.5, 8.0, 9.9)]
    row, before = (judge.summarize(recs, labels, fake=False)["D2"] for labels in (new, old))
    assert row["within"] == {"5": 2, "7": 3, "10": 5} and row["pass"] is True and before["pass"] is False


def test_the_eight_gaps_show_which_side_is_free_behind(caught):
    """보기(moves) 없이도 어느 쪽으로 휠지 알 수 있어야 한다."""
    right, left = (caught[name][2]["around_m"] for name in ("D2", "D4"))
    assert right["back-right"] < 0.10 < right["back-left"] and left["back-left"] < 0.10 < left["back-right"]


def test_the_state_and_the_prompt_are_those_of_the_fourth_judge(caught):
    """10초 시험에서 물은 글과 같아야 그 결과를 지금 제품에 댈 수 있다(그 시험은 moves를 비워 보냈다).
    그 뒤에 바뀐 것은 둘이다: 다른 로봇이 보는 쪽(others의 yaw_deg, 12-24)을 더했고, 여유(clearance_m)가 다른 로봇의 몸까지다(12-25.
    F2 · D3에서 뒤에 주차한 로봇까지가 8 cm 줄었다)."""
    import json
    from fleet_core.agent_recovery import prompts
    judge = _tool("llm_judge")
    for name in ("F2", "D2", "D3", "D4"):
        asked = json.loads((judge.ROOT / f"results/2026-12-23/agent_free_drive_judge_10s/run1/snapshots/{name}.json").read_text(encoding="utf-8"))
        now = json.loads(json.dumps({**caught[name][2], "moves": []}, default=str))
        assert all(isinstance(o.pop("yaw_deg"), float) for o in now["others"])
        room, was = now.pop("clearance_m"), asked.pop("clearance_m")
        assert {k for k in was if room[k] < was[k]} == ({"back"} if name in ("F2", "D3") else set()) and all(room[k] <= was[k] for k in was)
        assert now == asked, name
    assert prompts.SYSTEM_PROMPT.count("around_m (gap from the body to the nearest thing in each of eight\n") == 1


def test_the_judge_stops_asking_at_the_money_limit():
    import argparse
    judge = _tool("llm_judge")
    asker = judge.Asker(argparse.Namespace())
    asker.ask = lambda *job: {"cost_usd": 0.25, "answer": C.DRIVE}
    got = [asker.ask_within(0.6, k) for k in range(5)]
    assert [g is not None for g in got] == [True, True, True, False, False]
    assert all(asker.ask_within(0.0, k) for k in range(3))  # 0은 상한 없음
    late = judge.Asker(argparse.Namespace())
    late.ask = lambda *job: {"cost_usd": 0.0, "answer": C.TIMEOUT}
    late.ask_within(0.6, 0)
    assert late.spent == judge.TIMEOUT_COST_USD  # 늦은 답의 요금은 알 수 없어 넉넉히 센다
    with pytest.raises(SystemExit):
        judge.main(["--max-cost", "0.6", "--workers", "4", "--scenes", "D2"])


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
    world.lidar = False  # lidar보다 낮은 상자: local costmap에도 없다
    give(world, [(C.BACK_UP, {"distance_m": 0.15})] * 3)
    assert world.run_until(lambda: "AGENT_ACT" in world.codes("pode1"), 60.0)
    world.run(5.0)
    # 보이지 않는 뒤 상자라 0.15 m 후진을 받아들였고, 세계가 상자 앞에서 걸음을 막았다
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


def test_labels_with_windows_line_ends_are_the_same_criteria(tmp_path, monkeypatch):
    judge = _tool("llm_judge")
    git = _git_repo(tmp_path)
    labels = tmp_path / "labels.md"
    labels.write_bytes(b"```json\n{\"a\": 1}\n```\n")
    git("add", "labels.md")
    git("commit", "-q", "-m", "labels")
    monkeypatch.setattr(judge, "ROOT", tmp_path)
    labels.write_bytes(b"```json\r\n{\"a\": 1}\r\n```\r\n")  # core.autocrlf로 꺼낸 worktree
    state = judge.labels_state(labels)
    assert state["dirty"] is False
    assert judge.parse_labels(state["text"]) == {"a": 1}


def test_an_ask_records_the_latency_before_rounding():
    import argparse
    judge = _tool("llm_judge")

    class Stub:
        gateway = None

        def decide(self, snap):
            assert self.gateway.wait("pode1", 3.0).ok
            return C.Decision(C.FROM_FAKE, C.Action(C.WAIT, {"seconds": 3.0}), calls=1, latency_s=5.0004)
    asker = judge.Asker(argparse.Namespace())
    asker._local.adv = Stub()
    from test_agent_watch import frame
    rec = asker.ask("P1", 0, frame(), {"robot": "pode1"})
    assert rec["latency_s"] == 5.0 and rec["latency_raw_s"] == 5.0004
    row = judge.summarize([rec], judge.load_labels(), fake=False)["P1"]
    assert row["in_time_share"] == 0.0  # 5.0004 s는 시한 안이 아니다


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
def test_judge_ignores_labels_changed_after_the_check(tmp_path, monkeypatch):
    """검사한 바이트로 판정한다: 검사 뒤 파일이 "모두 나쁨"으로 바뀌어도 판정은 검사한 기준이다."""
    import json
    judge = _tool("llm_judge")
    labels = tmp_path / "labels.md"
    labels.write_bytes(judge.LABELS_MD.read_bytes())
    real = judge.labels_state

    def check_then_change(path):
        state = real(path)
        bad = judge.parse_labels(state["text"])
        bad["scenes"]["P1"] = {"good": [], "acceptable": [], "bad": [*C.TOOLS, judge.HANDOFF]}
        labels.write_text("```json\n" + json.dumps(bad) + "\n```\n", encoding="utf-8")
        return state
    monkeypatch.setattr(judge, "labels_state", check_then_change)
    out = tmp_path / "o"
    assert judge.main(["--fake", "--repeat", "1", "--scenes", "P1", "--labels", str(labels), "--allow-dirty",
                       "--out", str(out)]) == 0
    row = json.loads((out / "summary.json").read_text(encoding="utf-8"))["scenes"]["P1"]
    assert row["bad"] == 0 and row["good"] + row["acceptable"] == 1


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


# ---- 행동 뒤 원래 길을 다시 보내기: 제자리에서 돌 자리가 있을 때만(12-23 GA1b: 후진 뒤 돌다가 진열대에 닿음) ----

def beside_the_shelf(plan):
    """v7 가운데 통로 끝, 남쪽 진열대(위 끝 y 0.404) 6.6 cm 옆에 앞을 대고 선 pode1이 작업대로 가려다 길을 못 찾는다."""
    world = S.SceneWorld(starts={"pode1": "P-3", "pode2": "P-2"}, params=on(agent_max_tries=2), layout="v7",
                         poses={"pode1": (1.394, 0.470, math.radians(-30.0))})
    advisor = give(world, plan)
    world.report()
    world.call("WORK", "pode1")
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 30.0)
    return world, advisor


def orders_while_held(world):
    """pode1을 맡은 동안 간 이동 지시의 수."""
    lines = [line for line in world.log if " pode1 " in line]
    start = next(k for k, line in enumerate(lines) if "AGENT_TRIGGER" in line)
    end = next((k for k, line in enumerate(lines) if "AGENT_HANDOFF" in line or "AGENT_SOLVED" in line), len(lines))
    return sum("MoveOrderCmd" in line for line in lines[start:end])


def test_without_room_to_turn_the_route_is_not_sent_and_another_way_is_asked():
    # 5 cm만 물러나면 진열대에서 2.5 cm 멀어져, 돌 때 뒤 모서리가 아직 닿는다
    world, advisor = beside_the_shelf([(C.RELOCALIZE, {}), (C.BACK_UP, {"distance_m": 0.05})])
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 60.0)
    assert orders_while_held(world) == 0 and "AGENT_SOLVED" not in codes(world)
    why = [e.detail for e in world.events if e.code in ("AGENT_RETRY", "AGENT_HANDOFF")]
    assert len(why) == 2 and all("room to turn" in w for w in why)
    assert "room to turn" in advisor.asked[1]["tried"][0]["result"]  # 다음 판단이 까닭을 안다


def test_at_the_edge_of_a_keepout_a_free_leg_still_needs_room_to_turn(monkeypatch):
    # 몸이 금지 구역에 걸쳐도 넓은 구역의 노드 밖에서는 자유 주행 다리가 나가고, 그 다리는 제자리에서 돌고 떠난다
    monkeypatch.setattr("fleet_core.traffic.zone.agent_watch.in_keepout", lambda *a: True)
    world, _ = beside_the_shelf([(C.RELOCALIZE, {}), (C.BACK_UP, {"distance_m": 0.05})])
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 60.0)
    assert orders_while_held(world) == 0
    m = world.traffic._robots["pode1"]  # 정해진 길의 다리면 곧게 가므로 막지 않는다
    lane = next(e for e in world.site.edges() if e.mode == "follow_path")
    m.route = SimpleNamespace(stale=False, finished=False, done=0, edges=[lane])
    assert world.traffic._agent_cannot_turn(m, world.now) == ""
    m.route.stale = True  # 버릴 길이다: 다시 짜면 자유 주행일 수 있다
    assert world.traffic._agent_cannot_turn(m, world.now)


def test_with_room_to_turn_the_route_is_sent_again():
    world, _ = beside_the_shelf([(C.BACK_UP, {"distance_m": 0.1})])  # 5 cm 멀어진다
    assert world.run_until(lambda: orders_while_held(world), 10.0)
    assert not any("room to turn" in e.detail for e in world.events)


def test_with_an_unknown_surrounding_the_route_is_not_sent():
    world, _ = beside_the_shelf([(C.WAIT, {"seconds": 4.0})] * 2)
    world.feed_local = lambda: None  # 로봇의 local costmap이 끊긴다
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 60.0)
    assert orders_while_held(world) == 0
    assert "unknown" in next(e.detail for e in world.events if e.code == "AGENT_RETRY")
