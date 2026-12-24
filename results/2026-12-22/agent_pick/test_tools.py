"""판 도구의 셈 시험(ROS 없음): python -m pytest results/2026-12-22/agent_pick/test_tools.py"""
import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "agent_gz")]
import caselib  # noqa: E402
import compare  # noqa: E402
import fault_judge as fj  # noqa: E402
import faultlib as fl  # noqa: E402
import holdwatch  # noqa: E402
import layout as boxes_of  # noqa: E402
import pick_judge  # noqa: E402

BOX = [(0.10, -0.1), (0.2, -0.1), (0.2, 0.1), (0.10, 0.1)]  # 로봇(앞 4 cm) 앞의 상자


def boxes(run):
    data = boxes_of.pick(run)
    lx, ly = data["size_m"][:2]
    return {n: [(x - lx / 2, y - ly / 2), (x + lx / 2, y - ly / 2), (x + lx / 2, y + ly / 2), (x - lx / 2, y + ly / 2)] for n, (x, y) in data["boxes"].items()}


def track(points, dt=0.04):
    """[(초, x)]를 잇는 자리 기록(y 0, 방향 0)."""
    out = []
    for (t0, x0), (t1, x1) in zip(points, points[1:], strict=False):
        n = round((t1 - t0) / dt)
        out += [(t0 + k * dt, x0 + (x1 - x0) * k / n, 0.0, 0.0) for k in range(n)]
    return [*out, (points[-1][0], points[-1][1], 0.0, 0.0)]


@pytest.fixture(autouse=True)
def no_walls(monkeypatch):
    monkeypatch.setattr(fl, "STATICS", [])


@pytest.mark.parametrize("name", ["P2", "P5"])
def test_a_case_beside_a_box_moves_with_the_box(name):
    case = caselib.CASES[name]
    for run in (1, 2, 3):
        got = caselib.at_layout(case, boxes(run))
        dx = boxes_of.pick(run)["boxes"][case["anchor"]["box"]][0] - case["anchor"]["x"]
        assert got["pose"] == pytest.approx([case["pose"][0] + dx, *case["pose"][1:]], abs=6e-4)
        assert got["objects"][0]["at"][0] == pytest.approx(case["objects"][0]["at"][0] + dx, abs=6e-4)
        moved = [a["x"] for t, a in got["hand"] if t == "move_to"]
        assert moved == pytest.approx([a["x"] + dx for t, a in case["hand"] if t == "move_to"], abs=6e-4)


def test_a_case_without_an_anchor_stays():
    assert caselib.at_layout(caselib.CASES["P1"], boxes(2)) is caselib.CASES["P1"]


def test_touch_spans_split_only_when_the_robot_really_leaves():
    # 1 s에 닿고, 1 mm만 떨어졌다 다시 닿은 것은 같은 접촉. 1 cm 떨어졌다 다시 닿으면 새 접촉
    tr = track([(0, 0.0), (1, 0.06), (2, 0.06), (2.2, 0.059), (2.4, 0.06), (3, 0.05), (4, 0.05), (5, 0.06), (6, 0.06)])
    spans = fj.touch_spans({"pode1": tr}, {}, {"box": BOX}, "pode1", 0.0, 6.0)["box"]
    assert len(spans) == 2
    assert spans[0] == pytest.approx((1.0, 2.52), abs=0.05) and spans[1] == pytest.approx((5.0, 6.0), abs=0.05)


def test_a_jump_is_not_a_path_through_the_box():
    jump = [(k * 0.04, 0.0 if k < 25 else 0.4, 0.0, 0.0) for k in range(50)]  # 상자 너머로 옮겨짐
    turn = [(k * 0.04, 0.02, 0.0, 0.0 if k < 25 else math.pi) for k in range(50)]  # 제자리에서 방향만 바뀜(돌았다면 뒤 모서리가 닿는다)
    for tr in (jump, turn):
        assert fj.contacts({"pode1": tr}, {}, {"box": BOX}, 0.0, 1.9) == {}


def test_only_a_leg_that_ends_at_the_goal_counts_as_solved(monkeypatch):
    monkeypatch.setitem(fl.NODES, "G", (0.0, -0.2, 0.0))
    monkeypatch.setitem(fl.NODES, "BACK", (0.3, 0.0, 0.0))
    tr = track([(0, 0.0), (2, 0.0), (6, 0.8)])  # 2 s 뒤 목표에서 멀어지며 달린다
    goals = [(0.0, 0.0, -0.2)]
    at = (0.0, 0.0)
    assert fl.solved_at(tr, goals, 0.0, at, 6.0) is None
    assert fl.solved_at(tr, goals, 0.0, at, 6.0, [(2.1, "BACK")]) is None  # 후진 다리
    assert fl.solved_at(tr, goals, 0.0, at, 6.0, [(2.1, "nowhere")]) is None
    assert fl.solved_at(tr, goals, 0.0, at, 6.0, [(2.1, "G")]) == pytest.approx(2.5, abs=0.06)
    assert fl.solved_at(tr, goals, 1.0, at, 6.0, [(0.9, "G")]) is None  # 막히기 전에 지난 다리


@pytest.mark.parametrize("log, said, bad", [("x", "", False), ("advisor could not start: TimeoutError: mcp", "", True), ("", "ModuleNotFoundError: mcp", True), ("other_node: ImportError: cv2", "", False)])
def test_a_run_whose_agent_did_not_start_is_void(tmp_path, monkeypatch, log, said, bad):
    (tmp_path / "launch.log").write_text(log)
    (tmp_path / "fleet_events.csv").write_text(f't,level,source,code,detail\n1,INFO,pode1,AGENT_DECISION,"fake none {said}"\n')
    monkeypatch.setattr(fj, "arm_of", lambda folder: "hand")
    assert any("did not start" in b for b in fj.agent_check(tmp_path)) is bad


def six(arm, solved, contacts=(), held=(), change=None):
    """배치 셋 × 종류 둘, 판마다 고장 둘. solved개를 앞에서부터 푼 것으로 한다."""
    out = []
    for n, cell in enumerate(sorted(compare.CELLS)):
        faults = [{"id": f"P{k}-1", "outcome": "solved" if 2 * n + k < solved else "fail", "took_s": 9.0, "why": "time", "held_s": 1.0} for k in (0, 1)]
        out.append({"name": f"{arm}{n}", "cell": cell, "arm": arm, "same": ("b", "s", "p"), "plan": "P0+P1", "bad": [], "faults": faults, "others": [],
                    "contacts": list(contacts) if n == 0 else [], "held": list(held) if n == 0 else [], "before": [], "decisions": {"llm": 3} if arm == "agent" else {},
                    "usage": {"calls": 3.0, "fake_calls": 0.0} if arm == "agent" else {}, "shipped": 6, "isolated": 0})
    out[0].update(change or {})
    return out


@pytest.mark.parametrize("rule, agent, better", [(2, 8, False), (2, 9, True), (0, 4, False), (0, 5, True), (12, 12, False)])
def test_the_agent_must_solve_more_than_the_same_band(rule, agent, better):
    # 2와 8: 차이 6은 2·√10 = 6.3 안. 0과 4: 차이 4는 2·√4 = 4를 넘지 않는다
    got = compare.verdict(six("rule", rule), six("agent", agent))
    assert got["solved"]["better"] is better and got["pass"] is better


@pytest.mark.parametrize("rule, agent, ok", [(0, 4, True), (0, 5, False), (12, 24, True), (12, 25, False), (12, 0, True)])
def test_whole_run_contacts_may_differ_within_the_same_band(rule, agent, ok):
    # 0과 4: 차이 4 = 2·√4, 0과 5: 5 > 2·√5 = 4.47. 12와 24: 12 = 2·√36, 12와 25: 13 > 2·√37 = 12.2
    got = compare.verdict(six("rule", 0, contacts=["c"] * rule), six("agent", 12, contacts=["c"] * agent))
    assert got["contacts"]["ok"] is ok and got["pass"] is ok


def test_one_new_contact_while_held_fails_a_better_agent():
    assert not compare.verdict(six("rule", 0), six("agent", 12, held=[("pode1", "walls", 9.0)]))["pass"]


def test_each_kind_of_fault_is_counted_on_its_own():
    assert compare.by_kind(six("agent", 3)) == {"P0": "2/6", "P1": "1/6"}


@pytest.mark.parametrize("change, said", [({}, None), ({"bad": ["rtf 0.8"]}, "rtf"), ({"arm": "fake"}, "is arm fake"), ({"cell": ("B", "3")}, "one valid run for each"),
                                          ({"same": ("b2", "s", "p")}, "differ"), ({"plan": "P1+P0"}, "faults P1+P0"), ({"usage": {"calls": 3.0, "fake_calls": 1.0}}, "fake answers"),
                                          ({"decisions": {"fake": 1, "llm": 2}}, "fake answers"), ({"usage": {}, "decisions": {"memory": 3}}, None)])
def test_only_like_runs_are_compared(change, said):
    why = compare.problems(six("rule", 2), six("agent", 9, change=change))
    assert (why == []) if said is None else any(said in w for w in why)


def test_a_touch_while_the_agent_holds_the_robot_counts_outside_the_fault_too():
    # 2 s에 닿았다가 떨어지고(맡기 전), 6 s에 다시 닿는다(맡은 동안). 에이전트는 5 ~ 8 s에 맡는다
    tr = {"pode1": track([(0, 0.0), (2, 0.06), (3, 0.06), (4, 0.0), (6, 0.06), (9, 0.06)])}
    events = [{"t": "5.0", "source": "pode1", "code": "AGENT_TRIGGER"}, {"t": "8.0", "source": "pode1", "code": "AGENT_RELEASED"}]
    new, before = pick_judge.held_touches(tr, {}, {"box": BOX}, events, "pode1", 0.0, 9.0)
    assert [k for k, _ in new] == ["box"] and new[0][1] == pytest.approx(6.0, abs=0.05) and before == []
    events[0]["t"] = "7.0"  # 닿은 뒤에 맡으면 맡기 전부터 닿아 있던 것
    new, before = pick_judge.held_touches(tr, {}, {"box": BOX}, events, "pode1", 0.0, 9.0)
    assert new == [] and [k for k, _ in before] == ["box"]


@pytest.mark.parametrize("gap, notes, faults, said", [(0.036, [], [], []), (0.5, [], [], ["truth gap 0.5 s"]),
                                                 (0.036, [{"what": "teleport_failed"}, {"what": "put_aside_failed"}], [], []), (0.036, [{"what": "partial"}], [], ["partial"]),
                                                 (0.036, [], [{"id": "P1-1", "outcome": "cut"}], []), (0.036, [], [{"id": "P1-1", "outcome": "not_injected"}], []),
                                                 (0.036, [], [{"id": "P1-1", "outcome": "fail", "recheck": "solved 9.1", "recheck_differs": True}], ["P1-1 solved 9.1 on the record, not fail"]),
                                                 (0.036, [], [{"id": "P1-1", "outcome": "cut", "cut_after_injection": True}], ["P1-1 cut after it was put in"])])
def test_a_run_whose_faults_went_wrong_is_void(tmp_path, gap, notes, faults, said):
    pick = {"bad": [], "notes": notes, "faults": faults, "short": [], "run_contacts": {}, "run_held": {}, "run_held_before": {}, "decisions": {}, "usage": {}, "truth_gap_s": gap, "left_in_place": []}
    (tmp_path / "pick.json").write_text(json.dumps(pick))
    (tmp_path / "verdict.json").write_text(json.dumps({"valid": True, "why": []}))
    (tmp_path / "meta.txt").write_text("RA1 kind A layout 1 arm rule gui false built b script s pick p cmp P1+P4 start x\n")
    got = compare.load(tmp_path)
    assert got["bad"] == said and got["plan"] == "P1+P4" and got["same"] == ("b", "s", "p")


def record(*rows):
    return "".join(json.dumps({"t": t, "out": "EventOut", "level": "INFO", "code": code, "detail": "", "robot": r}) + "\n" for t, r, code in rows)


def test_who_the_agent_holds_is_read_from_the_growing_record(tmp_path):
    path = tmp_path / "fleet_record.jsonl"
    watch = holdwatch.HoldWatch(path)
    assert watch.held() == set()  # 관제가 아직 기록을 만들지 않았다
    path.write_text(json.dumps({"t": 1.0, "out": "MoveCmd"}) + "\n" + record((2.0, "pode1", "AGENT_TRIGGER"), (2.5, "pode1", "AGENT_RETRY")))
    assert watch.held() == {"pode1"} and watch.held() == {"pode1"}
    line = record((3.0, "pode1", "AGENT_SOLVED"))
    with open(path, "a") as f:
        f.write(line[:20])  # 줄을 쓰는 도중
        f.flush()
        assert watch.held() == {"pode1"}
        f.write(line[20:] + record((4.0, "pode2", "AGENT_TRIGGER")))
        f.flush()
        assert watch.held() == {"pode2"}
        for t, end in ((5.0, "AGENT_HANDOFF"), (6.0, "AGENT_RELEASED")):
            f.write(record((t, "pode2", end), (t + 0.5, "pode1", "AGENT_TRIGGER")))
            f.flush()
            assert watch.held() == {"pode1"}
            f.write(record((t + 0.6, "pode1", end), (t + 0.7, "pode2", "AGENT_TRIGGER")))
            f.flush()
            assert watch.held() == {"pode2"}


def test_the_orders_are_twelve_of_the_same_kind():
    import yaml
    gz = HERE.parent / "agent_gz"
    for kind in "ab":
        six_, twelve = [yaml.safe_load((gz / f"gz_v7_{n}{kind}.yaml").read_text(encoding="utf-8")) for n in (6, 12)]
        assert [o["at_s"] for o in twelve["orders"]] == [60 * k for k in range(12)]
        assert twelve["orders"][:6] == six_["orders"] and [o["items"] for o in twelve["orders"][6:]] == [o["items"] for o in six_["orders"]]
        assert len({o["id"] for o in twelve["orders"]}) == 12 and twelve["expect"] == {**six_["expect"], "orders_shipped": 12}
        rest = ("map", "seed", "timeout_s", "stock", "robots", "arm", "dock", "faults")
        assert [twelve[k] for k in rest] == [six_[k] for k in rest]
    assert {line.split(" ", 1)[1] for line in (gz / "cmp_plan.txt").read_text().splitlines()} == {"P4 P1 P4 P1"}


def test_events_come_from_the_fleet_record_not_the_lossy_subscription(tmp_path):
    (tmp_path / "fleet_events.csv").write_text("t,level,source,code,detail\n9.0,INFO,central,ORDER_SHIPPED,R-1\n")  # 관제 사건은 하나도 못 받았다
    lines = [{"t": 5.0, "out": "EventOut", "level": "INFO", "code": "SEGMENT_DONE", "detail": "HALL to Q2", "robot": "pode1", "trip_id": ""}, {"t": 5.1, "out": "MoveCmd"}]
    (tmp_path / "fleet_record.jsonl").write_text("\n".join(json.dumps(x) for x in lines))
    assert [(e["source"], e["code"]) for e in pick_judge.events_of(tmp_path)] == [("pode1", "SEGMENT_DONE"), ("central", "ORDER_SHIPPED")]


def test_a_solve_past_the_limit_is_not_a_solve():
    assert pick_judge.in_time(130.0, 10.0) == 130.0 and pick_judge.in_time(130.1, 10.0) is None and pick_judge.in_time(None, 10.0) is None


def test_a_robot_the_operator_never_moved_is_reported():
    def log(*rows):
        return [{"what": w, "robot": r} for w, r in rows]
    assert pick_judge.left_in_place(log(("put_aside_failed", "pode1"), ("put_aside", "pode1"))) == []  # 다시 해서 옮김
    assert pick_judge.left_in_place(log(("put_aside", "pode1"), ("put_aside_failed", "pode2"))) == ["pode2"]


def test_a_record_that_starts_late_or_ends_early_is_a_gap():
    whole = track([(0, 0.0), (5, 0.0)])
    assert pick_judge.widest_gap({"pode1": whole, "pode2": whole}) == pytest.approx(0.04)
    assert pick_judge.widest_gap({"pode1": whole, "pode2": [p for p in whole if p[0] >= 1.0]}) == pytest.approx(1.0)
    assert pick_judge.widest_gap({"pode1": whole, "pode2": [p for p in whole if p[0] <= 3.0]}) == pytest.approx(2.0)
    assert pick_judge.widest_gap({"pode1": whole, "pode2": []}) == math.inf


def grow(path, *rows):
    with open(path, "a", encoding="utf-8") as f:
        f.writelines(json.dumps(r) + "\n" for r in rows)


def test_the_leg_a_robot_drives_now_is_read_from_the_record(tmp_path):
    """12-24 R1 · R3의 차례 그대로: 주문을 이어 붙인 뒤에도 로봇은 앞의 계획기 구간을 마저 달린다."""
    path = tmp_path / "fleet_record.jsonl"
    watch = holdwatch.HoldWatch(path)

    def order(goal, update, *legs):
        return {"t": 1.0, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": goal, "order_id": "pode1-1", "update_id": update,
                "base": [{"seq_id": k, "mode": m} for k, m in legs], "horizon": [{"seq_id": 9, "mode": "nav_goal"}]}

    def told(goal, done):
        return {"t": 1.1, "in": "on_move_feedback", "args": ["pode1", goal, done, False, "", 0.3]}
    assert not watch.planning("pode1")
    grow(path, order(1, 0, (1, "follow_path"), (2, "nav_goal")))
    assert not watch.planning("pode1")  # 아직 어디인지 모른다
    grow(path, told(1, 0))
    assert not watch.planning("pode1")
    grow(path, told(1, 1))
    assert watch.planning("pode1") and not watch.planning("pode2")
    grow(path, order(4, 1, (3, "follow_path")), {"t": 1.2, "in": "on_move_result", "args": ["pode1", 1, False, "SUPERSEDED", 1]})
    assert not watch.planning("pode1")
    grow(path, told(4, 1))
    assert watch.planning("pode1")
    grow(path, told(4, 2))
    assert not watch.planning("pode1")
    grow(path, {"t": 2.0, "out": "MoveCmd", "robot": "pode1", "goal_id": 5, "mode": "nav_goal"}, told(5, 0))
    assert watch.planning("pode1")
    grow(path, {"t": 2.1, "in": "on_move_result", "args": ["pode1", 5, False, "NAV_ABORTED", 0]})
    assert not watch.planning("pode1")
    grow(path, {"t": 2.2, "out": "RetreatCmd", "robot": "pode1", "goal_id": 6}, told(6, 0))
    assert not watch.planning("pode1") and watch.held() == set()


@pytest.mark.parametrize(("said", "there"), [(None, False), ((0.62, 0.54, 0.5), False), ((1.129, 0.707, 0.01), True), ((1.129, 0.707, 0.2), False), ((1.129, 0.707, math.tau), True)])
def test_a_robot_is_moved_only_after_it_reports_the_new_pose(said, there):
    assert caselib.near_pose(said, (1.13, 0.709, 0.0)) is there


class Stage:
    """try_case가 부르는 것만 흉내 낸 판: 무엇을 어떤 차례로 했는지 남긴다."""

    def __init__(self, pick, case):
        self.did, self.t, self.said, self.isolated, self.carriers = [], 0.0, {}, {}, ["pode1"]
        self.cases, self.agent = {"Z": case}, self
        self.free = self.leg = True
        for name in ("try_case", "let_go"):
            setattr(self, name, getattr(pick.Picker, name).__get__(self))
        self.believed = pick.Picker.believed

    def now(self):
        return self.t

    def held(self):
        return set()

    def pose(self, r):
        return 1.0, 0.6, 0.3

    def speed(self, r, over):
        return 0.0

    def to_q2(self, r):
        return True

    def right_leg(self, case, r):
        return self.leg

    def room(self, case, r):
        return self.free

    def freeze(self, who):
        self.did.append(("freeze", who))

    def log(self, row):
        self.did.append((row["what"],))

    def initialpose(self, r, x, y, yaw, var_xy=0.0004, var_yaw=0.0025):
        self.did.append(("tell", round(x, 3), round(y, 3)))

    def place(self, f, case, r):
        self.did.append(("place",))
        return self.free


@pytest.mark.parametrize(("reports", "changes", "end"), [
    (True, None, [("place",)]),  # 로봇이 새 자리를 보고한 뒤에 옮긴다
    (False, None, [("tell", 1.0, 0.6), ("gave_up_after_telling",)]),  # 끝내 보고하지 않으면 참 자리로 되돌려 알리고 놓아준다
    (True, "leg", [("tell", 1.0, 0.6), ("gave_up_after_telling",)]),  # 그사이 구간이 바뀌었다
    (True, "free", [("place",), ("tell", 1.0, 0.6), ("gave_up_after_telling",)])])  # 그사이 자리가 찼다
def test_the_robot_is_told_first_and_moved_when_it_says_so(reports, changes, end):
    pick = pytest.importorskip("pick")  # rclpy가 있는 곳에서만
    s, f = Stage(pick, {"pose": [1.13, 0.695, 0], "believed": [0.0, 0.014]}), {"kind": "Z"}
    s.said["pode1"] = (1.0, 0.6, 0.3)
    assert not s.try_case(f) and s.did == [("freeze", "pode1")]
    s.t = 0.6
    assert not s.try_case(f) and s.did[1:] == [("tell", 1.13, 0.709)]
    s.t = 1.2
    assert not s.try_case(f) and len(s.did) == 2  # 아직 옛 자리를 보고한다: 옮기지 않는다
    if reports:
        s.said["pode1"] = (1.131, 0.708, 0.01)
    if changes:
        setattr(s, changes, False)
    s.t = 1.7 if reports else 3.2
    assert s.try_case(f) is (end == [("place",)])
    assert s.did[2:] == end
    if end != [("place",)]:  # 되돌린 자리를 쓸 때까지 세워 둔다. 옛 보고가 참 자리와 같아도 일찍 놓지 않는다
        for said, later in (((1.131, 0.708, 0.01), 0.1), ((1.0, 0.6, 0.3), pick.TELL_S - 0.2)):
            s.said["pode1"], s.t = said, s.t + later
            assert not s.try_case(f) and s.did[-1] == ("gave_up_after_telling",)
        s.t += 0.2
        assert not s.try_case(f) and s.did[-1] == ("freeze", "")
    assert not f["hold"] and not f["told"] and not f.get("undo")
