"""지금 에이전트가 맡고 있는 로봇과, 로봇마다 지금 달리는 구간의 방식(ROS 없음). 사건 구독은 놓칠 수 있어, 관제가 줄마다 바로 쓰는
fleet_record.jsonl을 이어 읽는다."""
import json

TAKEN, DONE = "AGENT_TRIGGER", ("AGENT_SOLVED", "AGENT_HANDOFF", "AGENT_RELEASED")
PLANNER = "nav_goal"  # 로봇의 계획기가 길을 만드는 구간. 나머지(follow_path · retreat)는 관제가 준 길을 따른다
READ = (b'"AGENT_', b'"MoveOrderCmd"', b'"MoveCmd"', b'"RetreatCmd"', b'"on_move_feedback"', b'"on_move_result"')


class HoldWatch:
    def __init__(self, path):
        self.path, self.at, self.rest, self.robots = path, 0, b"", set()
        self.goals = {}  # 로봇 -> (마지막 goal, 그 goal의 구간들 {차례: 방식})
        self.orders = {}  # (로봇, 주문) -> 구간들. 주문을 이어 붙여도(update_id) 앞 구간을 아직 달리고 있을 수 있다
        self.done = {}  # 로봇 -> (goal, 끝낸 마지막 차례)

    def held(self):
        self.read()
        return set(self.robots)

    def planning(self, robot):
        """로봇이 지금 계획기 구간을 달리는가. 로봇이 이 goal에서 어디까지 끝냈는지 아직 알리지 않았으면 거짓."""
        self.read()
        goal, legs = self.goals.get(robot, (None, {}))
        at, done = self.done.get(robot, (None, 0))
        return goal is not None and at == goal and legs.get(done + 1) == PLANNER

    def read(self):
        if not self.path.exists():
            return
        with open(self.path, "rb") as f:
            f.seek(self.at)
            got = f.read()
        self.at += len(got)
        *lines, self.rest = (self.rest + got).split(b"\n")  # 쓰는 도중인 마지막 줄은 다음에
        for line in lines:
            if any(word in line for word in READ):
                self.take(json.loads(line))

    def take(self, r):
        what = r.get("out") or r.get("in")
        if what == "EventOut":
            if r["code"] == TAKEN:
                self.robots.add(r["robot"])
            elif r["code"] in DONE:
                self.robots.discard(r["robot"])
        elif what == "MoveOrderCmd":
            legs = self.orders.setdefault((r["robot"], r["order_id"]), {})
            legs.update({s["seq_id"]: s["mode"] for s in r["base"]})
            self.goals[r["robot"]] = (r["goal_id"], legs)
        elif what in ("MoveCmd", "RetreatCmd"):  # 구간이 하나인 goal
            self.goals[r.get("robot")] = (r.get("goal_id"), {1: r.get("mode", "follow_path") if what == "MoveCmd" else "retreat"})
        elif what == "on_move_feedback":
            self.done[r["args"][0]] = (r["args"][1], r["args"][2])
        elif what == "on_move_result" and self.goals.get(r["args"][0], (None,))[0] == r["args"][1]:
            self.goals.pop(r["args"][0])
