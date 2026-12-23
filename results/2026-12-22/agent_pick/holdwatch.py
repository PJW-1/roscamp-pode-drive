"""지금 에이전트가 맡고 있는 로봇(ROS 없음). 사건 구독은 놓칠 수 있어, 관제가 줄마다 바로 쓰는 fleet_record.jsonl을 이어 읽는다."""
import json

TAKEN, DONE = "AGENT_TRIGGER", ("AGENT_SOLVED", "AGENT_HANDOFF", "AGENT_RELEASED")


class HoldWatch:
    def __init__(self, path):
        self.path, self.at, self.rest, self.robots = path, 0, b"", set()

    def held(self):
        if self.path.exists():
            with open(self.path, "rb") as f:
                f.seek(self.at)
                got = f.read()
            self.at += len(got)
            *lines, self.rest = (self.rest + got).split(b"\n")  # 쓰는 도중인 마지막 줄은 다음에
            for line in lines:
                if b'"AGENT_' not in line:
                    continue
                r = json.loads(line)
                if r.get("out") == "EventOut" and r["code"] == TAKEN:
                    self.robots.add(r["robot"])
                elif r.get("out") == "EventOut" and r["code"] in DONE:
                    self.robots.discard(r["robot"])
        return set(self.robots)
