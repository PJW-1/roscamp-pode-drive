"""로봇을 막힌 자리에 옮겨 놓는 고장. 브리지가 부르고, ROS와 Isaac 없이 시험한다.

값과 차례는 feat/agent-recovery 24c4a166b의 results/2026-12-22/agent_pick(cases.yaml, pick.py)을 따른다:
바퀴를 막고, 0.5 s 뒤 멈춘 것을 보고 옮기고, 믿는 자리를 AMCL에 알리고(0, 0.5, 1.0 s), 옮긴 뒤 2 s 동안 더 막는다.
다른 것은 넣는 때뿐이다: 원본은 그 자리 0.45 m 안을 지날 때 옮기지만 우리 첫 이동은 0.51 m까지만 가까워진다.
그래서 칸에서 나와 Nav2 다리(E-3에서 Q2)를 동쪽으로 달리기 시작한 때 옮긴다.

    python fault.py P1 pode1      손으로 짠 행동 목록(hand.patch를 얹은 빌드가 읽는 hand.json)
"""

import json
import math
import sys

CASES = {"P1": dict(
    pose=(0.606, 0.704, math.radians(-6)), believed=(0.045, 0.010),
    hand=[["back_up", {"distance_m": 0.12}], ["relocalize", {}], ["back_up", {"distance_m": 0.08}]])}
LEG_X = 0.05  # m, 시작 자리에서 동쪽으로 이만큼 나가면 Nav2 다리를 달리는 중이다
MOVING, STILL = 0.04, 0.01  # m/s
STOP_S, GIVE_UP_S, TELL_S, THAW_S = 0.5, 1.5, (0.0, 0.5, 1.0), 2.0


class Fault:
    def __init__(self, name: str, start):
        case = CASES[name]
        self.name, self.start, self.pose = name, start, case["pose"]
        self.told = (self.pose[0] + case["believed"][0], self.pose[1] + case["believed"][1], self.pose[2])
        self.held = self.placed = self.released = self.at = None
        self.tells = []

    def step(self, t: float, here, speed: float):
        """(바퀴를 막을까, 로봇을 옮길 자리, AMCL에 알릴 자리). 뒤의 둘은 할 일이 없으면 None."""
        if self.released is not None:
            return False, None, None
        if self.placed is None:
            if self.held is None:
                if here[0] - self.start[0] < LEG_X or speed <= MOVING:
                    return False, None, None
                self.held = t
            waited = t - self.held + 1e-6
            if waited < STOP_S or abs(speed) > STILL:
                if waited > GIVE_UP_S:  # 서지 않는다: 놓아주고 다시 기다린다
                    self.held = None
                return self.held is not None, None, None
            self.placed, self.at, self.tells = t, self.pose, [t + s for s in TELL_S]
        move = self.pose if self.placed == t else None
        tell = None
        while self.tells and t + 1e-6 >= self.tells[0]:
            self.tells.pop(0)
            tell = self.told
        if t + 1e-6 >= self.placed + THAW_S:
            self.released = t
            return False, None, tell
        return True, move, tell

    def record(self) -> dict:
        return {"case": self.name, "spot": self.pose, "told": self.told, "held_at": self.held,
                "placed_at": self.placed, "released_at": self.released}


def hand(name: str, robot: str) -> dict:
    return {robot: CASES[name]["hand"]}


if __name__ == "__main__":
    print(json.dumps(hand(*sys.argv[1:])))
