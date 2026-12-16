"""가짜 로봇팔: 명령마다 FAKE_ARM_MOVE_S초 걸려 움직이고, 받은 명령을 FAKE_ARM_LOG에 한 줄씩 적는다."""
import json
import os
import time


class MyCobot280:
    def __init__(self, port, baud):
        self.seconds = float(os.environ["FAKE_ARM_MOVE_S"])
        self.start = self.goal = [0.0] * 6
        self.t0 = 0.0
        self.log("connect")

    def log(self, name, value=None):
        with open(os.environ["FAKE_ARM_LOG"], "a", encoding="utf-8") as f:
            f.write(json.dumps({"t": time.monotonic(), "cmd": name, "value": value}) + "\n")

    def _now(self):
        s = (time.monotonic() - self.t0) / self.seconds
        if s >= 1.0:
            return self.goal
        return [a + (b - a) * s for a, b in zip(self.start, self.goal, strict=True)]

    def _go(self, name, goal):
        self.start, self.goal, self.t0 = self._now(), list(goal), time.monotonic()
        self.log(name, list(goal))

    def send_coords(self, coords, speed, mode):
        self._go("move", coords)

    def send_angles(self, angles, speed):
        self._go("move", angles)

    def get_coords(self):
        return self._now()

    def get_angles(self):
        return self._now()

    def is_moving(self):
        return int(time.monotonic() - self.t0 < self.seconds)

    def set_gripper_state(self, state, speed):
        self.log("gripper", state)

    def get_gripper_value(self):
        return 50

    def stop(self):
        self.start = self.goal = self._now()
        self.t0 = 0.0
        self.log("stop", self.goal)
