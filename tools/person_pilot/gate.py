"""속도 명령 관문의 순수 계산 (ROS 없이 시험한다). 방식(arm)마다 로봇에 보낼 (v, w)를 고른다.

  nav      Nav2의 명령 그대로 (돌아가는 길, 비교의 바닥)
  stop3    지금 방식: 로봇의 PersonMoves(3초 서기)를 그대로 돌리고, 그것이 서라는 동안 Nav2의 명령을 0으로 막는다
  predict  Nav2의 명령 그대로 + 추적한 사람의 앞으로 자리를 costmap에 넣는다
  table    대응표 규칙(learning/store_arena/pilot_live.py)의 명령. Nav2의 명령은 쓰지 않는다
  policy   학습한 정책의 명령 (pilot_live.py가 낸다)
  hold     서 있음: 판과 판 사이. 어느 방식이든 이 상태에서 같은 순간에 출발한다
"""
from __future__ import annotations

import math

ARMS = ("nav", "stop3", "predict", "table", "policy")
HOLD = "hold"
OWN = ("table", "policy")  # 우리 쪽이 모는 방식
ACC = 2.0  # m/s^2, rad/s^2 (learning/goal_reach/task_spec.ActionLimits)
PREDICT_S, PREDICT_STEP_S = 2.0, 0.25
CIRCLE = 8


def limit(now, target, dt):
    """명령의 변화율 제한 (Isaac env와 같음)."""
    d = ACC * dt
    return tuple(a + max(-d, min(d, b - a)) for a, b in zip(now, target, strict=True))


def predicted_points(person, r=0.04, seconds=PREDICT_S, step=PREDICT_STEP_S):
    """추적한 사람(x, y, vx, vy)이 지금부터 seconds까지 있을 자리의 점들: 원 둘레와 가운데."""
    if person is None:
        return []
    x, y, vx, vy = person
    out = []
    for k in range(round(seconds / step) + 1):
        cx, cy = x + vx * step * k, y + vy * step * k
        out.append((cx, cy))
        out += [(cx + r * math.cos(2 * math.pi * i / CIRCLE), cy + r * math.sin(2 * math.pi * i / CIRCLE)) for i in range(CIRCLE)]
    return out


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class PoseLog:
    """odom의 자세를 시각으로 찾는다 (사이는 곧게 잇는다)."""

    def __init__(self, keep_s: float = 3.0):
        self.keep_s, self.rows = keep_s, []

    def add(self, t, pose):
        if self.rows and t <= self.rows[-1][0]:
            if t < self.rows[-1][0] - 1.0:  # 시뮬 시계가 처음으로 돌아감
                self.rows = []
            else:
                return
        self.rows.append((t, pose))
        while self.rows[0][0] < t - self.keep_s:
            self.rows.pop(0)

    def at(self, t):
        if not self.rows:
            return None
        if t >= self.rows[-1][0]:
            return self.rows[-1][1]
        prev = self.rows[0]
        for row in self.rows:
            if row[0] >= t:
                span = row[0] - prev[0]
                f = 0.0 if span <= 0 else max(0.0, (t - prev[0]) / span)
                a, b = prev[1], row[1]
                turn = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * turn)
            prev = row
        return self.rows[-1][1]


class _Goals:
    """PersonMoves가 부르는 Nav2 목표 다루기. 실제로 거두고 다시 보내는 것은 bench.py가 standing을 보고 한다."""

    def pause(self, g):
        return []

    def send(self, g, now, pose):
        return []


class Stand:
    """로봇의 3초 서기(pode_fsm.person_moves.PersonMoves)를 그대로 돌린다. 켠 값은 실물의 VISION_LINK=1과 같다(기본값)."""

    def __init__(self):
        from pode_fsm.nav_goal import NavGoal
        from pode_fsm.params import FsmParams
        from pode_fsm.person_moves import PersonMoves
        from pode_fsm.person_watch import PersonParams, Seen

        class Host(PersonMoves):
            _recovery, _blocked = None, False

            def __init__(self):
                self.p, self._goals = FsmParams(), _Goals()
                self._person_init(PersonParams(enabled=True))

            @staticmethod
            def _handing_over(g):
                return False

            def _motion_ended(self, now, speed):
                return abs(speed[0]) < self.p.stopped_speed_mps and abs(speed[1]) < self.p.stopped_turn_rps

        self.host, self.seen, self.goal_type = Host(), Seen, NavGoal
        self.goal = None

    def start(self, target, now):
        """새 목표: 지난 판의 상대를 잊는다."""
        from pode_fsm.person_watch import PersonParams
        self.host._person_init(PersonParams(enabled=True))
        self.goal = self.goal_type("bench", "bench", target, now, seq=1)

    def see(self, now, items):
        """items: (종류, x, y) 또는 pode_fsm.vision_msg.to_map의 Seen (map 틀)."""
        self.host.see(now, [self.seen(*d) if isinstance(d, tuple) else d for d in items])

    def plan(self, points):
        self.host.nav_path(points)

    def standing(self, now, pose, speed, obstacle) -> bool:
        if self.goal is None:
            return False
        self.host._watch_person(now, self.goal, pose, speed, obstacle)
        return self.host._hold is not None
