"""비교 장면의 순수 계산 (ROS · Gazebo 없이 시험한다): 사람의 걸음, 판마다의 난수, 채점.

사람의 걸음은 Isaac 판(learning/store_arena/mover_spec.py의 S+)과 같다: 틈에서 기다리다가 로봇이 경로로 d 안에 오면 나와
통로를 건너고, 끝마다 pause를 쉬며 오간다. 양보하지 않는다. along은 lite_env.py의 "마주 걸어오는 사람"이다.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass

R, H = 0.04, 0.25  # 사람 원기둥
SPEED = (0.05, 0.12)  # m/s, mover_spec.SPLUS_SPEED_MPS
GAP_A, GAP_B = (1.139, 0.384), (1.139, 0.694)  # 틈 안, 통로 건너편 (splus_routes가 통로 경로에 주는 값)
PARK = (5.0, 5.0)


@dataclass(frozen=True)
class Draw:
    speed: float
    pause: float
    d: float  # 로봇이 이만큼 앞에 오면 출발
    side: float  # along: 길에서 왼쪽으로 치우친 거리
    s0: float  # along: 출발 자리 (0.9 m 넘는 곳에서 0 ~ 1)


def draw(scene: str, repeat: int, seed: int) -> Draw:
    """방식과 상관없이 같은 번호의 판은 같은 사람을 만난다."""
    g = random.Random(f"{scene}/{repeat}/{seed}")
    return Draw(g.uniform(*SPEED), g.uniform(0.0, 1.0), g.uniform(0.4, 1.0), g.uniform(-0.08, 0.08), g.random())


def lengths(path):
    s = [0.0]
    for a, b in zip(path, path[1:], strict=False):
        s.append(s[-1] + math.dist(a, b))
    return s


def at(path, cum, s):
    """호장 s의 자리와 접선."""
    for k in range(1, len(path)):
        if s <= cum[k] or k == len(path) - 1:
            a, b, n = path[k - 1], path[k], max(cum[k] - cum[k - 1], 1e-9)
            f = min(max((s - cum[k - 1]) / n, 0.0), 1.0)
            u = ((b[0] - a[0]) / n, (b[1] - a[1]) / n)
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])), u
    raise ValueError("empty path")


class Cross:
    def __init__(self, dr: Draw, path):
        self.dr, self.t, self.wait = dr, 0.0, True
        self.leg = math.dist(GAP_A, GAP_B) / dr.speed
        cum = lengths(path)
        self.path, self.cum = path, cum
        # 길이 사람의 줄과 처음 만나는 호장
        self.s_gap = next((cum[k] for k in range(1, len(path)) if (path[k - 1][0] - GAP_A[0]) * (path[k][0] - GAP_A[0]) <= 0
                           and GAP_A[1] < path[k][1] < GAP_B[1] + 0.06), None)
        if self.s_gap is None:
            raise ValueError("the path does not cross the person's line")

    def step(self, dt, robot, s_robot):
        if self.wait and self.s_gap - s_robot <= self.dr.d:
            self.wait = False
        if not self.wait:
            self.t += dt

    def pose(self):
        """(x, y, vx, vy)."""
        cycle = 2 * (self.leg + self.dr.pause)
        tau = self.t % cycle
        v, y0, y1 = self.dr.speed, GAP_A[1], GAP_B[1]
        if self.wait or tau >= 2 * self.leg + self.dr.pause:
            return (*GAP_A, 0.0, 0.0)
        if tau < self.leg:
            return GAP_A[0], y0 + v * tau, 0.0, v
        if tau < self.leg + self.dr.pause:
            return (*GAP_B, 0.0, 0.0)
        return GAP_A[0], y1 - v * (tau - self.leg - self.dr.pause), 0.0, -v


class Along:
    def __init__(self, dr: Draw, path):
        self.dr, self.path, self.cum = dr, path, lengths(path)
        if self.cum[-1] < 1.0:
            raise ValueError("the path is too short for an oncoming person")
        s = 0.9 + dr.s0 * (self.cum[-1] - 0.9)
        while math.dist(at(path, self.cum, s)[0], path[0]) < 0.6 and s < self.cum[-1]:  # 돌아오는 줄이 출발점 옆일 때
            s += 0.05
        self.s = s

    def step(self, dt, robot, s_robot):
        self.s -= self.dr.speed * dt

    def pose(self):
        if self.s < 0.0:
            return (*PARK, 0.0, 0.0)  # 로봇의 출발점까지 가면 사라진다
        (x, y), u = at(self.path, self.cum, self.s)
        v = self.dr.speed
        return x - self.dr.side * u[1], y + self.dr.side * u[0], -v * u[0], -v * u[1]


class Nobody:
    def __init__(self, dr, path):
        pass

    def step(self, dt, robot, s_robot):
        pass

    def pose(self):
        return (*PARK, 0.0, 0.0)


PEOPLE = {"cross": Cross, "along": Along, "none": Nobody}


class Progress:
    """로봇이 길을 따라 온 거리: 가까운 곳에서 앞으로만 찾는다."""

    def __init__(self, path):
        self.path, self.cum, self.k = path, lengths(path), 0

    def step(self, xy, ahead_m: float = 0.5):
        best = math.inf
        for k in range(self.k, len(self.path)):
            if self.cum[k] > self.cum[self.k] + ahead_m:
                break
            d = math.dist(self.path[k], xy)
            if d < best - 1e-9:
                best, at_k = d, k
        self.k = at_k
        return self.cum[self.k]


# ---- 채점 (참 위치) ----
NEAR_M, COS, MOVING, SLOW = 1.0, 0.3, 0.01, 0.5  # person_pilot.PersonMeter


def reaction(rows, cap=0.12):
    """rows [(t, 로봇 xy, 사람 (x, y, vx, vy), 보낸 v)] → 사람이 다가오기 시작한 뒤 속도 명령이 최고의 절반 밑으로 떨어질 때까지 [s].
    다가온 적이 없으면 None, 반응하지 않았으면 inf."""
    start = None
    for t, xy, (px, py, vx, vy), v in rows:
        dx, dy = xy[0] - px, xy[1] - py
        near, speed = math.hypot(dx, dy), math.hypot(vx, vy)
        if start is None and near < NEAR_M and speed > MOVING and dx * vx + dy * vy > COS * near * speed:
            start = t
        if start is not None and v < SLOW * cap:
            return t - start
    return None if start is None else math.inf
