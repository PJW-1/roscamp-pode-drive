"""사람 회피 규칙(person_pilot)을 닫힌 고리로 돌리는 작은 장면들. 원래 코드(torch)와 옮긴 코드(numpy)에 같은 것을 준다.
로봇은 명령을 변화율 한도 안에서 그대로 따르는 점이고, 라이다 · 검출 · 위치 추정의 고침도 여기서 만든다. 판정용이 아니다."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

DT, CAP, ACC, PERSON_R = 0.05, 0.12, 2.0, 0.04
BOUNDS = (-0.1, -0.1, 2.08, 1.08)
# arena_v7의 벽 넷과 진열대
BOXES = np.array([(-0.05, -0.05, 2.03, 0.0), (-0.05, 0.98, 2.03, 1.03), (-0.05, 0.0, 0.0, 0.98), (1.98, 0.0, 2.03, 0.98),
                  (0.654, 0.754, 1.574, 0.794), (0.704, 0.364, 1.014, 0.404), (1.264, 0.364, 1.574, 0.404),
                  (0.24, 0.0, 0.26, 0.1), (0.5, 0.0, 0.52, 0.1)])
MIDDLE = [(0.55, 0.58), (1.75, 0.58)]  # 가운데 통로를 동쪽으로


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


# ---- 사람의 움직임 ----
def pacing(a, b, speed: float, pause: float = 0.0, start: float = 0.0):
    """start초에 a를 떠나 b까지 오가며 끝마다 pause초 쉰다."""
    a, b = np.array(a, dtype=float), np.array(b, dtype=float)
    leg = math.dist(a, b) / speed

    def at(t):
        u = max(t - start, 0.0) % (2 * (leg + pause))
        f = min(u / leg, 1.0) if u < leg + pause else 1.0 - min((u - leg - pause) / leg, 1.0)
        return a + f * (b - a)

    return at


def standing(x, y, leaves: float = math.inf):
    return lambda t: np.array((x, y)) if t < leaves else None


# ---- 장면 ----
@dataclass(frozen=True)
class Scene:
    path: list
    person: object
    start: tuple | None = None
    steps: int = 360
    rays: int = 360
    lidar: tuple = (-0.017, 0.0, 0.0)
    extra: tuple = ()  # 지도에 없는 상자
    robots: tuple = ()
    fixes: dict = field(default_factory=dict)  # 스텝: 그때부터 map 자세에 더해지는 고침(dx, dy, dyaw)
    dropout: float = 0.1  # 1이면 카메라가 한 번도 못 본다
    seed: int = 0
    movers: bool = False  # 카메라가 말하지 않은 움직이는 덩어리도 사람으로 본다


SCENES = {
    # 틈에서 나와 통로를 오가는 사람(판정 장면과 같은 꼴)
    "cross_gap": Scene(MIDDLE, pacing((1.139, 0.31), (1.139, 0.70), 0.06, 0.3, 2.0), steps=500),
    "cross_gap_gz": Scene(MIDDLE, pacing((1.139, 0.31), (1.139, 0.70), 0.10, 0.0, 1.0), rays=640, lidar=(-0.017, 0.0, math.pi),
                          fixes={60: (0.015, -0.01, 0.02), 160: (-0.02, 0.01, -0.03)}, steps=500, seed=1),
    "cross_slow": Scene(MIDDLE, pacing((1.139, 0.45), (1.139, 0.70), 0.04, 1.0, 0.0), steps=600, seed=2),
    # 마주 걸어옴: 물러남 · 피함
    "head_on": Scene(MIDDLE, pacing((1.65, 0.58), (0.5, 0.58), 0.08), steps=400, seed=3),
    "head_on_side": Scene(MIDDLE, pacing((1.65, 0.62), (0.5, 0.62), 0.10), rays=640, steps=400, seed=4),
    "head_on_boxed": Scene([(0.62, 0.58), (1.75, 0.58)], pacing((1.45, 0.58), (0.4, 0.58), 0.09), extra=((0.40, 0.50, 0.50, 0.68),),
                           steps=400, seed=5),
    # 길에 서 있는 사람: 3초 뒤 넘김, 비키면 다시 감
    "stands": Scene(MIDDLE, standing(1.2, 0.60), steps=300, seed=6),
    "stands_then_leaves": Scene(MIDDLE, standing(1.05, 0.56, leaves=6.0), steps=300, seed=7),
    # 길 밖에 서 있는 사람은 지나간다
    "stands_aside": Scene([(0.2, 0.2), (0.2, 0.85), (1.0, 0.87)], standing(0.45, 0.55), steps=400, seed=8),
    # 상자와 다른 로봇이 옆에 있는 통로, 모퉁이를 도는 길
    "corner_boxes": Scene([(0.35, 0.25), (0.35, 0.58), (1.2, 0.58)], pacing((0.9, 0.70), (0.35, 0.45), 0.07, 0.5), extra=((0.55, 0.42, 0.65, 0.52),),
                          robots=((1.5, 0.6),), rays=640, fixes={100: (0.01, 0.02, -0.02)}, steps=500, seed=9),
    # 청소 줄: 갔다가 같은 길로 돌아온다
    "clean_rows": Scene([(0.75, 0.50), (1.55, 0.50), (1.55, 0.62), (0.75, 0.62)], pacing((1.139, 0.31), (1.139, 0.70), 0.05, 0.5, 1.0),
                        steps=700, seed=10),
    # 카메라가 한 번도 못 본 사람(movers): 옆 틈에서 나옴 · 마주 옴 · 청소 줄 옆 · 지도에 없는 상자와 다른 로봇이 있는 모퉁이
    "gap_unseen": Scene([(0.95, 0.58), (1.75, 0.58)], pacing((1.139, 0.31), (1.139, 0.684), 0.06), dropout=1.0, seed=11, movers=True),
    "head_on_unseen": Scene(MIDDLE, pacing((1.65, 0.60), (0.5, 0.60), 0.08), dropout=1.0, seed=12, movers=True),
    "rows_unseen": Scene([(0.9, 0.28), (1.6, 0.28)], pacing((1.139, 0.684), (1.139, 0.31), 0.06), rays=640, dropout=1.0,
                         fixes={90: (0.01, 0.01, -0.005)}, steps=500, seed=13, movers=True),
    "corner_boxes_unseen": Scene([(0.35, 0.25), (0.35, 0.58), (1.2, 0.58)], pacing((0.9, 0.70), (0.35, 0.45), 0.07, 0.5),
                                 extra=((0.55, 0.42, 0.65, 0.52),), robots=((1.5, 0.6),), dropout=0.6, steps=500, seed=14, movers=True),
    # 처음에는 못 보다가 카메라에도 잡힌다
    "cross_gap_movers": Scene(MIDDLE, pacing((1.139, 0.31), (1.139, 0.70), 0.06, 0.3, 2.0), steps=500, seed=15, movers=True),
}


def raycast(origin, angles, boxes, person):
    d = np.stack((np.cos(angles), np.sin(angles)), -1)
    safe = np.where(np.abs(d) < 1e-12, 1e-12, d)
    t0, t1 = (boxes[None, :, :2] - origin) / safe[:, None], (boxes[None, :, 2:] - origin) / safe[:, None]
    enter, leave = np.minimum(t0, t1).max(-1), np.maximum(t0, t1).min(-1)
    r = np.where((enter <= leave) & (enter > 0), enter, np.inf).min(-1)
    if person is not None:
        q = person - origin
        along = d @ q
        off2 = float(q @ q) - along**2
        hit = (along > 0) & (off2 < PERSON_R**2)
        r = np.where(hit, np.minimum(r, along - np.sqrt(np.maximum(PERSON_R**2 - off2, 0.0))), r)
    return np.where(r <= 3.0, r, np.inf)


def play(scene: Scene, pilot, other=None, trace: list | None = None) -> list[tuple]:
    """pilot을 닫힌 고리로 돌려 스텝마다 (v, w, 대응, 넘김, 사람 자리)를 돌려준다. other에는 같은 입력만 주고 답을 견주게 함께 돌려준다.
    trace를 주면 스텝마다 (로봇의 참 자세, 사람의 참 자리)를 담는다."""
    rng = np.random.default_rng(scene.seed)
    noise = rng.normal(size=(scene.steps, 6))
    path = [tuple(map(float, p)) for p in scene.path]
    if scene.start is None:
        d = np.subtract(path[1], path[0])
        true = (*path[0], math.atan2(d[1], d[0]) + 0.1)
    else:
        true = scene.start
    boxes = np.vstack((BOXES, np.array(scene.extra).reshape(-1, 4)))
    to_odom = (0.3, -0.2, 0.5)  # odom은 다른 곳에서 시작한다
    fix, cmd, late, rows = (0.0, 0.0, 0.0), np.zeros(2), [], []
    pilots = [p for p in (pilot, other) if p is not None]
    for p in pilots:
        p.robots(list(scene.robots))
        p.path(path, True)
    for i in range(scene.steps):
        t = 100.0 + i * DT
        fix = scene.fixes.get(i, fix)
        odom = compose(inverse(to_odom), true)
        map_ = compose(true, (*(0.002 * noise[i, :2]), 0.002 * noise[i, 2]))
        map_ = (map_[0] + fix[0], map_[1] + fix[1], map_[2] + fix[2])
        person = scene.person(i * DT)
        while late and late[0][0] <= i:
            _, stamp, at, items = late.pop(0)
            for p in pilots:
                p.det(stamp, at, items)
        if i % 2 == 0:
            o = compose(true, scene.lidar)
            a0, da = -math.pi, 2 * math.pi / scene.rays
            r = raycast(np.array(o[:2]), o[2] + a0 + da * np.arange(scene.rays), boxes, person)
            r = r + 0.003 * rng.normal(size=scene.rays)
            for p in pilots:
                p.scan(t, odom, map_, r, a0, da, scene.lidar)
            if person is not None and rng.random() >= scene.dropout:
                b = compose(inverse(true), (*person, 0.0))
                far = math.hypot(b[0], b[1])
                if abs(math.atan2(b[1], b[0])) < math.radians(31) and far - PERSON_R < 1.0:
                    k = (far - PERSON_R) / far
                    late.append((i + 4, t, odom, [("person", k * b[0] + 0.01 * noise[i, 3], k * b[1] + 0.01 * noise[i, 4])]))
        answers = [p.step(t, odom, map_) for p in pilots]
        rows.append(answers[0] if other is None else tuple(answers))
        if trace is not None:
            trace.append((true, person))
        want = np.array(answers[0][:2])
        cmd = cmd + np.clip(want - cmd, -ACC * DT, ACC * DT)
        mid = true[2] + 0.5 * DT * cmd[1]
        true = (true[0] + DT * cmd[0] * math.cos(mid), true[1] + DT * cmd[0] * math.sin(mid), true[2] + DT * cmd[1])
    return rows


class Ported:
    """옮긴 규칙(pode_fsm.person_pilot)."""

    def __init__(self, movers: bool = False, cfg=None):
        from pode_fsm.person_pilot import PersonPilot

        self.p = PersonPilot(BOXES, DT, CAP, cfg, bounds=BOUNDS, movers=movers)

    def robots(self, points):
        self.p.robots = points

    def path(self, points, new):
        self.p.set_path(points, new)

    def scan(self, *a):
        self.p.scan(*a)

    def det(self, t, odom, items):
        self.p.det(t, odom, items)

    def step(self, t, odom, map_):
        a = self.p.step(t, odom, map_)
        return a.v, a.w, a.mode, a.help, a.person


def summary(rows) -> dict:
    """스텝마다의 답을 줄인 것: 대응이 바뀐 스텝과 10스텝마다의 값."""
    runs = [(i, r[2], bool(r[3])) for i, r in enumerate(rows) if i == 0 or (r[2], r[3]) != (rows[i - 1][2], rows[i - 1][3])]
    return {"modes": [list(r) for r in runs],
            "values": [[round(float(v), 7) for v in (r[0], r[1], *(r[4] or (0.0, 0.0)))] for r in rows[::10]]}
