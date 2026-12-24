# ---- 사람 회피의 두뇌(person_dodge): 스캔 · 검출 · 길을 받아 스텝마다 (v, w)와 대응을 낸다. ROS 없이 돈다 ----
"""feat/person-fusion-2026-12-23의 learning/store_arena/pilot_live.py(비교 판의 table 방식)를 로봇 한 대용 numpy로 옮긴 것.
자세는 (x, y, yaw), 시각은 초. 사람은 처음 map에 맞춘 odom 틀에서 추적하고, 길 · 벽과 견줄 때만 지금 map으로 옮긴다
(위치 추정이 고쳐질 때 추적이 튀지 않게). odom은 오래 달리면 map과 벌어지므로 ANCHOR 넘게 벌어지면 틀을 다시 맞춘다.
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from pode_fsm import person_follow as pf
from pode_fsm.person_table import GO, PersonTable, TableCfg, box_gap, roll, track

FOLLOW_M = 0.10 - 1e-9  # 길에서 이만큼 앞의 점을 본다. 점 간격의 배수라 반올림에 따라 한 칸 앞뒤가 바뀌지 않게 조금 뺀다
PATH_STEP_M = 0.025
CLEAR_S, CLEAR_M = 1.0, 0.02  # 길을 따라가는 앞을 살피는 시간과 틈
RAYS = 360  # 덩어리 묶기(gap_rays)와 표의 부채꼴이 이 수를 전제로 한다
KINDS = ("person", "object", "robot")  # 이름 없는 덩어리(unknown)는 놓침과 같다
ANCHOR = (0.05, 0.05)  # m, rad: 추적의 틀이 map과 이보다 벌어지면 추적이 없을 때 다시 맞춘다. 두 배면 추적 중에도


# ---- 자세 계산 ----
def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def rotation(yaw: float):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(((c, -s), (s, c)))


def resample(points, step: float = PATH_STEP_M):
    """점 사이가 step인 길 (M, 2)과 호장 (M,). 겹친 점은 뺀다. 길이 한 점뿐이면 None."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(p):
        p = p[np.concatenate(([True], np.hypot(*(p[1:] - p[:-1]).T) > 1e-4))]
    if len(p) < 2:
        return None
    s = np.concatenate(([0.0], np.hypot(*(p[1:] - p[:-1]).T).cumsum()))
    at = np.linspace(0.0, s[-1], max(2, round(s[-1] / step) + 1))
    k = np.clip(np.searchsorted(s, at, side="right"), 1, len(p) - 1)
    q = p[k - 1] + ((at - s[k - 1]) / (s[k] - s[k - 1]))[:, None] * (p[k] - p[k - 1])
    return q, np.concatenate(([0.0], np.hypot(*(q[1:] - q[:-1]).T).cumsum()))


def boxes_from_grid(data, width: int, height: int, res: float, x0: float, y0: float, occupied: int = 65):
    """점유 격자의 찬 칸을 겹치지 않는 축정렬 상자 (B, 4)로 묶는다: 같은 가로 구간이 이어지는 줄끼리."""
    grid = np.asarray(data, dtype=np.int16).reshape(height, width) >= occupied
    out, live = [], {}
    for j in range(height + 1):
        row = np.concatenate(([False], grid[j], [False])) if j < height else np.zeros(width + 2, dtype=bool)
        edge = np.flatnonzero(row[1:] != row[:-1])
        runs = {(int(a), int(b)) for a, b in zip(edge[::2], edge[1::2], strict=True)}
        for run in [r for r in live if r not in runs]:
            out.append((run[0], live.pop(run), run[1], j))
        for run in runs - live.keys():
            live[run] = j
    return np.array(out, dtype=float).reshape(-1, 4) * res + (x0, y0, x0, y0)


# ---- 한 스텝의 답 ----
@dataclass(frozen=True)
class Answer:
    v: float = 0.0
    w: float = 0.0
    mode: str = GO
    help: bool = False  # 기다릴 만큼 기다렸거나 갈 곳이 없음
    engaged: bool = False  # 길을 가로지르는 사람의 띠를 지나는 중(여기서는 규칙이 끝까지 몬다)
    person: tuple[float, float] | None = None  # 추적한 사람 중심(map 틀)
    unseen_s: float = math.inf  # 카메라가 마지막으로 사람이라고 본 뒤 지난 시간
    guess: bool = False  # 카메라는 말하지 않았고 라이다의 움직임만으로 사람으로 본 것
    began: float = 0.0  # 그 추적을 시작한 시각(같은 추적인지 가리는 데 쓴다)


class PersonPilot:
    def __init__(self, boxes, dt: float = 0.05, cap: float = 0.12, cfg: TableCfg | None = None, bounds=None, movers: bool = False,
                 still_s: float = 0.0):
        """boxes (B, 4): 지도의 벽 · 진열대. bounds: 가만히 있는 것을 외울 넓이(기본: 상자들의 둘레).
        movers: 카메라가 말하지 않은 움직이는 덩어리도 사람으로 본다. still_s: 그런 것이 이만큼 멈춰 있으면 놓는다(0: 놓지 않는다)."""
        self.boxes = np.asarray(boxes, dtype=float).reshape(-1, 4)
        if bounds is None:
            bounds = (*self.boxes[:, :2].min(0), *self.boxes[:, 2:].max(0))
        self.follow = pf.ScanFollow(pf.StillMap(bounds), pf.FollowParams(movers=movers, mover_still_s=still_s))
        self.table = PersonTable(dt, self.boxes, cfg)
        self.cap = float(cap)
        self._rays = None  # 스캔을 고른 줄로 다시 뽑는 표. 라이다가 같으면 그대로 쓴다
        self.robots: list[tuple[float, float]] = []  # 다른 로봇이 알린 자리(map 틀)
        self.reset()

    def reset(self) -> None:
        self.follow.reset()
        self.table.reset()
        self.t0 = self.fix = self.path = self.seen = None  # t0: 처음 map → odom. fix: 추적의 틀 → 지금 map
        self.points = np.full((RAYS, 2), 1e6)  # 마지막 스캔, 추적의 틀

    # ---- 추적의 틀 ----
    def _frame(self, odom, map_) -> None:
        want = compose(map_, inverse(odom))
        if self.t0 is None:
            self.t0 = want
            return
        d = compose(want, inverse(self.t0))  # 새 틀 = d · 옛 틀
        far = max(math.hypot(d[0], d[1]) / ANCHOR[0], abs(math.remainder(d[2], math.tau)) / ANCHOR[1])
        if far <= (2.0 if self.follow.has else 1.0):
            return
        turn, move = rotation(d[2]), np.array(d[:2])
        self.follow.shift(turn, move)
        self.points = self.points @ turn.T + move
        self.t0 = want
        if self.fix is not None:
            self.fix = compose(self.fix, inverse(d))

    # ---- 입력 ----
    def set_path(self, points: Sequence[Sequence[float]], new: bool = True, near: bool = False) -> bool:
        """map 틀의 길. new: 목표가 바뀜(표의 상태를 지운다). near: 로봇이 길의 처음에 있다(되돌아오는 길에서 먼 줄을 고르지 않게)."""
        got = resample(points)
        if got is None:
            self.path = None
            return False
        self.path, self.cum = got
        self.prog, self.fresh = 0, not near  # 첫 스텝에는 길 전체에서 가장 가까운 점을 찾는다
        if new:
            self.table.reset()
        return True

    def scan(self, t: float, odom, map_, ranges, a0: float, da: float, lidar) -> None:
        """odom · map_: 찍은 때의 로봇 자세, lidar: 로봇에서 본 라이다 자리."""
        self._frame(odom, map_)
        base = compose(self.t0, odom)
        r = np.asarray(ranges, dtype=float)
        pick, near, rel = self._even(len(r), a0, da, lidar[2])
        r = np.where(near, r[pick], math.inf) if len(r) else np.full(RAYS, math.inf)  # 라이다가 안 보는 쪽은 빈 것으로
        r = np.where(np.isfinite(r) & (r > 0.05), r, math.inf)
        far = np.where(np.isfinite(r), r, 1e6)

        def at(pose):
            o, a = compose(pose, lidar), rel + pose[2]
            return np.array(o[:2]) + far[:, None] * np.stack((np.cos(a), np.sin(a)), -1), np.array(o[:2])

        pts, origin = at(base)
        ok = pf.unexplained(r, at(map_)[0], self.boxes, self.robots, self.follow.p)
        ok = self.follow.moving_only(pts, ok, r, origin, base[2])
        self.follow.scan(t, pf.cluster_points(r, pts, ok, self.follow.p), origin)
        self.points = pts

    def _even(self, n: int, a0: float, da: float, yaw: float):
        """-180도부터 고른 RAYS 줄마다 각이 가장 가까운 점의 (번호, 쓸 수 있는지, 각). cluster_points는 각도 순서를 쓴다."""
        key = (n, a0, da, yaw)
        if self._rays is None or self._rays[0] != key:
            rel = a0 + da * np.arange(n) + yaw
            want = -math.pi + 2 * math.pi / RAYS * np.arange(RAYS)
            if n:
                off = np.abs(np.mod(want[:, None] - rel[None] + math.pi, 2 * math.pi) - math.pi)
                pick = off.argmin(-1)
                got = pick, off[np.arange(RAYS), pick] <= max(math.pi / RAYS, abs(da)), rel[pick]
            else:
                got = np.zeros(RAYS, dtype=int), np.zeros(RAYS, dtype=bool), want
            self._rays = key, got
        return self._rays[1]

    def det(self, t: float, odom, items) -> None:
        """카메라 검출 (종류, x, y): 찍은 때의 로봇 틀, odom: 찍은 때의 자세."""
        named = sorted((d for d in items if d[0] in KINDS), key=lambda d: math.hypot(d[1], d[2]))
        if self.t0 is None or not named:
            return
        base = compose(self.t0, odom)
        xy = np.array([compose(base, (x, y, 0.0))[:2] for _, x, y in named])
        self.follow.labels(t, xy, np.array([k == "person" for k, _, _ in named]), np.array(base[:2]))

    # ---- 제어 ----
    def pace(self, dt: float) -> None:
        """다음 스텝까지 지난 시간. 박자가 느려져도 기다린 시간이 맞게 센다."""
        self.table.dt = self.table.band.dt = float(dt)

    def clear_ahead(self, map_, v: float, w: float) -> bool:
        """(v, w)로 CLEAR_S 동안 가도 라이다에 보이는 것(지도에 없는 상자도)에 CLEAR_M 안으로 다가가지 않는지."""
        c = self.table.cfg
        turn, move = rotation(self.fix[2]), np.array(self.fix[:2])
        who = self.seen if self.seen is not None else (0.0, 0.0)
        sx, sy = self.table.static_points(self.points @ turn.T + move, np.array(map_[:2]), map_[2], np.array(who), self.seen is not None)
        x, y, a = roll(v, w, np.arange(1, 6)[:, None] * CLEAR_S / 5)
        now = float(box_gap(sx, sy, 0.0, 0.0, 0.0, c).min())
        return float(box_gap(sx, sy, x, y, a, c).min()) >= min(CLEAR_M, now - 0.002)

    def step(self, t: float, odom, map_) -> Answer:
        self._frame(odom, map_)
        pos, vel, known, unseen = self.follow.fitted(t)
        fix = compose(map_, inverse(compose(self.t0, odom)))
        if self.fix is not None:  # 위치 추정이 고쳐진 만큼 표가 기억한 자리도 옮긴다
            d = compose(fix, inverse(self.fix))
            self.table.shift(rotation(d[2]), np.array(d[:2]))
        self.fix = fix
        turn, move = rotation(fix[2]), np.array(fix[:2])
        pos, vel = turn @ pos + move, turn @ vel
        self.seen = (float(pos[0]), float(pos[1])) if known else None
        seen = dict(person=self.seen, unseen_s=unseen, guess=known and not self.follow.named(), began=self.follow.start)
        if self.path is None:
            return Answer(**seen)
        xy = np.array(map_[:2], dtype=float)
        base = track(self._bearing(xy, map_[2]), self.cap)
        if not known and self.table.anchor is None:
            return Answer(*base, **seen)  # 사람을 본 적이 없으면 표는 바뀌는 것이 없다
        v, w = self.table.step(base, self.path, self.cum, self.prog, xy, map_[2], self.cap, pos, vel, known,
                               self.points @ turn.T + move)
        return Answer(v, w, self.table.mode, self.table.help, self.table.passing, **seen)

    def _bearing(self, xy, yaw: float) -> float:
        """길에서 FOLLOW_M 앞 점의 방위. 진행점은 앞으로만 간다."""
        window = len(self.path) if self.fresh else 21
        self.fresh = False
        near = np.hypot(*(self.path[self.prog:self.prog + window] - xy).T)
        self.prog += int(near.argmin())
        k = min(int(np.searchsorted(self.cum, self.cum[self.prog] + FOLLOW_M)), len(self.path) - 1)
        d = self.path[k] - xy
        return math.atan2(d[1], d[0]) - yaw
