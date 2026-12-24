# ---- 사람 추적(person_dodge): 카메라가 사람이라고 알린 물체를 화면 밖에서도 라이다 덩어리로 이어 간다 ----
"""feat/person-fusion-2026-12-23의 learning/store_arena/scan_follow.py(시뮬에서 합격한 추적기)를 로봇 한 대용 numpy로
옮긴 것. 값과 순서를 바꾸지 않는다. 같은 답을 내는지는 test_person_pilot.py가 원래 코드의 답과 견준다.
movers(카메라가 말하지 않은 움직이는 덩어리도 사람으로 보기)는 기본 끔이고, 합격한 설정에서도 꺼져 있었다. 로봇에서 더한 것은
mover_still_s 하나이고 기본값에서는 원래 추적기 그대로다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# 실물 pode_vision tracks.py의 상수
MEAS_STD, ACCEL_STD, INIT_VEL_STD = 0.05, 0.15, 0.20
MAX_AGE_S, RESET_GAP_S, MIN_SAMPLES, MIN_DURATION_S = 0.5, 0.5, 5, 0.3
GATE, EPS_S = 9.21, 1e-6
H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
R = np.eye(2) * MEAS_STD**2
P0 = np.diag([MEAS_STD**2] * 2 + [INIT_VEL_STD**2] * 2)
NEVER = -1e9
STILL_S = 1.5  # 로봇이 쓰는 mover_still_s. 1.0은 0.045 ~ 0.06 m/s로 걷는 사람도 놓쳤다(처음 잡은 자리가 3 cm쯤 앞서 있다)


@dataclass(frozen=True)
class FollowParams:
    map_margin_m: float = 0.05  # 지도의 벽 · 진열대에서 이 안의 점은 지도로 설명된다(위치 추정 오차 포함)
    robot_margin_m: float = 0.09  # 다른 로봇이 알린 중심에서 이 안의 점은 그 로봇이다
    range_m: float = 1.5
    gap_m: float = 0.06  # 이웃 점이 이보다 떨어지면 다른 덩어리
    gap_rays: int = 3
    min_points: int = 2
    max_width_m: float = 0.25  # 이보다 넓은 덩어리는 사람이 아니다
    last_s: float = 0.15  # 이 시간 안에 잰 것이 있으면 직전에 잰 자리에서 가장 가까운 덩어리를 고른다
    person_r: float = 0.04
    label_m: float = 0.15  # 검출과 추적이 이 안이면 같은 물체
    votes: int = 10  # 종류표에 남기는 최근 검출 수
    votes_min: int = 3
    far_labels: int = 5  # 추적과 다른 한 자리에서 사람 검출이 이만큼 이어지면 그쪽으로 옮긴다
    movers: bool = False  # 카메라가 아직 아무 말도 없는 움직이는 덩어리도 사람으로 본다(옆 · 뒤에서 오는 사람)
    mover_mps: float = 0.04  # 이보다 빠르게
    mover_m: float = 0.05  # 이만큼은 옮겨 갔을 때
    mover_near_m: float = 0.8  # 이 안의 것만
    # 움직임만으로 잡은 것이 이 시간 동안 mover_still_m도 안 움직이면 놓는다(0: 놓지 않는다). 옆을 지나가는 로봇에게는 상자의 가장 가까운 점이
    # 옮겨 가 움직인 것으로 잡히고, 추적은 하나뿐이라 그것을 쥐고 있는 동안 정말 다가오는 사람을 못 본다
    mover_still_s: float = 0.0
    mover_still_m: float = 0.025


# ---- 스캔: 지도 · 다른 로봇으로 설명되지 않는 점을 덩어리로 ----
def rect_distance(p, rects):
    """점 p (R, 2)에서 가장 가까운 축정렬 상자 (B, 4)까지 거리 (R,)."""
    dx = np.maximum(np.maximum(rects[:, 0] - p[:, :1], p[:, :1] - rects[:, 2]), 0.0)
    dy = np.maximum(np.maximum(rects[:, 1] - p[:, 1:], p[:, 1:] - rects[:, 3]), 0.0)
    return np.sqrt(dx * dx + dy * dy).min(-1)


def unexplained(ranges, map_pts, rects, robots, p: FollowParams):
    ok = np.isfinite(ranges) & (ranges <= p.range_m)
    near = np.flatnonzero(ok)
    if len(near):
        q = map_pts[near]
        good = rect_distance(q, rects) > p.map_margin_m
        for x, y in robots:
            good &= np.hypot(q[:, 0] - x, q[:, 1] - y) > p.robot_margin_m
        ok[near] = good
    return ok


def cluster_points(ranges, pts, ok, p: FollowParams):
    """각도 순서의 점을 덩어리로 묶어, 쓸 수 있는 덩어리마다 가장 가까운 점 (C, 2). 처음과 끝 줄은 이어져 있다."""
    idx, n = np.flatnonzero(ok), len(ranges)
    if not len(idx):
        return np.zeros((0, 2))
    q = pts[idx]
    apart = np.hypot(*(q[1:] - q[:-1]).T) > p.gap_m
    cid = np.concatenate(([0], np.cumsum((np.diff(idx) > p.gap_rays) | apart)))
    turn = idx.copy()
    if cid[-1] > 0 and idx[0] + n - idx[-1] <= p.gap_rays and math.dist(q[0], q[-1]) <= p.gap_m:
        tail = cid == cid[-1]
        cid[tail], turn[tail] = 0, idx[tail] - n
    out = []
    for c in range(int(cid.max()) + 1):
        m = np.flatnonzero(cid == c)
        if len(m) < p.min_points:
            continue
        r = ranges[idx[m]]
        k = idx[m][r == r.min()].max()
        lo, hi = turn[m].min() % n, turn[m].max() % n
        if math.dist(pts[lo], pts[hi]) <= p.max_width_m:
            out.append(pts[k])
    return np.array(out).reshape(-1, 2)


# ---- 지도에 없지만 가만히 있던 것(상자 · 물건)의 자리: 추적이 그리로 옮겨 붙지 않게 뺀다 ----
class StillMap:
    CELL, ON, TOP = 0.025, 8, 12  # 칸 크기 m, 이만큼 세면 가만히 있는 것(10 Hz에서 0.8 s), 세는 한도
    KEEP_M, CLEAR_M, PAST_M, RANGE_M = 0.12, 0.10, 0.06, 1.5

    def __init__(self, bounds):
        (x0, y0, x1, y1), c = bounds, self.CELL
        self.w, self.h = math.ceil((x1 - x0) / c), math.ceil((y1 - y0) / c)
        self.lo = np.array([x0, y0])
        gx, gy = x0 + (np.arange(self.w) + 0.5) * c, y0 + (np.arange(self.h) + 0.5) * c
        self.at = np.stack((np.tile(gx, self.h), np.repeat(gy, self.w)), -1)
        self.count = np.zeros(self.w * self.h)

    def reset(self) -> None:
        self.count[:] = 0.0

    def _cell(self, pts):
        k = np.floor((np.nan_to_num(pts, nan=1e6, posinf=1e6, neginf=-1e6) - self.lo) / self.CELL)
        k = np.clip(k, -1, 1e6).astype(int)
        return k[:, 0], k[:, 1], (k >= 0).all(-1) & (k[:, 0] < self.w) & (k[:, 1] < self.h)

    def seen(self, pts):
        """점이 가만히 있던 것 위(이웃 칸까지)인지."""
        i, j, ok = self._cell(pts)
        pad = np.pad(self.count.reshape(self.h, self.w), 1, constant_values=-1.0)
        i, j = np.where(ok, i, 0) + 1, np.where(ok, j, 0) + 1
        near = np.max([pad[j + b, i + a] for a in (-1, 0, 1) for b in (-1, 0, 1)], 0)
        return ok & (near >= self.ON)

    def step(self, pts, ok, ranges, origin, yaw: float, person) -> None:
        """ok: 지도 · 로봇으로 설명되지 않은 점. person: 추적 중인 사람 자리, 없으면 None."""
        i, j, inside = self._cell(pts)
        put = ok & inside
        if person is not None:
            put &= np.hypot(pts[:, 0] - person[0], pts[:, 1] - person[1]) > self.KEEP_M
        hit = np.zeros_like(self.count)
        hit[(j * self.w + i)[put]] = 1.0
        d = self.at - origin
        dist = np.hypot(d[:, 0], d[:, 1])
        n = len(ranges)
        ray = np.round((np.arctan2(d[:, 1], d[:, 0]) - yaw + math.pi) / (2 * math.pi) * n).astype(int) % n
        r = np.nan_to_num(ranges, nan=0.0, posinf=1e6)
        r = np.minimum(r, np.minimum(np.roll(r, 1), np.roll(r, -1)))  # 이웃 줄까지 지나가야 비었다고 본다
        free = (r[ray] > dist + self.PAST_M) & (dist <= self.RANGE_M)
        self.count = np.clip(self.count + hit - 2.0 * free, 0.0, self.TOP)

    def clear(self, xy) -> None:
        self.count[np.hypot(self.at[:, 0] - xy[0], self.at[:, 1] - xy[1]) <= self.CLEAR_M] = 0.0


# ---- 추적 하나(사람 하나). 스캔마다 scan()을 한 번 부른다 ----
class ScanFollow:
    HIST = 12  # 늦은 검출과 견줄 지난 자리 수(스캔 10 Hz에서 1.2 s)
    FIT_S, FIT_LONG_S, FIT_AGREE = 0.6, 1.2, 0.05

    def __init__(self, still: StillMap, params: FollowParams | None = None):
        self.p, self.still = params or FollowParams(), still
        self.x, self.P = np.zeros(4), np.zeros((4, 4))
        self.stamp = self.start = 0.0
        self.far_xy, self.far_t = np.zeros(2), NEVER
        self.h_xy, self.h_z = np.zeros((self.HIST, 2)), np.zeros((self.HIST, 2))
        self.z_last = np.zeros(2)  # 직전에 잰 자리(가까운 면)
        self.c_from, self.c_at = np.zeros(2), np.zeros(2)  # 움직이는 덩어리 후보: 처음 자리, 지금 자리
        self.c_t0 = self.c_t = NEVER
        self.rest_xy, self.rest_t = np.zeros(2), NEVER  # 여기서 mover_still_m 넘게 벗어난 마지막 자리와 시각
        self._drop()

    def reset(self) -> None:
        self._drop()
        self.c_t = NEVER
        self.still.reset()

    def _drop(self) -> None:
        self.has, self.samples = False, 0
        self.guess = False  # 카메라 없이 움직임만으로 시작한 추적
        self.vote: list[bool] = []  # 최근 검출이 사람이었나
        self.far = 0  # 추적과 다른 한 자리(far_xy)에서 이어진 사람 검출 수
        self.seen_at = NEVER  # 카메라가 사람이라고 마지막으로 알린(찍힌) 시각
        self.h_t = np.full(self.HIST, NEVER)

    # ---- 추적의 틀이 바뀜: 새 자리 = turn @ 옛 자리 + move. 가만히 있던 것은 처음부터 다시 센다 ----
    def shift(self, turn, move) -> None:
        def at(p):
            return p @ turn.T + move

        big = np.zeros((4, 4))
        big[:2, :2] = big[2:, 2:] = turn
        self.x = np.concatenate((at(self.x[:2]), turn @ self.x[2:]))
        self.P = big @ self.P @ big.T
        self.h_xy, self.h_z, self.z_last, self.far_xy = (at(v) for v in (self.h_xy, self.h_z, self.z_last, self.far_xy))
        self.c_from, self.c_at, self.rest_xy = at(self.c_from), at(self.c_at), at(self.rest_xy)
        self.still.reset()

    # ---- 칼만(tracks.CVKalman과 같은 식) ----
    def _predict(self, t: float):
        dt = t - self.stamp
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0.0], [0.0, dt * dt / 2], [dt, 0.0], [0.0, dt]])
        return F @ self.x, F @ self.P @ F.T + ACCEL_STD**2 * (G @ G.T)

    def _begin(self, z, t: float, origin) -> None:
        z = np.array(z, dtype=float)
        self._drop()
        self.x, self.P = np.array([z[0], z[1], 0.0, 0.0]), P0.copy()
        self.stamp = self.start = t
        self.samples, self.has, self.z_last = 1, True, z
        self._remember(t, z, self._centre(z, origin))

    def _centre(self, z, origin):
        """가까운 면의 점 z를 센서 반대쪽으로 반지름만큼 민다."""
        u = z - origin
        return z + self.p.person_r * u / max(math.hypot(*u), 1e-6)

    def _remember(self, t: float, xy, z) -> None:
        self.h_t = np.append(self.h_t[1:], t)
        self.h_xy, self.h_z = np.vstack((self.h_xy[1:], xy)), np.vstack((self.h_z[1:], z))

    # ---- 카메라 검출: 종류표 · 새 추적 ----
    def labels(self, det_t: float, det_xy, person, origin) -> None:
        """이번에 도착한 검출(가까운 순서). det_t 찍힌 시각, det_xy (D, 2), person (D,) bool."""
        was = self.h_xy[np.abs(self.h_t - det_t).argmin()]
        d = np.hypot(*(det_xy - was).T)
        k = int(d.argmin())
        hit = self.has and d[k] <= self.p.label_m
        yes = bool(hit and person[k])
        if hit:
            self.vote = [*self.vote, bool(person[k])][-self.p.votes:]
        if yes:
            self.seen_at = max(self.seen_at, det_t)
        if self.has and self._not_person():
            self._drop()
        # 추적과 떨어진 사람 검출: 추적이 없으면 거기서 시작하고, 있으면 한 자리에서 이어질 때만 옮긴다
        off = ~(d <= self.p.label_m) if self.has else np.ones(len(d), dtype=bool)
        fd = np.where(off, np.hypot(*(det_xy - self.far_xy).T), math.inf)
        fk = int(fd.argmin())
        if det_t - self.far_t > RESET_GAP_S + EPS_S:
            self.far = 0
        same = self.far > 0 and fd[fk] <= self.p.label_m
        again = bool(same and person[fk])
        if same:
            self.far = self.far + 1 if again else 0
        if again:
            self.far_xy = np.array(det_xy[fk], dtype=float)
        away = off & person
        first = int(away.argmax())
        if yes:  # 같은 프레임이 지금 추적도 사람이라고 하면 다른 자리는 세지 않는다(상자 하나가 두 덩어리에 붙음)
            away, self.far = np.zeros_like(away), 0
        fresh = bool(away.any()) and self.far == 0 and not same
        if fresh:
            self.far, self.far_xy = 1, np.array(det_xy[first], dtype=float)
        if fresh or again:
            self.far_t = det_t
        moved = self.far >= self.p.far_labels
        take = bool(away.any()) and (not self.has or moved)
        if take:
            self._begin(self.far_xy if moved else det_xy[first], det_t, origin)
            self.vote, self.seen_at = [True], det_t
        if take or yes:
            self.still.clear(self.x[:2])

    def _not_person(self) -> bool:
        return len(self.vote) >= self.p.votes_min and 2 * sum(self.vote) <= len(self.vote)

    # ---- 라이다 덩어리: 시야와 상관없이 이어 간다 ----
    def scan(self, t: float, near_xy, origin) -> None:
        """t 스캔 시각, near_xy (C, 2) 덩어리마다 가장 가까운 점, origin 라이다 자리."""
        if self.has and t - self.stamp > RESET_GAP_S + EPS_S:
            self._drop()
        if not len(near_xy):
            return
        if self.has and t > self.stamp:
            self._update(t, near_xy, origin)
            if self.guess and self.p.mover_still_s > 0 and self._rests(t):
                self._drop()
                self.c_t = NEVER
        if self.p.movers and not self.has:
            self._movers(t, near_xy, origin)

    def _update(self, t: float, near_xy, origin) -> None:
        xp, Pp = self._predict(t)
        r = near_xy - xp[:2]
        S = H @ Pp @ H.T + R
        d2 = (r * np.linalg.solve(S, r.T).T).sum(-1)
        inside = d2 <= GATE
        if not inside.any():
            return
        # 돌아서는 사람은 칼만 예측이 앞으로 가 있어, 그쪽에 드러난 상자에 옮겨 붙는다. 직전에 잰 자리에서 고른다
        if t - self.stamp <= self.p.last_s:
            k = int(np.where(inside, np.hypot(*(near_xy - self.z_last).T), math.inf).argmin())
        else:
            k = int(d2.argmin())
        K = np.linalg.solve(S, H @ Pp).T
        self.x = xp + K @ r[k]
        A = np.eye(4) - K @ H
        self.P = A @ Pp @ A.T + K @ R @ K.T
        self.P = (self.P + self.P.T) / 2
        self.stamp, self.samples = t, self.samples + 1
        self.z_last = np.array(near_xy[k], dtype=float)
        self._remember(t, self.x[:2].copy(), self._centre(self.z_last, origin))

    def _movers(self, t: float, near_xy, origin) -> None:
        """추적이 없을 때: 가까운 덩어리 하나를 스캔마다 이어 보고, mover_m 넘게 mover_mps보다 빠르게 옮겨 갔으면 추적을
        시작한다. 지도 · 다른 로봇 · 가만히 있던 것은 이미 빠져 있다. 카메라가 사람이 아니라고 하면 종류표가 버린다."""
        d, r = np.hypot(*(near_xy - self.c_at).T), np.hypot(*(near_xy - origin).T)
        k, kn = int(d.argmin()), int(r.argmin())
        if t - self.c_t <= RESET_GAP_S and d[k] <= 0.05:
            self.c_at, self.c_t = np.array(near_xy[k], dtype=float), t
        else:
            if r[kn] <= self.p.mover_near_m and t - self.c_t > 0.25:
                self.c_from = self.c_at = np.array(near_xy[kn], dtype=float)
                self.c_t0 = self.c_t = t
            return
        gone, dt = math.dist(self.c_at, self.c_from), t - self.c_t0
        if gone < self.p.mover_mps * dt:
            if dt > 1.0:  # 1초 넘게 보아도 느리면 처음부터 다시
                self.c_from, self.c_t0 = self.c_at, t
        elif gone >= self.p.mover_m:
            start, v = self.c_t0, (self.c_at - self.c_from) / max(dt, 0.1)
            self._begin(self.c_at, t, origin)
            self.x[2:], self.start, self.guess, self.c_t = v, start, True, NEVER
            self.rest_xy, self.rest_t = self.h_z[-1].copy(), t

    def _rests(self, t: float) -> bool:
        """움직임만으로 잡은 것이 멈췄다. 카메라가 사람이라고 한 것은 서 있어도 사람이다. 가까운 면은 옆으로 걷는 사람보다 덜 움직이므로
        중심으로 어림한 자리로 잰다."""
        if self.named() or math.dist(self.h_z[-1], self.rest_xy) > self.p.mover_still_m:
            self.rest_xy, self.rest_t = self.h_z[-1].copy(), t
        return t - self.rest_t >= self.p.mover_still_s - EPS_S

    def moving_only(self, pts, ok, ranges, origin, yaw: float):
        """ok(unexplained)에서 가만히 있던 것의 점을 뺀다. 스캔마다 cluster_points 앞에서 한 번."""
        out = ok & ~self.still.seen(pts)
        self.still.step(pts, ok, ranges, origin, yaw, self.x[:2] if self.has else None)
        return out

    # ---- 읽기 ----
    def named(self) -> bool:
        """카메라가 사람이라고 했다."""
        yes = sum(self.vote)
        return yes >= self.p.votes_min and 2 * yes > len(self.vote)

    def valid(self, now: float) -> bool:
        return (self.has and self.samples >= MIN_SAMPLES and self.stamp - self.start >= MIN_DURATION_S - EPS_S
                and now - self.stamp <= MAX_AGE_S + EPS_S
                and (self.named() or (self.guess and 2 * sum(self.vote) >= len(self.vote))))

    def fitted(self, now: float):
        """(사람 중심, 속도, 쓸 수 있는지, 카메라가 마지막으로 사람이라고 본 뒤 지난 시간). 최근에 잰 자리의 직선으로
        구한다: 칼만은 돌아설 때 늦다. 긴 구간과 짧은 구간의 속도가 비슷하면 긴 구간, 다르면(막 돌아섬) 짧은 구간."""
        ps, vs, ok = self._line(now, self.FIT_S)
        pl, vl, _ = self._line(now, self.FIT_LONG_S)
        p, v = (pl, vl) if math.dist(vs, vl) <= self.FIT_AGREE else (ps, vs)
        if not ok:
            p, v = self.x[:2] + self.x[2:] * (now - self.stamp), self.x[2:].copy()
        return p, v, self.valid(now), now - self.seen_at

    def _line(self, now: float, window: float):
        w = (self.h_t >= self.stamp - window - EPS_S).astype(float)
        t = np.where(w > 0, self.h_t - now, 0.0)
        cnt = w.sum()
        c = max(cnt, 1.0)
        tm, zm = (w * t).sum() / c, (w[:, None] * self.h_z).sum(0) / c
        dt = (t - tm) * w
        v = (dt[:, None] * (self.h_z - zm)).sum(0) / max((dt * dt).sum(), 1e-9)
        return zm - v * tm, v, cnt >= 4
