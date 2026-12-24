# ---- 길을 가로질러 오가는 사람(person_dodge): 돌아오기 전에 다 지나갈 수 있을 때만 띠를 지나간다 ----
"""feat/person-fusion-2026-12-23의 learning/store_arena/person_band.py BandRule을 로봇 한 대용 numpy로 옮긴 것.
같은 답을 내는지는 test_person_pilot.py가 원래 코드의 답과 견준다."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

FOOT_X, FOOT_Y = (-0.0745, 0.0387), (-0.047, 0.047)
WHEELS = (-0.029, 0.029, 0.056)  # 바퀴가 몸 옆으로 나온 곳(x 처음, x 끝, 반폭): Nav2 발자국과 같은 값
FAR = 5.0


@dataclass(frozen=True)
class BandSpec:
    person_r: float = 0.04
    strip_m: float = 0.02  # 띠 구간을 정하는 여유
    pass_m: float = 0.01  # 지나는 동안 사람이 있을 수 있는 구간과 남길 틈(추적 자리 오차를 견디는 몫)
    slack_s: float = 0.1  # 사람이 예측보다 이만큼 이르거나 늦어도 됨
    rest_s: float = 0.2  # 끝에 닿으면 적어도 이만큼 쉰다고 봄. 시뮬 장면에 맞춘 값이고 실물 사람으로 잰 값이 아님
    stop_m: float = 0.16  # 띠 구간까지 남은 길이 이 이하면 정한다
    pass_frac: float = 0.9  # 지나는 속도 = 최고 속도 x 이 값
    start_s: float = 0.1  # 서 있다가 출발할 때 더하는 시간
    move_mps: float = 0.03  # 이보다 느리면 멈춘 사람
    axis_s: float = 1.0
    speed_s: float = 1.0
    still_s: float = 2.0
    memory_s: float = 6.0
    min_cross_deg: float = 30.0
    reach_m: float = 0.9
    step_m: float = 0.02
    wheels: tuple | None = None  # 원래 규칙은 몸통만 본다. 로봇에서는 WHEELS를 준다
    slow_gain: float = 0.25  # 지금보다 느린 속력은 이 비율만큼만 반영(돌아서는 동안의 느린 값이 섞이지 않게)


# ---- 발자국 · 벽 · 길 계산 ----
def _to_box(p, xy, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = p[..., 0] - xy[..., 0], p[..., 1] - xy[..., 1]
    return np.stack((c * dx + s * dy, -s * dx + c * dy), -1)


def segment_clearance(xy, yaw, a, b, wheels=None):
    """자세 xy (..., 2), yaw (...)의 발자국에서 선분 a-b까지 거리, 겹치면 0. wheels를 주면 바퀴까지 본다."""
    pa, pb = _to_box(a, xy, yaw), _to_box(b, xy, yaw)
    gap = _box_clearance(pa, pb, np.array((FOOT_X[0], FOOT_Y[0])), np.array((FOOT_X[1], FOOT_Y[1])))
    if wheels is None:
        return gap
    return np.minimum(gap, _box_clearance(pa, pb, np.array((wheels[0], -wheels[2])), np.array((wheels[1], wheels[2]))))


def _box_clearance(pa, pb, lo, hi):
    d = pb - pa
    safe = np.where(np.abs(d) < 1e-9, 1e-9, d)
    t0, t1 = (lo - pa) / safe, (hi - pa) / safe
    enter = np.maximum(np.minimum(t0, t1).max(-1), 0.0)
    leave = np.minimum(np.maximum(t0, t1).min(-1), 1.0)
    corners = np.array((lo, (hi[0], lo[1]), hi, (lo[0], hi[1])))
    rel = corners - pa[..., None, :]
    g = np.clip((rel * d[..., None, :]).sum(-1) / np.maximum((d * d).sum(-1), 1e-12)[..., None], 0.0, 1.0)
    dc = np.linalg.norm(rel - g[..., None] * d[..., None, :], axis=-1).min(-1)

    def end(q):
        return np.hypot(np.maximum(np.maximum(lo[0] - q[..., 0], q[..., 0] - hi[0]), 0.0),
                        np.maximum(np.maximum(lo[1] - q[..., 1], q[..., 1] - hi[1]), 0.0))

    return np.where(enter <= leave, 0.0, np.minimum(dc, np.minimum(end(pa), end(pb))))


def free_length(p, u, walls, radius: float) -> float:
    """p에서 방향 u로 radius만큼 부풀린 벽 (B, 4)에 닿을 때까지 거리. 이미 벽 안이면 그 벽은 보지 않는다(위치 오차)."""
    d = np.where(np.abs(u) < 1e-9, 1e-9, u)
    t0, t1 = (walls[:, :2] - radius - p) / d, (walls[:, 2:] + radius - p) / d
    enter, leave = np.minimum(t0, t1).max(-1), np.maximum(t0, t1).min(-1)
    hit = (enter <= leave) & (enter >= 0.0)
    return min(float(enter[hit].min()) if hit.any() else FAR, FAR)


def path_poses(path, cum, s):
    """길을 따라 s (K,)만큼 간 자리 (K, 2)와 접선 방향 (K,). 끝을 넘으면 끝점."""
    s = np.minimum(np.maximum(s, 0.0), cum[-1])
    k = np.minimum(np.maximum(np.searchsorted(cum, s, side="right") - 1, 0), max(len(cum) - 2, 0))
    a, b = path[k], path[k + 1]
    f = np.clip((s - cum[k]) / np.maximum(cum[k + 1] - cum[k], 1e-9), 0.0, 1.0)
    d = b - a
    return a + f[:, None] * d, np.arctan2(d[:, 1], d[:, 0])


def path_arc(path, cum, xy) -> float:
    """로봇의 지금 호장: 길의 첫 선분에 투영."""
    seg = path[1] - path[0]
    f = min(max(float((xy - path[0]) @ seg) / max(float(seg @ seg), 1e-12), 0.0), 1.0)
    return float(cum[0]) + f * math.hypot(*seg)


class BandRule:
    def __init__(self, dt: float, walls, spec: BandSpec | None = None):
        self.dt, self.spec, self.walls = dt, spec or BandSpec(), walls
        self.p, self.u, self.first = np.zeros(2), np.zeros(2), np.zeros(2)
        self.speed, self.unseen_s = 0.0, 0.0
        self.turn, self.extra = np.zeros((2, 2)), np.zeros(2)  # 되돌아선 자리 둘과 그보다 더 밖일 수 있는 거리
        self.last = 0  # 마지막으로 되돌아선 자리의 칸
        n = round(self.spec.reach_m / self.spec.step_m) + 1
        self.ahead = np.arange(n) * self.spec.step_m
        self.left, self.crossing, self.inside = math.inf, False, False
        self.moving = False
        self.reset()

    def reset(self) -> None:
        self.has = self.moving = self.going = self.inside = False
        self.turned = np.zeros(2, dtype=bool)
        self.still_t = self.unseen_s = self.rested = 0.0

    def shift(self, turn, move) -> None:
        """기억한 자리를 새 틀로: 새 자리 = turn @ 옛 자리 + move(위치 추정이 고쳐졌을 때)."""
        self.p, self.first, self.turn = (v @ turn.T + move for v in (self.p, self.first, self.turn))
        self.u = turn @ self.u

    # ---- 사람 기억: 방향, 속력, 되돌아선 자리 ----
    def _remember(self, person, vel, known: bool) -> None:
        sp, dt = self.spec, self.dt
        speed = math.hypot(*vel)
        walk, slow = known and speed >= sp.move_mps, known and speed < sp.move_mps
        unit = vel / max(speed, 1e-9)
        cos = float(unit @ self.u)
        back = self.has and cos < 0
        if walk:
            self._turns(person, vel, back)
            if self.has and abs(cos) > 0.5:  # 같은 직선 위에서는 고르게, 직선이 바뀌었으면 새로
                g = dt / max(sp.axis_s, dt)
                axis = (1 - g) * (-self.u if cos < 0 else self.u) + g * unit
            else:
                axis = unit
            self.u = axis / max(math.hypot(*axis), 1e-9)
            if not self.has:
                self.first = person.copy()
            g = dt / max(sp.speed_s, dt)
            if speed < self.speed:
                g *= sp.slow_gain
            self.speed = (1 - g) * self.speed + g * speed if self.has else speed
        if known:
            self.p, self.moving, self.unseen_s = person.copy(), walk, 0.0
        else:
            self.unseen_s += dt
        self.still_t = self.still_t + dt if slow else 0.0 if walk else self.still_t
        self.has = (self.has or walk) and self.unseen_s <= sp.memory_s and self.still_t <= sp.still_s
        if not self.has:
            self.turned = np.zeros(2, dtype=bool)

    def _turns(self, person, vel, back: bool) -> None:
        """걷는 사람이 방금 돌아섰거나 아는 자리를 지나갔으면 되돌아선 자리를 고친다."""
        rested = not self.has and self.still_t >= 0.3 and self.unseen_s <= 0.5  # 방금까지 서 있는 것을 봄
        if back or rested:
            gap = person - self.p
            # 못 본 동안 돌아섰으면 실제 끝은 (걸은 거리 - 두 자리 사이) / 2까지 더 밖
            spot = (person if float(gap @ self.u) > 0 else self.p) if back else person
            more = 0.5 * max(self.speed * self.unseen_s - math.hypot(*gap), 0.0) if back else 0.0
            d = np.where(self.turned, np.hypot(*(self.turn - spot).T), 0.15)  # 0.15 m 안에 아는 자리가 있으면 그 자리
            k = self.last = int(d.argmin())
            known = bool(self.turned[k])
            # 이미 아는 자리는 더 바깥쪽을 남긴다(안쪽에서 돌아선 것처럼 보이는 것은 늦게 본 탓)
            if not (known and back and float((spot - self.turn[k]) @ self.u) < 0):
                self.turn[k] = spot
            self.extra[k] = min(self.extra[k], more) if known else more
            self.turned[k] = True
            return
        k = 1 - self.last
        if self.turned[k] and float((self.turn[k] - person) @ vel) < 0:
            self.turn[k], self.extra[k] = person, 0.0

    # ---- 사람이 갈 수 있는 끝과 그 사이 ----
    def _ends(self, fwd: float, back: float):
        """앞쪽 끝의 가장 가까운 자리와 가장 먼 자리, 뒤쪽 끝까지 거리."""
        d = np.where(self.turned, (self.turn - self.p) @ self.u, 0.0)
        k = 1 - self.last if self.moving else int(np.abs(d).argmax())
        dk, ok, more = float(d[k]), bool(self.turned[k]), float(self.extra[k])
        lo = hi = fwd
        if ok and (self.moving or dk > 0):
            lo, hi = min(fwd, max(dk, 0.0)), min(fwd, max(dk, 0.0) + more)
        if self.moving and not ok:  # 돌아서는 자리를 아직 못 본 끝: 처음 본 자리부터 언제든 돌아설 수 있다
            lo = min(lo, max(float((self.first - self.p) @ self.u), 0.0))
        if ok and not self.moving and dk < 0:
            back = min(back, more - dk)
        return lo, hi, back

    def _reach(self, t, near: float, far: float, back: float):
        """t (K,)초 뒤 사람이 있을 수 있는 구간의 두 끝 (K, 2)."""
        v, sp = self.speed, self.spec
        early, late = v * np.maximum(t - sp.slack_s, 0.0), v * (t + sp.slack_s)
        hi = np.minimum(late, far)
        rest = max(sp.rest_s - self.rested, 0.0)
        back_at = near - np.maximum(v * (t + sp.slack_s - rest) - near, 0.0)  # 끝에 닿기 전과 쉬는 동안은 끝
        lo = np.maximum(np.minimum(early, back_at) if self.moving else -late, -back)
        return self.p + lo[:, None] * self.u, self.p + hi[:, None] * self.u

    # ---- 스텝: 띠 앞에서 세울지 ----
    def step(self, path, cum, xy, yaw: float, v_cap: float, person, vel, known: bool) -> bool:
        """path · cum은 로봇의 진행점부터의 길."""
        sp = self.spec
        self._remember(person, vel, known)
        fwd = free_length(self.p, self.u, self.walls, sp.person_r)
        back = free_length(self.p, -self.u, self.walls, sp.person_r)
        a, b = self.p - back * self.u, self.p + fwd * self.u
        near = sp.person_r + sp.strip_m
        self.inside = bool(segment_clearance(xy, yaw, a, b, sp.wheels) < near)
        pos, ang = path_poses(path, cum, path_arc(path, cum, xy) + self.ahead)
        touch = segment_clearance(pos, ang, a, b, sp.wheels) < near
        found = bool(touch.any())
        first = int(touch.argmax()) if found else len(touch) - 1
        run = touch.copy()
        after = np.flatnonzero(~touch[first:]) if found else ()
        if len(after):  # 띠를 지난 첫 점부터는 보지 않는다
            run[first + after[0]:] = False
        cross = abs(self.u[0] * math.sin(ang[first]) - self.u[1] * math.cos(ang[first]))
        self.crossing = bool(cross >= math.sin(math.radians(sp.min_cross_deg)))
        t = self.ahead / (sp.pass_frac * v_cap) + sp.start_s + self.unseen_s
        near_end, far_end, back = self._ends(fwd, back)
        self.rested = self.rested + self.dt if self.has and self.moving and near_end <= 0.02 else 0.0
        gap = segment_clearance(pos, ang, *self._reach(t, near_end, far_end, back), sp.wheels)
        clear = bool(((gap >= sp.person_r + sp.pass_m) | ~run).all())
        left = float(self.ahead[first])
        good = clear or (self.going and left <= 0.0)
        at_band = self.has and not self.inside and found and self.crossing and left <= sp.stop_m
        self.going = (at_band or self.inside) and good
        self.left = left if found else math.inf
        return at_band and not good
