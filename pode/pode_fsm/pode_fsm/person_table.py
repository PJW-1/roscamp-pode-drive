# ---- 사람 대응표(person_dodge): 추적한 사람 · 라이다 점 · 길로 줄임 · 섬 · 물러남 · 피함 · 넘김을 고른다 ----
"""feat/person-fusion-2026-12-23의 learning/store_arena/person_table.py(Isaac 판정 합격, 12-24)를 로봇 한 대용 numpy로 옮긴 것.
값과 순서를 바꾸지 않는다. 같은 답을 내는지는 test_person_pilot.py가 원래 코드의 답과 견준다. 로봇에서 더한 것은 wheels와 turn_m이고
기본값에서는 원래 규칙 그대로다. 위에서부터 먼저 맞는 것:
  1. 서 있어도, 이대로 가도 ttc_s 안에 닿을 것 같음 → 뒤가 비었으면 물러남 → 아니면 빈 쪽으로 피함 → 둘 다 안 되면 서서 넘김
  2. 길 위 stop_m 안 → 섬. 비키면 바로 감. wait_s를 넘게 기다렸으면 넘김. 길을 가로질러 걷는 사람은 person_band가 정한다
  3. 이대로 가면 ttc_s 안에 닿음(서면 안 닿음) → 섬
  4. 길 쪽으로 오는 중 → 줄임
  5. 나머지 → 원래 주행
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from pode_fsm.person_band import BandRule, BandSpec

GO, SLOW, STOP, BACK, SIDE, HELP = "go", "slow", "stop", "back", "side", "help"
FAR = 1e6
TURN_M = 0.10  # 로봇에서 TableCfg.turn_m에 주는 값: Nav2 발자국의 뒤 모서리가 도는 반지름 hypot(0.076, 0.037) = 0.0845에 1.5 cm를 더함


@dataclass(frozen=True)
class TableCfg:
    stop_m: float = 0.65  # 길을 따라 이 안이면 선다
    side_m: float = 0.12  # 길에서 옆으로 이 안이면 길 위
    wait_s: float = 3.0  # 한 사람 앞에서 기다리는 한도. 여기서만 센다(관제는 다시 세지 않는다)
    forget_s: float = 0.5  # 이만큼 길 위에 없으면 다음 기다림은 처음부터 센다
    slow_frac: float = 0.5  # 줄임: 원래 속도의 비율
    slow_look_s: float = 4.0  # 이 시간 안에 길로 들어올 것 같으면 오는 중
    slow_reach_m: float = 1.0
    ttc_s: float = 2.0
    touch_m: float = 0.03  # 표면 사이가 이 안이면 닿는 것으로 본다
    unsure_mps: float = 0.03  # 사람 속도가 이만큼 틀릴 수 있다고 본다: 서는 것에만 쓴다
    stay_m: float = 0.06  # 이 안에서만 맴돈 지 stay_s가 지난 사람은 서 있는 사람
    stay_s: float = 2.5
    commit_m: float = 0.03  # 띠를 지나는 중에는 이만큼은 더 멀어질 때만 피한다
    back_v: float = 0.10  # m/s
    look_s: float = 2.0  # 후보를 굴려 보는 시간
    static_m: float = 0.025  # 벽 · 상자 · 로봇과 남길 틈
    side_v: tuple = (-0.10, 0.06, 0.12)
    side_w: tuple = (-1.0, -0.5, 0.0, 0.5, 1.0)
    keep_m: float = 0.01  # 하던 회피를 바꾸려면 이만큼은 더 좋아야 한다
    person_r: float = 0.04
    foot_x: tuple = (-0.0745, 0.0387)
    foot_y: float = 0.047
    wheels: tuple | None = None  # person_band.WHEELS를 주면 몸 옆으로 나온 바퀴까지 본다(판정한 규칙은 몸통만)
    turn_m: float = 0.0  # 피할 때 로봇 중심에서 벽 · 상자까지 이만큼은 남기려 한다: 선 자리에서 돌 수 있게(판정한 규칙은 안 봄)
    widen_s: float = 2.0  # 위험이 지나간 뒤 그런 자리로 마저 옮기는 데 쓰는 시간. 바퀴가 막혀 못 가면 그만둔다
    turn_far_m: float = 0.06  # 사람과 이만큼 남는 후보끼리만 그것으로 고른다. 모두 더 가까우면 가장 많이 남는 것과 keep_m 안인 것끼리
    points: int = 90  # 라이다를 이 수의 부채꼴로 줄인다
    path_n: int = 64  # 앞쪽 경로점만 본다(0.025 m 간격이면 1.6 m)


# ---- 순수 계산 ----
def roll(v, w, t):
    """(v, w)로 시간 t만큼 간 자세 (x, y, yaw), 지금 로봇 틀."""
    v, w = np.asarray(v, dtype=float), np.asarray(w, dtype=float)
    a = w * t
    small = np.abs(w) < 1e-6
    ww = np.where(small, 1.0, w)
    x = np.where(small, v * t, v / ww * np.sin(a))
    y = np.where(small, 0.0, v / ww * (1 - np.cos(a)))
    return x, y, a


def box_gap(px, py, x, y, yaw, c: TableCfg):
    """자세에 놓은 발자국에서 점까지 거리(모두 지금 로봇 틀). 발자국 안쪽은 음수."""
    co, si = np.cos(yaw), np.sin(yaw)
    dx, dy = px - x, py - y
    lx, ly = co * dx + si * dy, -si * dx + co * dy
    gap = _rect_gap(lx, ly, *c.foot_x, c.foot_y)
    return gap if c.wheels is None else np.minimum(gap, _rect_gap(lx, ly, *c.wheels))


def _rect_gap(lx, ly, x0, x1, half):
    ex, ey = np.maximum(x0 - lx, lx - x1), np.abs(ly) - half
    return np.hypot(np.maximum(ex, 0.0), np.maximum(ey, 0.0)) + np.minimum(np.maximum(ex, ey), 0.0)


def ahead_on_path(path, cum, xy, people, side_m: float, reach_m: float):
    """사람 (M, 2)마다 길 위(로봇보다 앞쪽 길에서 옆으로 side_m, 길을 따라 reach_m 안)인지. 길은 진행점부터."""
    a, seg = path[:-1], path[1:] - path[:-1]
    s0, length = cum[:-1], cum[1:] - cum[:-1]
    real = length > 0
    div = np.where(real, length, 1.0)
    f = min(max(float((xy - a[0]) @ seg[0]) / div[0] ** 2, 0.0), 1.0)
    here = cum[0] + (f * length[0] if real[0] else 0.0)
    lo = np.maximum((here - s0) / div, 0.0)
    ok = real & (lo <= 1.0)
    d = people[:, None] - a
    g = np.minimum(np.maximum((d * seg).sum(-1) / div**2, lo), 1.0)
    off = np.where(ok, np.linalg.norm(d - g[..., None] * seg, axis=-1), math.inf)
    k = off.argmin(-1)
    rows = np.arange(len(people))
    along = s0[k] + g[rows, k] * length[k] - here
    return (off[rows, k] <= side_m) & (along <= reach_m)


def track(bearing: float, top: float, k_w: float = 2.5, w_max: float = 1.0) -> tuple[float, float]:
    """길만 따라가는 원래 주행: 크게 틀어지면 제자리에서 돌고, 아니면 앞 점으로 간다."""
    a = math.atan2(math.sin(bearing), math.cos(bearing))
    v = 0.0 if abs(a) > 0.6 else top * max(math.cos(a), 0.0) ** 2
    return v, min(max(k_w * a, -w_max), w_max)


# ---- 대응표 ----
class PersonTable:
    def __init__(self, dt: float, walls, cfg: TableCfg | None = None, band: BandSpec | None = None):
        """walls (B, 4): 로봇이 아는 지도의 벽과 진열대."""
        self.cfg = cfg = cfg or TableCfg()
        self.dt, self.band = float(dt), BandRule(float(dt), walls, band or BandSpec(wheels=cfg.wheels))
        side = [max(v, -cfg.back_v) for v in cfg.side_v]  # 후진은 back_v보다 빠르지 않게
        self.cand = np.array([(-cfg.back_v, 0.0)] + [(v, w) for v in side for w in cfg.side_w
                                                     if (v, w) != (-cfg.back_v, 0.0)])  # 0번이 곧은 후진
        self.t = np.arange(1, round(cfg.look_s / 0.1) + 1) * 0.1
        self.reset()

    def reset(self) -> None:
        self.mode, self.waited, self.clear = GO, 0.0, 0.0
        self.last = -1  # 하던 회피 후보
        self.help = self.crossing = self.passing = False
        self.anchor = None  # 사람이 마지막으로 stay_m 넘게 옮긴 자리
        self.stay, self.walks = 0.0, False
        self.moved, self.widened = False, 0.0  # 피하느라 옮긴 자리에서 아직 돌 수 있는지 보지 않았다, 넓은 데로 옮긴 시간
        self.band.reset()

    def shift(self, turn, move) -> None:
        if self.anchor is not None:
            self.anchor = turn @ self.anchor + move
        self.band.shift(turn, move)

    def _walking(self, person, known: bool) -> None:
        """추적의 속도는 서 있는 사람에게도 0.03 m/s를 넘나들어, 자리가 실제로 옮겨 갔는지로 가린다."""
        c, fresh = self.cfg, known and self.anchor is None
        moved = fresh or (known and math.dist(person, self.anchor) > c.stay_m)
        self.walks = (moved and not fresh) or (self.walks and not fresh)
        self.stay = 0.0 if moved else self.stay + self.dt
        self.walks = self.walks and self.stay < c.stay_s
        if moved:
            self.anchor = person.copy()

    def step(self, base, path, cum, prog: int, xy, yaw: float, cap: float, person, vel, known: bool, points):
        """목표 (v, w). base 원래 주행의 목표, person 추적의 사람 중심 · vel 속도(map 틀), known 추적을 쓸 수 있는지,
        points (R, 2) 마지막 스캔의 점(map 틀)."""
        c = self.cfg
        path, cum = path[prog:prog + c.path_n], cum[prog:prog + c.path_n]
        if len(path) < 2:
            path, cum = np.vstack((path, path[-1:])), np.append(cum, cum[-1])
        self._walking(person, known)
        on = known and bool(ahead_on_path(path, cum, xy, person[None], c.side_m, c.stop_m)[0])
        co, si = math.cos(yaw), math.sin(yaw)
        body = np.array(((co, si), (-si, co)))
        p0, pv = body @ (person - xy), body @ vel
        px, py = p0[0] + pv[0] * self.t, p0[1] + pv[1] * self.t
        look = self.t <= c.ttc_s + 1e-6
        gap_stand = box_gap(px, py, 0.0, 0.0, 0.0, c) - c.person_r
        gap_go = box_gap(px, py, *roll(base[0], base[1], self.t), c) - c.person_r
        closer = gap_go < gap_stand - 0.005
        meet = known and bool(((gap_go <= c.touch_m) & look).any())
        danger = meet and bool(((gap_stand <= c.touch_m) & look).any())
        coming = known and not on and self._coming(path, cum, xy, person, vel)
        near = bool(((gap_go <= c.touch_m + c.unsure_mps * self.t) & closer & look).any())
        wait = on or meet or (known and near)
        # 가로질러 걷는 사람: 서고 가는 것을 띠 규칙이 정한다. 띠 안이거나 지나가기로 정했으면 줄이지도 서지도 않는다
        hold = self.band.step(path, cum, xy, yaw, cap, person, vel, known)
        band = self.band
        along_me, head_on = self._head_on(path, xy, person, vel)
        cross = band.has and (math.isfinite(band.left) or band.inside) and band.crossing and not head_on
        # 걷는 것을 아직 확인하지 못했거나 서 있는 사람: 띠 규칙이 서라면 서지만, 가도 된다고 해도 표의 답을 따른다
        stands, cross = cross and not self.walks, cross and self.walks
        through = cross and (band.inside or band.going)
        if cross:
            wait = on = hold
        elif stands and hold:
            wait = True
        coming = coming and not through
        # 내 길과 나란히 걷는 사람 쪽으로 더 다가가 1 s 안에 닿을 만큼 가까워지면 지나가기를 고집하지 않는다(모퉁이)
        into = known and along_me and bool(((gap_go <= c.touch_m) & closer & (self.t <= 1.0 + 1e-6)).any())
        through = through and not into
        wait = wait or (cross and into)
        pick, stuck = -1, False
        if danger or self.moved:
            room, far, turn = self._roll_out(points, xy, yaw, person, known, px, py, cap)
        if danger:
            pick, stuck = self._evade(room, far, turn, gap_stand, through, gap_go)
            self.moved, self.widened = c.turn_m > 0 and (self.moved or pick >= 0), 0.0
        elif self.moved and not wait:  # 위험도 기다림도 끝났다: 제자리에서 돌 수 있는 데까지 마저 옮기고 돌려준다
            pick = self._widen(room, far if known else np.full_like(far, FAR), turn, float(gap_stand.min()))
            self.widened += self.dt
            self.moved = pick >= 0 and self.widened < c.widen_s
        self.clear = 0.0 if on else self.clear + self.dt
        self.waited = self.waited + self.dt if on else 0.0 if self.clear >= c.forget_s else self.waited
        if pick >= 0:
            mode = BACK if pick == 0 else SIDE
        elif danger:
            mode = STOP if pick == -1 else GO  # -2: 그대로 지나간다
        else:
            mode = STOP if wait else SLOW if coming else GO
        self.help = (on and self.waited > c.wait_s) or stuck
        if self.help and mode == STOP:
            mode = HELP
        self.last, self.mode, self.crossing = pick, mode, cross
        self.passing = cross and (band.inside or band.going)
        if pick >= 0:
            return min(float(self.cand[pick, 0]), cap), float(self.cand[pick, 1])
        if mode in (STOP, HELP):
            return 0.0, 0.0
        return base[0] * (c.slow_frac if mode == SLOW else 1.0), base[1]

    def _head_on(self, path, xy, person, vel) -> tuple[bool, bool]:
        """(내 길과 나란히 걷는지, 그 가운데 나를 향해 마주 걸어오는지)."""
        c = self.cfg
        d = path[min(2, len(path) - 1)] - path[0]
        d = d / max(math.hypot(*d), 1e-6)
        speed = math.hypot(*vel)
        u = vel / max(speed, 1e-6)
        q = xy - person
        along = abs(u[0] * d[1] - u[1] * d[0]) < 0.5 and speed > 0.02  # 30도 안
        off = abs(q[0] * u[1] - q[1] * u[0])
        half = c.foot_y if c.wheels is None else max(c.foot_y, c.wheels[2])
        return along, along and float(q @ u) > 0 and off < half + c.person_r + c.touch_m

    def _coming(self, path, cum, xy, person, vel) -> bool:
        """지금은 길 밖이지만 slow_look_s 안에 길(slow_reach_m 앞까지)로 들어올 것 같은지."""
        c = self.cfg
        if math.hypot(*vel) <= 0.02:
            return False
        later = np.arange(1, round(c.slow_look_s / 0.4) + 1) * 0.4
        return bool(ahead_on_path(path, cum, xy, person + later[:, None] * vel, c.side_m, c.slow_reach_m).any())

    def static_points(self, points, xy, yaw: float, person, known: bool):
        """라이다 점을 로봇 틀로 옮기고 부채꼴마다 가장 가까운 점만. 사람의 점은 뺀다."""
        c = self.cfg
        d = points - xy
        co, si = math.cos(yaw), math.sin(yaw)
        x, y = co * d[:, 0] + si * d[:, 1], -si * d[:, 0] + co * d[:, 1]
        r = np.hypot(x, y)
        if known:
            r = np.where(np.hypot(*(points - person).T) <= c.person_r + 0.03, FAR, r)
        each = len(r) // c.points
        k = r.reshape(c.points, each).argmin(-1) + np.arange(c.points) * each
        far = r[k] > 1.0
        return np.where(far, FAR, x[k]), np.where(far, FAR, y[k])

    def _roll_out(self, points, xy, yaw, person, known, px, py, cap):
        """후보마다 (벽 · 상자와 틈이 남는지 (K,), 사람과의 가장 좁은 틈 (K,), 로봇 중심에서 벽 · 상자까지 거리 (K, 1 + H): 0번은 지금)."""
        c = self.cfg
        sx, sy = self.static_points(points, xy, yaw, person, known)
        v, w = np.minimum(self.cand[:, :1], cap), self.cand[:, 1:]
        x, y, a = roll(v, w, self.t)  # (K, H)
        still = float(box_gap(sx, sy, 0.0, 0.0, 0.0, c).min())
        h = slice(1, None, 2)  # 0.2 s 간격이면 넉넉하다(2 cm)
        wall = box_gap(sx, sy, x[:, h, None], y[:, h, None], a[:, h, None], c).min((-1, -2))
        far = (box_gap(px, py, x, y, a, c) - c.person_r).min(-1)
        turn = np.hypot(sx - x[:, h, None], sy - y[:, h, None]).min(-1) if c.turn_m > 0 else np.zeros((len(x), 0))
        now = np.full((len(x), 1), float(np.hypot(sx, sy).min()))
        return wall >= min(c.static_m, still), far, np.hstack((now, turn))

    def _evade(self, room, far, turn, gap_stand, through, gap_go) -> tuple[int, bool]:
        """(후보 번호, 갈 곳이 없는지). -1은 섬, -2는 그대로 지나감."""
        c, stand = self.cfg, float(gap_stand.min())
        if c.turn_m > 0 and room.any():
            room = self._turnable(room, far, stand, turn[:, 1:])
        safe = room & (far > c.touch_m)
        score = np.where(room, far, -1.0)
        kept = score.copy()
        if self.last >= 0:
            kept[self.last] += c.keep_m
        best = int(kept.argmax())
        # 뒤가 비었으면 물러남(표의 순서). 아니면 가장 멀어지는 쪽. 안전한 것이 없어도 서 있기보다 나으면 한다
        pick = 0 if safe[0] else best if safe[best] or score[best] > stand + c.keep_m else -1
        other = float(score[pick]) if pick >= 0 else stand
        if through and other <= float(gap_go.min()) + c.commit_m:
            return -2, False
        return pick, pick < 0

    # ---- 피한 자리에서 제자리로 돌 수 있게(turn_m) ----
    def _turnable(self, room, far, stand: float, turn):
        """사람과의 틈이 넉넉하거나(turn_far_m) 가장 나은 후보와 비슷한 것 가운데, 선 자리에서 돌 수 있는 쪽만 남긴다."""
        c, top = self.cfg, float(far[room].max())
        least = min(c.turn_far_m, top - c.keep_m)
        if top > stand + c.keep_m:
            least = max(least, stand + c.keep_m)  # 서 있는 것보다 나은 후보를 버리고 서게 되지 않게
        near = room & (far >= least)
        wide = np.minimum(turn, c.turn_m).mean(-1)  # turn_m보다 넓은 것은 모두 같다
        return near & (wide >= wide[near].max() - 0.005)

    def _widen(self, room, far, turn, stand: float) -> int:
        """지금 자리가 돌기에 좁으면 더 넓은 데로 가는 후보. 넓거나 나아질 데가 없으면 -1. 사람과의 틈이 turn_far_m보다
        좁아지는 쪽으로는 가지 않는다."""
        c, now = self.cfg, float(turn[0, 0])
        wide = np.where(room & (far >= min(c.turn_far_m, stand - 0.002)), np.minimum(turn[:, 1:], c.turn_m).mean(-1), -1.0)
        if self.last >= 0:
            wide[self.last] += 0.002
        best = int(wide.argmax())
        return best if now < c.turn_m and wide[best] > now + 0.004 else -1
