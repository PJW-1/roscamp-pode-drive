"""Nav2 1.3.13 MPPI(공개 소스의 식)와 지역 costmap을 numpy로 옮긴 계산기. A3g 블록 값을 쓴다.

여기 없는 것: DelayCompShim의 settle · arrive, RotationShim, GoalAngleCritic(goal 0.25 m 안에서만 켜짐).
"""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

RES = 0.0125
HALF = 80                         # 창 2 m
INSCRIBED, CIRCUM = 0.040, 0.0845
LETHAL, INSC = 254, 253
FOOT = np.array([[0.040, 0.021], [0.036, 0.031], [0.029, 0.056], [-0.029, 0.056], [-0.049, 0.049],
                 [-0.071, 0.042], [-0.076, 0.037], [-0.076, -0.037], [-0.071, -0.042],
                 [-0.049, -0.049], [-0.029, -0.056], [0.029, -0.056], [0.036, -0.031],
                 [0.040, -0.021]])


def edge_points(poly, step=0.5 * RES):
    out = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        n = max(1, int(math.ceil(np.hypot(*(b - a)) / step)))
        out.append(a + (b - a) * np.arange(n)[:, None] / n)
    return np.vstack(out)


EDGE = edge_points(FOOT)


def inside(poly, p):
    c = np.zeros(len(p), bool)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        hit = (a[1] > p[:, 1]) != (b[1] > p[:, 1])
        with np.errstate(divide='ignore', invalid='ignore'):
            c ^= hit & (p[:, 0] < (b[0] - a[0]) * (p[:, 1] - a[1]) / (b[1] - a[1]) + a[0])
    return c


def decay(d, k):
    return np.floor(252 * np.exp(-k * (d - INSCRIBED)))


class Costmap:
    """scan 점 -> 발자국 안 지움 -> 팽창. 원점은 칸에 맞춘다"""

    def __init__(self, pts, pose, factor, radius):
        self.ox = (math.floor(pose[0] / RES) - HALF) * RES
        self.oy = (math.floor(pose[1] / RES) - HALF) * RES
        n = 2 * HALF
        occ = np.zeros((n, n), bool)
        if len(pts):
            i = np.floor((pts - (self.ox, self.oy)) / RES).astype(int)
            i = i[((i >= 0) & (i < n)).all(axis=1)]
            occ[i[:, 1], i[:, 0]] = True
        # footprint_clearing_enabled(기본 켬): 발자국 다각형 칸은 빈 곳
        c, s = math.cos(pose[2]), math.sin(pose[2])
        g = np.arange(-10, 11)
        ix, iy = [a.ravel() for a in np.meshgrid(g + HALF, g + HALF)]
        x = self.ox + (ix + 0.5) * RES - pose[0]
        y = self.oy + (iy + 0.5) * RES - pose[1]
        q = np.column_stack((c * x + s * y, -s * x + c * y))
        m = inside(FOOT, q)
        occ[iy[m], ix[m]] = False
        e = np.column_stack((pose[0] + c * EDGE[:, 0] - s * EDGE[:, 1],
                             pose[1] + s * EDGE[:, 0] + c * EDGE[:, 1]))
        j = np.floor((e - (self.ox, self.oy)) / RES).astype(int)
        occ[j[:, 1], j[:, 0]] = False
        self.occ = occ
        if occ.any():
            d = distance_transform_edt(~occ)
            m = d * RES
            cost = np.where(m <= INSCRIBED, INSC, decay(m, factor))
            cost[d > math.ceil(radius / RES - 1e-6)] = 0
            cost[occ] = LETHAL
        else:
            cost = np.zeros((n, n))
        self.cost = cost.astype(np.float32)
        self.possible = float(decay(CIRCUM, factor))

    def at(self, x, y):
        i = np.floor((x - self.ox) / RES).astype(int)
        j = np.floor((y - self.oy) / RES).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < 2 * HALF) & (j < 2 * HALF)
        out = np.full(np.shape(x), 255.0, np.float32)
        out[ok] = self.cost[j[ok], i[ok]]
        return out

    def hits(self, x, y, yaw):
        """발자국 변이 치명 칸을 밟나"""
        c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        ex = x[:, None] + c * EDGE[:, 0] - s * EDGE[:, 1]
        ey = y[:, None] + s * EDGE[:, 0] + c * EDGE[:, 1]
        return (self.at(ex, ey) == LETHAL).any(axis=1)


T, B, DT = 56, 500, 0.05
VMAX, VMIN, WMAX, AX, AZ = 0.12, -0.05, 1.0, 2.0, 2.0
VSTD, WSTD, TEMP, GAMMA = 0.2, 0.4, 0.3, 0.015
SG = np.array([-21, 14, 39, 54, 59, 54, 39, 14, -21]) / 231


def cost_critic(cm, x, y, yaw, near_goal, weight=1.0):
    """(점수, 닿는 궤적)"""
    x, y, yaw = x[:, ::2], y[:, ::2], yaw[:, ::2]
    c = cm.at(x, y)
    chk = c >= max(cm.possible, 1.0)
    hit = np.zeros(c.shape, bool)
    if chk.any():
        hit[chk] = cm.hits(x[chk], y[chk], yaw[chk])
    add = np.where(c >= 253, 300.0, 0.0 if near_goal else c)
    add[c < 1] = 0
    coll = hit.any(axis=1)
    total = np.where(coll, 1e6, add.sum(axis=1))
    return total * weight / 254 / c.shape[1], coll


class Mppi:
    def __init__(self, seed=0):
        r = np.random.default_rng(seed)
        self.nv = r.normal(0, VSTD, (B, T))
        self.nw = r.normal(0, WSTD, (B, T))
        self.reset()
        self.terms = {}

    def reset(self):
        self.v, self.w = np.zeros(T), np.zeros(T)
        self.hist = np.zeros((4, 2))

    def rollout(self, pose, speed, cv, cw):
        v, w = np.empty_like(cv), np.empty_like(cw)
        v[:, 0], w[:, 0] = speed
        for j in range(1, T):
            # 가속 한계는 앞뒤가 같은 2.0이라 부호와 무관하다
            cv[:, j - 1] = np.clip(cv[:, j - 1], v[:, j - 1] - AX * DT, v[:, j - 1] + AX * DT)
            cw[:, j - 1] = np.clip(cw[:, j - 1], w[:, j - 1] - AZ * DT, w[:, j - 1] + AZ * DT)
            v[:, j], w[:, j] = cv[:, j - 1], cw[:, j - 1]
        yaw = pose[2] + np.cumsum(w * DT, axis=1)
        before = np.column_stack((np.full(len(yaw), pose[2]), yaw[:, :-1]))
        x = pose[0] + np.cumsum(v * np.cos(before) * DT, axis=1)
        y = pose[1] + np.cumsum(v * np.sin(before) * DT, axis=1)
        return v, x, y, yaw

    def step(self, pose, speed, path, goal, cm, cost_weight=1.0):
        for _ in range(2):
            ok = self._optimize(pose, speed, path, goal, cm, cost_weight)
            if ok:
                break
            self.reset()
        if not ok:
            return None
        for k, u in enumerate((self.v, self.w)):
            ext = np.concatenate((self.hist[:, k], u, [u[-1]] * 4))
            u[:-1] = np.convolve(ext, SG, 'valid')[:T - 1]   # 대칭 필터
        out = self.v[1], self.w[1]
        self.hist = np.vstack((self.hist[1:], out))
        for u in (self.v, self.w):
            u[:-1] = u[1:].copy()
            u[-1] = u[-2]
        return out

    def _optimize(self, pose, speed, path, goal, cm, cost_weight):
        cv, cw = self.v + self.nv, self.w + self.nw
        v, x, y, yaw = self.rollout(pose, speed, cv, cw)
        togo = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        t = {}
        t['constraint'] = 4 * DT * (np.maximum(v - VMAX, 0) + np.maximum(VMIN - v, 0)).sum(1)
        t['cost'], coll = cost_critic(cm, x, y, yaw, togo < 0.3, cost_weight)
        if coll.all():
            return False
        if togo < 0.5:
            t['goal'] = 5 * np.hypot(x - goal[0], y - goal[1]).mean(1)
        d2 = (x[:, -1:] - path[:, 0]) ** 2 + (y[:, -1:] - path[:, 1]) ** 2
        far = int(d2.argmin(1).max())
        valid = cm.at(path[:-1, 0], path[:-1, 1]) < 253
        n = len(path) - 1
        if togo >= 0.25:
            if far >= 20 and not ((~valid[:far]).sum() > 2 and
                                  ((~valid[:far]).cumsum()[np.arange(far)] > max(2, 0.05 * far)).any()):
                seg = path[:far]
                s = np.concatenate(([0], np.cumsum(np.hypot(*np.diff(seg, axis=0).T))))
                tx, ty = x[:, ::4], y[:, ::4]
                run = np.cumsum(np.hypot(np.diff(tx, axis=1), np.diff(ty, axis=1)), axis=1)
                k = np.clip(np.searchsorted(s, run, side='right'), 1, len(s) - 1)
                k = np.where(run - s[k - 1] < s[k] - run, k - 1, k)
                ok = valid[k]
                e = np.hypot(seg[k, 0] - tx[:, 1:], seg[k, 1] - ty[:, 1:]) * ok
                t['align'] = 14 * e.sum(1) / np.maximum(ok.sum(1), 1)
            i = min(far + 4, n)
            ang = math.atan2(path[i, 1] - pose[1], path[i, 0] - pose[0])
            if abs(math.remainder(ang - pose[2], 2 * math.pi)) >= 1.0:
                a = np.arctan2(path[i, 1] - y[:, -1], path[i, 0] - x[:, -1]) - yaw[:, -1]
                t['angle'] = 2 * np.abs((a + np.pi) % (2 * np.pi) - np.pi)
            t['forward'] = 5 * DT * np.maximum(-v, 0).sum(1)
        if togo >= 0.5:
            i = min(far + 5, n)
            while i < n - 1 and not valid[i]:
                i += 1
            t['follow'] = 5 * np.hypot(x[:, -1] - path[i, 0], y[:, -1] - path[i, 1])
        total = sum(t.values())
        total = total + GAMMA / VSTD ** 2 * ((cv - self.v) * self.v).sum(1)
        total = total + GAMMA / WSTD ** 2 * ((cw - self.w) * self.w).sum(1)
        p = np.exp(-(total - total.min()) / TEMP)
        p /= p.sum()
        self.terms = {k: float((p * a).sum()) for k, a in t.items()}
        self.v = np.clip(p @ cv, VMIN, VMAX)
        self.w = np.clip(p @ cw, -WMAX, WMAX)
        for j in range(1, T):
            self.v[j] = np.clip(self.v[j], self.v[j - 1] - AX * DT, self.v[j - 1] + AX * DT)
            self.w[j] = np.clip(self.w[j], self.w[j - 1] - AZ * DT, self.w[j - 1] + AZ * DT)
        return True
