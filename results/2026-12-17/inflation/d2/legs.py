"""Nav2 goal 구간을 자르고 표본(cmd_vel 한 줄)마다 거리 · 길 값을 붙인다."""
import math
import pickle

import numpy as np
from scipy.spatial import cKDTree

LIDAR = (-0.017, 0.0, math.pi)   # base_footprint -> rplidar_link (tf_static)
FIXED = {'W_F', 'O_F', 'O_X', 'Q1'}   # 관제 기록에서 늘 고정 경로인 목적지
AHEAD = 0.34
BAND = 0.15


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def apply(a, pts):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.column_stack((a[0] + c * pts[:, 0] - s * pts[:, 1],
                            a[1] + s * pts[:, 0] + c * pts[:, 1]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


class Bag:
    def __init__(self, path):
        with open(path, 'rb') as f:
            d = pickle.load(f)
        self.__dict__.update(d)
        self.odom_yaw = np.unwrap(self.odom[:, 3])
        self.scan_t = np.array([s[0] for s in self.scan])
        self.plan_t = np.array([p[0] for p in self.plan])
        self.state_t = np.array([s[0] for s in self.state])
        self._pts = {}

    def pose(self, t):
        """odom 틀 자세"""
        o = self.odom
        return (np.interp(t, o[:, 0], o[:, 1]), np.interp(t, o[:, 0], o[:, 2]),
                np.interp(t, o[:, 0], self.odom_yaw))

    def speed(self, t):
        o = self.odom
        return np.interp(t, o[:, 0], o[:, 4]), np.interp(t, o[:, 0], o[:, 5])

    def map_odom_at(self, t):
        i = max(0, np.searchsorted(self.map_odom[:, 0], t) - 1)
        return tuple(self.map_odom[i, 1:])

    def points(self, t, own=False):
        """그때 받은 마지막 scan의 점(odom 틀, 2.5 m 안). own이면 제 몸이 잡힌 점도 넣는다"""
        i = np.searchsorted(self.scan_t, t) - 1
        if i < 0:
            return np.zeros((0, 2))
        if (i, own) not in self._pts:
            _, stamp, a0, da, r = self.scan[i]
            a = a0 + da * np.arange(len(r))
            ok = np.isfinite(r) & (r > 0.05) & (r < 2.5)
            p = apply(LIDAR, np.column_stack((r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]))))
            if not own:
                p = p[~((p[:, 0] > -0.095) & (p[:, 0] < -0.045) & (np.abs(p[:, 1]) < 0.055))]
            self._pts[i, own] = apply(self.pose(stamp), p)
        return self._pts[i, own]

    def path(self, t):
        """따라가는 길(odom 틀, 로봇에서 가장 가까운 점부터)과 그 방향"""
        i = np.searchsorted(self.plan_t, t) - 1
        p = self.plan[i][1]
        q = apply(inverse(self.map_odom_at(t)), p[:, :2])
        x, y, _ = self.pose(t)
        s = np.concatenate(([0], np.cumsum(np.hypot(*np.diff(q, axis=0).T))))
        near = np.hypot(q[:, 0] - x, q[:, 1] - y)
        near[s > 1.0] = np.inf
        return q[int(np.argmin(near)):]

    def legs(self):
        """(시작, 끝, goal) 목록. 길이 나온 때부터 goal이 바뀌거나 MOVING · RECOVERING이 끝날 때까지"""
        out = []
        runs = []
        for t, st, goal, _ in self.state:
            busy = goal if st in ('MOVING', 'RECOVERING', 'BLOCKED', 'WAITING') else ''
            if not runs or runs[-1][2] != busy:
                runs.append([t, t, busy])
            runs[-1][1] = t
        for a, b, goal in runs:
            # state는 5 Hz라 길이 0.2 s쯤 먼저 나올 수 있다
            ps = self.plan_t[(self.plan_t > a - 0.3) & (self.plan_t < b + 0.1)]
            if goal and goal not in FIXED and len(ps) and b - ps[0] > 1.0:
                out.append((ps[0], b, goal))
        return out

    def samples(self):
        """표본 사전들의 배열. keep = 1.2절 뺌을 지난 것"""
        rows = []
        for n, (a, b, goal) in enumerate(self.legs()):
            idx = np.flatnonzero((self.cmd[:, 0] >= a) & (self.cmd[:, 0] <= b))
            blocked_until = a + 1.0
            prev = None
            for i in idx:
                t, v, w = self.cmd[i]
                st = self.state[max(0, np.searchsorted(self.state_t, t) - 1)]
                moving = st[1] == 'MOVING'
                still = v < 0.02
                if still or not moving:
                    blocked_until = max(blocked_until, t + 1.0)
                path = self.path(t)
                x, y, yaw = self.pose(t)
                gap = t - prev if prev else 0.05
                prev = t
                pts = self.points(t)
                if not len(pts) or len(path) < 2:
                    continue
                tree = cKDTree(pts)
                s = np.concatenate(([0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))))
                ahead = path[s <= AHEAD]
                d_path, j = tree.query(ahead)
                d_now = tree.query((x, y))[0]
                k = int(np.argmin(d_path))
                # 앞 길의 방향 변화: 5 cm 조각 방향의 최대 - 최소
                q = np.column_stack([np.interp(np.arange(0, min(AHEAD, s[-1]) + 1e-9, 0.05), s,
                                               path[:, c]) for c in (0, 1)])
                turn = 0.0
                if len(q) > 2:
                    h = np.unwrap(np.arctan2(*np.diff(q, axis=0).T[::-1]))
                    turn = math.degrees(h.max() - h.min())
                togo = math.hypot(path[-1, 0] - x, path[-1, 1] - y)
                vo, wo = self.speed(t)
                rows.append(dict(
                    leg=n, goal=goal, i=i, t=t, v=v, w=w, vo=vo, wo=wo, gap=gap, togo=togo,
                    d_now=d_now, d_ahead=d_path.min(), turn=turn, still=still, moving=moving,
                    off=math.hypot(path[0, 0] - x, path[0, 1] - y),
                    near=tuple(apply(self.map_odom_at(t), pts[[j[k]]])[0]),
                    keep=t >= blocked_until and togo > 0.3))
        return rows
