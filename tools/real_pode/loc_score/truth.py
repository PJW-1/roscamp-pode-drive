#!/usr/bin/env python3
"""라이다 한 바퀴를 1 cm 지도에 다시 맞춘 자리를 정답으로 낸다(방법: results/2026-12-16/real_1216/analysis/why.py).

why.py와 다른 점: 도는 동안의 스캔 번짐을 바퀴 기록으로 펴고, 벽 면(칸 가장자리)까지의 거리로 맞춘다.

    python3 truth.py <bag 파일 또는 폴더> <로봇 이름> <out.npz>
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, label

import bagdata as bd

MAP = Path(__file__).resolve().parents[1] / "maps" / "arena_v7_fine.yaml"
LIDAR_X = -0.017           # base_footprint → 라이다(뒤를 보고 달려 있어 각도에 π를 더한다)
R_MIN, R_MAX = 0.10, 2.6   # 트레이 기둥(6 cm)과 경기장 밖을 뺀다
BEAM_ORDER = -1            # 빔이 찍힌 순서: 번호가 큰 빔이 먼저다(check_order로 확인)
CUTS = (0.15, 0.06, 0.03, 0.03)  # 맞추는 동안 이 거리(m)보다 먼 점은 뺀다
# 로봇마다 라이다가 읽는 거리 = 배율 × 실제 + 더함(m). 1216_fix1 · na6 스캔이 지도에 가장 잘 맞는 값
RANGE_FIX = {"pode1": (1.00, 0.010), "pode2": (1.01, -0.010)}
HIT = 0.03                 # 맞은 점으로 세는 거리(m)


class Field:
    def __init__(self, path=MAP):
        y = yaml.safe_load(Path(path).read_text())
        im = np.array(Image.open(Path(path).parent / y["image"]).convert("L"))[::-1]
        occ = im < 90
        self.res, (self.ox, self.oy) = y["resolution"], y["origin"][:2]
        # 로봇이 다니는 빈칸과 이어진 곳만 안쪽이다. 벽 바깥 면 · 진열대 속 빈칸에 맞으면 틀린 것으로 센다
        lab, _ = label(~occ)
        inside = lab == np.bincount(lab[~occ]).argmax()
        self.d = np.where(inside, distance_transform_edt(inside) - 0.5,
                          0.5 - distance_transform_edt(~inside)) * self.res
        self.gy, self.gx = np.gradient(self.d, self.res)

    def at(self, x, y):
        u = np.clip((x - self.ox) / self.res - 0.5, 0, self.d.shape[1] - 1.001)
        v = np.clip((y - self.oy) / self.res - 0.5, 0, self.d.shape[0] - 1.001)
        i, j = u.astype(int), v.astype(int)
        a, b = u - i, v - j
        w = ((1 - a) * (1 - b), a * (1 - b), (1 - a) * b, a * b)
        idx = ((j, i), (j, i + 1), (j + 1, i), (j + 1, i + 1))
        return [sum(k * g[q] for k, q in zip(w, idx)) for g in (self.d, self.gx, self.gy)]


def load(bag, ns):
    """bag을 읽고 라이다 거리를 바로잡는다."""
    d = bd.load(bag, ns)
    a, b = RANGE_FIX[ns]
    d.ranges = (d.ranges - b) / a
    return d


def points(d, k, order=BEAM_ORDER, pick=None):
    """k번째 스캔의 점을 스캔 시작 시각의 base_footprint 좌표로 낸다."""
    r = d.ranges[k].astype(float)
    n = len(r)
    ang = d.head[0] + d.head[1] * np.arange(n) + math.pi
    ok = np.isfinite(r) & (r > R_MIN) & (r < R_MAX)
    if pick is not None:
        ok &= pick(np.arange(n))
    p = np.stack([r[ok] * np.cos(ang[ok]) + LIDAR_X, r[ok] * np.sin(ang[ok])], -1)
    if order:
        t0, span = d.scan_t[k, 0], min(d.scan_t[k, 1], 0.15)
        f = np.arange(n)[ok] / n
        tau = t0 + span * (f if order > 0 else 1 - f)
        rel = bd.compose(bd.inverse(bd.interp_pose(t0, d.odom[:, 0], d.odom[:, 1:4])),
                         bd.interp_pose(tau, d.odom[:, 0], d.odom[:, 1:4]))
        c, s = np.cos(rel[:, 2]), np.sin(rel[:, 2])
        p = np.stack([rel[:, 0] + c * p[:, 0] - s * p[:, 1], rel[:, 1] + s * p[:, 0] + c * p[:, 1]], -1)
    return p


def fit(field, p, starts, cuts=CUTS, iters=6):
    """starts(M×3)마다 따로 맞추고 가장 잘 맞은 것을 낸다: (자세, 맞은 비율, 점수, 시작마다의 자세 · 점수)."""
    q = np.array(starts, float)
    for n, cut in enumerate(cuts):
        if n == 2 and len(q) > 3:  # 앞선 셋만 끝까지 맞춘다
            c, s = np.cos(q[:, 2:3]), np.sin(q[:, 2:3])
            e = field.at(q[:, 0:1] + c * p[:, 0] - s * p[:, 1], q[:, 1:2] + s * p[:, 0] + c * p[:, 1])[0]
            q = q[np.argsort(np.minimum(np.abs(e), 0.06).mean(1))[:3]]
        for _ in range(iters):
            c, s = np.cos(q[:, 2:3]), np.sin(q[:, 2:3])
            rx, ry = c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]
            e, gx, gy = field.at(q[:, 0:1] + rx, q[:, 1:2] + ry)
            w = np.where(np.abs(e) < cut, 1 / (1 + (e / (cut / 3)) ** 2), 0.0)
            jac = np.stack([gx, gy, -ry * gx + rx * gy], -1)
            h = np.einsum("mn,mni,mnj->mij", w, jac, jac) + np.diag([1e-3, 1e-3, 1e-5])
            g = np.einsum("mn,mni,mn->mi", w, jac, e)
            step = -np.linalg.solve(h, g[..., None])[..., 0]
            q += np.clip(step, [-0.05, -0.05, -0.1], [0.05, 0.05, 0.1])
    c, s = np.cos(q[:, 2:3]), np.sin(q[:, 2:3])
    e = np.abs(field.at(q[:, 0:1] + c * p[:, 0] - s * p[:, 1], q[:, 1:2] + s * p[:, 0] + c * p[:, 1])[0])
    cost = np.minimum(e, 0.06).mean(1)
    b = int(np.argmin(cost))
    return q[b], float((e[b] < HIT).mean()), float(cost[b]), q, cost


def spread(a):
    """시작 자세 하나에서 여러 시작점을 만든다."""
    o = [(0, 0, 0), (.04, 0, 0), (-.04, 0, 0), (0, .04, 0), (0, -.04, 0), (0, 0, .12), (0, 0, -.12)]
    return bd.compose(np.repeat(np.asarray(a, float)[None], len(o), 0), np.array(o))


def run(d, field=None, order=BEAM_ORDER, pick=None, sel=None):
    """스캔마다 정답. 열: 시각, x, y, yaw, 맞은 비율, 점수, 믿음(1/0)."""
    field = field or Field()
    ts = d.scan_t[:, 0]
    od = bd.interp_pose(ts, d.odom[:, 0], d.odom[:, 1:4])
    j = np.searchsorted(d.m2o[:, 0], ts, "right") - 1
    rows, prev = [], None
    for k in (range(len(ts)) if sel is None else sel):
        if ts[k] < d.odom[0, 0] or j[k] < 0:
            continue
        live = bd.compose(d.m2o[j[k], 1:4], od[k])
        st = [spread(live)]
        if prev is not None:
            guess = bd.compose(prev[1], bd.compose(bd.inverse(od[prev[0]]), od[k]))
            st.append(spread(guess))
        p = points(d, k, order, pick)
        if len(p) < 60:
            continue
        q, hit, cost, _, _ = fit(field, p, np.concatenate(st))
        q[2] = bd.wrap(q[2])
        jump = 0.0
        if prev is not None and ts[k] - ts[prev[0]] < 0.5:
            e = bd.compose(bd.inverse(guess), q)
            jump = max(math.hypot(e[0], e[1]) / 0.03, abs(e[2]) / math.radians(4))
        good = hit >= 0.80 and jump <= 1.0
        rows.append((ts[k], *q, hit, cost, float(good)))
        if hit >= 0.80:
            prev = (k, q)
    return np.array(rows)


if __name__ == "__main__":
    data = load(sys.argv[1], sys.argv[2])
    out = run(data)
    np.savez_compressed(sys.argv[3], truth=out)
    print(f"{sys.argv[2]} {Path(sys.argv[1]).name}: 스캔 {len(data.scan_t)}, 맞춘 것 {len(out)},"
          f" 믿는 것 {int(out[:, 6].sum())} ({100 * out[:, 6].mean():.1f} %),"
          f" 맞은 비율 중앙값 {np.median(out[:, 4]):.2f}")
