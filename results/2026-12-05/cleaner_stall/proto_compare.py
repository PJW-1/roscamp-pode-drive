#!/usr/bin/env python3
"""TT-75 끼임 판정 후보 견주기(시제품, 12-05): A 지도 맞춤(map), B scan 맞춤(scan).

창(기본 3 s) 처음 · 끝 scan으로 "그대로 있음"과 "odom대로 움직임" 가운데 어느 쪽이 빔마다 더 잘 맞는지
센다. 정답은 참 자세(창 이동이 odom의 25 % 밑이면 헛돎). 고른 B는 C++(`matchVotes`)로 옮겼고,
최종 수치는 replay.py(C++ 재생)로 낸다. 이 파일은 고르는 근거(README 3절)만 남긴다.
쓰기: python3 proto_compare.py <extract.npz> <scan|map> [창 s]
"""
import math
import sys
from pathlib import Path

import numpy as np

MAP = "/mnt/c/Users/pjw/ros2camp/wt/w5-progress/sim/fleet_gz_sim/maps/arena_v7_fine"


def load_map(base=MAP, cap=0.10):
    raw = Path(base + ".pgm").read_bytes()
    parts = raw.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(parts[4][-w * h:], dtype=np.uint8).reshape(h, w)[::-1]  # 아래 줄이 y=0
    occ = (255 - img.astype(float)) / 255.0 > 0.65
    res, ox, oy = 0.01, -0.15, -0.15
    k = int(math.ceil(cap / res))
    d = np.full(occ.shape, cap)
    ys, xs = np.nonzero(occ)
    for dj in range(-k, k + 1):
        for di in range(-k, k + 1):
            r = math.hypot(di, dj) * res
            if r > cap:
                continue
            a = ys + dj
            b = xs + di
            ok = (a >= 0) & (a < h) & (b >= 0) & (b < w)
            np.minimum.at(d, (a[ok], b[ok]), r)
    return d, ox, oy, res, cap


def compose(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def apply(p, pts):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.stack([p[0] + c * pts[:, 0] - s * pts[:, 1], p[1] + s * pts[:, 0] + c * pts[:, 1]], 1)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Run:
    def __init__(self, path):
        z = np.load(path, allow_pickle=True)
        self.z = z
        self.t = z["scan_t"]
        self.r = z["ranges"]
        self.amin = float(z["angle_min"])
        self.inc = float(z["angle_inc"])
        self.rmin = float(z["range_min"])
        self.rmax = float(z["range_max"])
        self.lb = z["laser_base"]
        self.est = z["est"]
        self.odo = z["odo"]
        tr = z["truth"]
        o = np.argsort(tr[:, 0])
        tr = tr[o]
        self.truth = np.stack([np.interp(self.t, tr[:, 0], tr[:, 1]), np.interp(self.t, tr[:, 0], tr[:, 2]),
                               np.interp(self.t, tr[:, 0], np.unwrap(tr[:, 3]))], 1)
        self.ang = self.amin + self.inc * np.arange(self.r.shape[1])

    def laser_pts(self, k, top=None):
        r = self.r[k].astype(float)
        ok = np.isfinite(r) & (r >= self.rmin) & (r <= (top or self.rmax))
        a = self.ang[ok]
        return np.stack([r[ok] * np.cos(a), r[ok] * np.sin(a)], 1)


def votes(rs, rm, in_tol, margin):
    keep = np.minimum(rs, rm) <= in_tol
    rs, rm = rs[keep], rm[keep]
    ns = int(np.sum(rm - rs > margin))
    nm = int(np.sum(rs - rm > margin))
    return ns, nm


def eval_map(run, M, j, k, in_tol, margin):
    d, ox, oy, res, cap = M
    pts = apply(run.lb, run.laser_pts(k))
    rel = compose(inv(run.odo[j]), run.odo[k])
    ps = run.est[j]
    pm = compose(ps, rel)

    def look(p):
        q = apply(p, pts)
        i = np.floor((q[:, 0] - ox) / res).astype(int)
        jj = np.floor((q[:, 1] - oy) / res).astype(int)
        ok = (i >= 0) & (jj >= 0) & (i < d.shape[1]) & (jj < d.shape[0])
        out = np.full(len(q), cap)
        out[ok] = d[jj[ok], i[ok]]
        return out
    # 시작 scan이 지도에 맞는지(위치 추정 믿음)
    q0 = apply(ps, apply(run.lb, run.laser_pts(j)))
    i = np.floor((q0[:, 0] - ox) / res).astype(int)
    jj = np.floor((q0[:, 1] - oy) / res).astype(int)
    ok = (i >= 0) & (jj >= 0) & (i < d.shape[1]) & (jj < d.shape[0])
    fit0 = float(np.mean(d[jj[ok], i[ok]] <= in_tol)) if ok.any() else 0.0
    return votes(look(ps), look(pm), in_tol, margin) + (fit0,)


def eval_scan(run, j, k, in_tol, margin, top=3.0):
    """끝 scan 점을 시작 scan의 라이다 틀로 옮겨, 그 방향 시작 scan 거리와 견준다(projective)."""
    pk = run.laser_pts(k, top)
    rel = compose(inv(run.odo[j]), run.odo[k])  # 몸 j ← 몸 k
    lbi = inv(run.lb)
    tm = compose(compose(lbi, rel), run.lb)  # 라이다 j ← 라이다 k
    ref = run.r[j].astype(float)
    refok = np.isfinite(ref) & (ref >= run.rmin) & (ref <= top)
    n = len(ref)

    def res_of(p):
        q = apply(p, pk)
        rho = np.hypot(q[:, 0], q[:, 1])
        f = (wrap(np.arctan2(q[:, 1], q[:, 0]) - run.amin)) / run.inc
        f = np.mod(f, n)
        i0 = np.floor(f).astype(int) % n
        i1 = (i0 + 1) % n
        u = f - np.floor(f)
        r0, r1 = ref[i0], ref[i1]
        ok = refok[i0] & refok[i1] & (np.abs(r0 - r1) < 0.05)
        rr = r0 + u * (r1 - r0)
        out = np.full(len(q), 1.0)
        out[ok] = np.minimum(np.abs(rho[ok] - rr[ok]), 1.0)
        return out
    rs = res_of(np.zeros(3))
    rm = res_of(tm)
    valid = rs < 1.0
    fs = float(np.mean(rs[valid] <= in_tol)) if valid.any() else 0.0
    return votes(rs, rm, in_tol, margin) + (fs,)


def main():
    path = sys.argv[1]
    mode = sys.argv[2]
    W = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
    run = Run(path)
    M = load_map() if mode == "map" else None
    in_tol, margin = 0.03, 0.02
    rows = []
    j = 0
    for k in range(len(run.t)):
        while run.t[j] < run.t[k] - W:
            j += 1
        if run.t[k] - run.t[j] < W - 0.3:
            continue
        rel = compose(inv(run.odo[j]), run.odo[k])
        do = math.hypot(rel[0], rel[1])
        dy = abs(wrap(rel[2]))
        dt_ = math.hypot(*(run.truth[k, :2] - run.truth[j, :2]))
        dyt = abs(wrap(run.truth[k, 2] - run.truth[j, 2]))
        if do < 0.06 and dy < 0.5:
            continue
        if mode == "map":
            ns, nm, fit0 = eval_map(run, M, j, k, in_tol, margin)
        else:
            ns, nm, fit0 = eval_scan(run, j, k, in_tol, margin)
        rows.append((run.t[k], do, dy, dt_, dyt, ns, nm, fit0))
    a = np.array(rows)
    np.save(path.replace(".npz", f"_{mode}.npy"), a)
    stall = (a[:, 3] < 0.25 * np.maximum(a[:, 1], 1e-9)) & ((a[:, 1] >= 0.06) | (a[:, 4] < 0.25 * a[:, 2]))
    stall = ((a[:, 1] >= 0.06) & (a[:, 3] < 0.25 * a[:, 1])) | ((a[:, 1] < 0.06) & (a[:, 4] < 0.25 * a[:, 2]))
    n = a[:, 5] + a[:, 6]
    frac = np.where(n > 0, a[:, 5] / np.maximum(n, 1), np.nan)
    susp = (n >= 15) & (frac >= 0.8)
    print(f"{path} {mode} W={W}: windows {len(a)}, true stall {int(stall.sum())}, suspect {int(susp.sum())},"
          f" suspect&stall {int((susp & stall).sum())}, suspect&!stall {int((susp & ~stall).sum())},"
          f" unknown(n<15) {int((n < 15).sum())}")
    bad = susp & ~stall
    for r in a[bad][:20]:
        print("  FP", np.round(r, 3))
    if stall.any():
        print("  stall fs pct", np.percentile(a[stall, 7], [0, 1, 10, 50]))
    print("  normal fs (n>=15 & frac>=0.5)", np.round(a[~stall & (n >= 15) & (frac >= 0.5), 7], 2)[:40])
    if stall.any():
        print("  stall windows frac stats", np.nanpercentile(frac[stall], [0, 10, 50]), "n", np.percentile(n[stall], [0, 50]))
        first = a[stall][0]
        print("  first stall", np.round(first, 3))
    ok = ~stall
    print("  normal frac pct", np.nanpercentile(frac[ok & (n >= 15)], [50, 90, 99, 100]))


if __name__ == "__main__":
    main()
