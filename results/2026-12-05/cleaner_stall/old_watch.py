#!/usr/bin/env python3
"""TT-75 G5 실패 원인: 지금 끼임 판정(ProgressWatch, scan 변화 비율)을 bag 값으로 다시 돌리고,
의심이 선 창마다 (가) · (나), 참 자세 이동, 벽과의 거리, 2 m 안 빔의 분포를 낸다.

ProgressWatch(`pode/pode_follow_wall/src/static_watch.cpp`)를 그대로 옮겼다. controller 주기는
FollowWall/state 시각, 그 주기의 odom 속도는 그 시각 앞 마지막 /odom, scan은 그 시각 앞 마지막 scan이다.

쓰기: python3 old_watch.py <extract.npz>... [--json out.jsonl]
"""
from __future__ import annotations

import argparse
import json
import math
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
MAP = REPO / "sim/fleet_gz_sim/maps/arena_v7_fine"


class OldParams:
    window = 3.0
    travel_min = 0.06
    ratio = 0.3
    turn_min = 0.5
    turn_scan = 0.02
    hold = 1.0
    scan_range = 2.0
    scan_average = 3
    min_beams = 20


class OldWatch:
    """static_watch.cpp ProgressWatch를 줄마다 옮긴 것."""

    def __init__(self, p=OldParams):
        self.p = p
        self.odom = deque()
        self.scans = deque()
        self.suspect = False
        self.latched = False
        self.since = 0.0
        self.ft = 0.0
        self.fr = 0.0

    def add_odom(self, t, v, w, dt):
        self.odom.append((t, abs(v) * dt, abs(w) * dt))
        while self.odom and self.odom[0][0] < t - self.p.window - 1.0:
            self.odom.popleft()

    def add_scan(self, t, ranges, rmin, rmax):
        top = min(rmax, self.p.scan_range)
        r = np.where(np.isfinite(ranges) & (ranges >= rmin) & (ranges <= top), ranges, np.nan)
        self.scans.append((t, r))
        while self.scans and self.scans[0][0] < t - self.p.window - 1.0:
            self.scans.popleft()

    def measure(self, t):
        frm = t - self.p.window
        if not self.odom or self.odom[0][0] > frm + 0.25:
            return None
        travel = sum(o[1] for o in self.odom if o[0] > frm)
        turn = sum(o[2] for o in self.odom if o[0] > frm)
        ins = [s for s in self.scans if s[0] >= frm]
        n = max(1, self.p.scan_average)
        if len(ins) < 2 * n or ins[0][0] > frm + 0.5:
            return None
        a = np.mean([s[1] for s in ins[:n]], axis=0)
        b = np.mean([s[1] for s in ins[-n:]], axis=0)
        ok = np.isfinite(a) & np.isfinite(b)
        if ok.sum() < self.p.min_beams:
            return None
        return travel, turn, float(np.mean(np.abs(a[ok] - b[ok]))), ins[0][0], ins[-1][0], ok, a, b

    def cond(self, travel, turn, change):
        return ((travel >= self.p.travel_min and change < self.p.ratio * travel)
                or (turn >= self.p.turn_min and change < self.p.turn_scan))

    def evaluate(self, t):
        m = self.measure(t)
        if self.latched:
            return m, True, True
        if not self.suspect:
            if m and self.cond(*m[:3]):
                self.suspect, self.since, self.ft, self.fr = True, t, m[0], m[1]
        elif not (m and self.cond(max(m[0], self.ft), max(m[1], self.fr), m[2])):
            self.suspect = False
        if self.suspect and t - self.since >= self.p.hold - 1e-9:
            self.latched = True
        return m, self.suspect or self.latched, self.latched

    def clear(self):
        self.latched = self.suspect = False
        self.ft = self.fr = 0.0


def load_map(cap=0.5):
    raw = (MAP.with_suffix(".pgm")).read_bytes()
    parts = raw.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(parts[4][-w * h:], dtype=np.uint8).reshape(h, w)[::-1]
    occ = (255 - img.astype(float)) / 255.0 > 0.65
    ys, xs = np.nonzero(occ)
    return np.stack([-0.15 + (xs + 0.5) * 0.01, -0.15 + (ys + 0.5) * 0.01], 1)


def wall_distance(occ_xy, x, y):
    return float(np.min(np.hypot(occ_xy[:, 0] - x, occ_xy[:, 1] - y)))


def replay(z):
    """주기마다 OldWatch를 돌려 의심이 서는 시각과 그때 값을 낸다. 의심 뒤 실제 로봇은 섰으므로
    서기 전 첫 의심만 뜻이 있다. 의심이 풀리면 다음 의심을 다시 찾는다."""
    cyc = z["cycles"][:, 0]
    odom = z["odom"]
    st = z["scan_t"]
    w = OldWatch()
    last_t = None
    last_scan = -1
    onsets = []
    straight = []  # 준비된 창 가운데 (가) 길이 >= travel_min인 창의 (시각, (가), (나))
    prev = False
    for t in cyc:
        dt = 0.0 if last_t is None else min(max(t - last_t, 0.0), 0.2)
        if last_t is not None and t - last_t > 1.0:
            # goal 사이(주기가 끊김): FollowWall은 reset에서 걸어 둠만 푼다
            w.clear()
        last_t = t
        i = int(np.searchsorted(odom[:, 0], t, side="right")) - 1
        v = math.hypot(odom[i, 4], 0.0) if i >= 0 else 0.0
        wz = odom[i, 5] if i >= 0 else 0.0
        w.add_odom(t, v, wz, dt)
        k = int(np.searchsorted(st, t, side="right")) - 1
        if k >= 0 and k != last_scan and t - st[k] <= 0.3:
            last_scan = k
            w.add_scan(st[k], z["ranges"][k].astype(float), float(z["range_min"]), float(z["range_max"]))
        m, susp, latched = w.evaluate(t)
        if m and m[0] >= OldParams.travel_min:
            straight.append((float(t), m[0], m[2]))
        if susp and not prev and m:
            onsets.append((t, m, latched))
        prev = susp
    return onsets, straight


def describe(z, occ_xy, t, m):
    travel, turn, change, t0, t1, ok, a, b = m
    tr = z["truth"]
    o = np.argsort(tr[:, 0])
    tr = tr[o]

    def truth_at(tt):
        return (np.interp(tt, tr[:, 0], tr[:, 1]), np.interp(tt, tr[:, 0], tr[:, 2]),
                np.interp(tt, tr[:, 0], np.unwrap(tr[:, 3])))
    p0, p1 = truth_at(t - 3.0), truth_at(t)
    od = z["odom"]

    def odom_at(tt):
        return (np.interp(tt, od[:, 0], od[:, 1]), np.interp(tt, od[:, 0], od[:, 2]),
                np.interp(tt, od[:, 0], np.unwrap(od[:, 3])))
    q0, q1 = odom_at(t - 3.0), odom_at(t)
    # 빔 방향(몸 기준)과 이동 방향의 각: 옆(|cos| < 0.5) 빔 비율과 몸 옆 · 앞뒤 빔의 |Δr| 평균
    ang = float(z["angle_min"]) + float(z["angle_inc"]) * np.arange(len(ok)) + float(z["laser_base"][2])
    c = np.abs(np.cos(ang[ok]))
    dr = np.abs(a[ok] - b[ok])
    side = c < 0.5
    rng = (a[ok] + b[ok]) / 2
    return {
        "t": round(float(t), 2), "travel": round(travel, 4), "turn": round(turn, 3),
        "scan_change": round(change, 4), "threshold": round(0.3 * travel, 4),
        "truth_move": round(math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 4),
        "truth_turn": round(abs(p1[2] - p0[2]), 3),
        "odom_move": round(math.hypot(q1[0] - q0[0], q1[1] - q0[1]), 4),
        "odom_net_turn": round(abs(q1[2] - q0[2]), 3),
        "wall_dist_centre": round(wall_distance(occ_xy, p1[0], p1[1]), 3),
        "pose": [round(float(p1[0]), 3), round(float(p1[1]), 3), round(float(p1[2]), 2)],
        "beams": int(ok.sum()), "side_frac": round(float(side.mean()), 3),
        "dr_side": round(float(dr[side].mean()) if side.any() else math.nan, 4),
        "dr_front_back": round(float(dr[~side].mean()) if (~side).any() else math.nan, 4),
        "range_pct": [round(float(x), 3) for x in np.percentile(rng, [10, 50, 90])],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    occ_xy = load_map()
    rows = []
    for path in a.runs:
        z = dict(np.load(path, allow_pickle=True))
        rec = [(round(float(r[0]), 2), bool(r[2]), bool(r[3]), round(float(r[4]), 4),
                round(float(r[6]), 4)) for r in z["watch"]]
        print(f"{path.stem}: recorded static_watch (t, suspect, no_progress, travel, scan_change): {rec}")
        onsets, straight = replay(z)
        for t, m, latched in onsets:
            row = {"run": path.stem, **describe(z, occ_xy, t, m)}
            rows.append(row)
            print(json.dumps(row, ensure_ascii=False))
        if straight:
            s = np.array(straight)
            q = s[:, 2] / s[:, 1]
            k = int(np.argmin(q))
            print(f"{path.stem}: straight windows {len(s)}, (나)/(가) min {q[k]:.3f} at t {s[k, 0]:.2f}"
                  f" ((가) {s[k, 1]:.3f}, (나) {s[k, 2]:.4f}), 1st pct {np.percentile(q, 1):.3f},"
                  f" median {np.median(q):.3f}, windows below 0.3: {int(np.sum(q < 0.3))}")
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")


if __name__ == "__main__":
    main()
