#!/usr/bin/env python3
"""채점 도구(truth.py)의 자체 오차: (가) 서 있을 때 흩어짐 (나) 빔 반씩 나눈 차이 (다) 가짜 스캔 되찾기.

    python3 self_error.py <bag> <로봇 이름> <truth.npz> [시작 시각 끝 시각]
"""
import math
import sys

import numpy as np

import bagdata as bd
import truth as tr
from imu_check import still_spans

NOISE = 0.01  # 가짜 스캔 거리 잡음(m)


def p(a, q=95):
    return float(np.percentile(np.abs(a), q)) if len(a) else float("nan")


def show(name, e):
    """e(N×3): 자리(m) · 방향(rad) 차이."""
    d = 100 * np.hypot(e[:, 0], e[:, 1])
    y = np.degrees(bd.wrap(e[:, 2]))
    print(f"| {name} | {len(e)} | {np.median(d):.2f} | {p(d):.2f} | {np.median(np.abs(y)):.2f} | {p(y):.2f} |")


def still(d, T):
    """2 s 넘게 멈춰 있는 구간마다 중앙값에서 벗어난 값."""
    out = []
    for a, b in still_spans(d, T[0, 0], T[-1, 0]):
        s = T[(T[:, 0] >= a) & (T[:, 0] <= b) & (T[:, 6] > 0), 1:4].copy()
        if len(s) >= 12:
            s[:, 2] = np.unwrap(s[:, 2])
            out.append(s - np.median(s, 0))
    return np.concatenate(out) if out else np.zeros((0, 3))


def halves(d, F, T, step=5):
    """빔을 10개씩 묶어 번갈아 나눈다(바로 옆 빔은 같은 값이 두 번씩 들어 있어 홀짝으로는 안 나뉜다)."""
    out = []
    idx = {round(t, 4): k for k, t in enumerate(d.scan_t[:, 0])}
    for r in T[T[:, 6] > 0][::step]:
        k, q = idx[round(r[0], 4)], []
        for h in (0, 1):
            pts = tr.points(d, k, pick=lambda n, h=h: (n // 10) % 2 == h)
            q.append(tr.fit(F, pts, tr.spread(r[1:4]))[0])
        out.append(q[0] - q[1])
    return np.array(out)


def synth(F, T, rng, step=10):
    """정답 자세에서 지도로 만든 스캔에 잡음을 넣고, 3 cm · 5도쯤 틀린 곳에서 시작해 되찾는다."""
    out = []
    ang = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    for r in T[T[:, 6] > 0][::step]:
        q = r[1:4]
        o = bd.compose(q, [tr.LIDAR_X, 0, 0])
        dx, dy = np.cos(q[2] + ang), np.sin(q[2] + ang)
        s = np.full(len(ang), tr.R_MIN)
        hit = np.zeros(len(ang), bool)
        for _ in range(200):
            e = F.at(o[0] + s * dx, o[1] + s * dy)[0]
            hit = e < 0.001
            s = np.where(hit | (s > tr.R_MAX), s, s + np.maximum(e, 0.001))
        ok = hit & (s < tr.R_MAX)
        z = s[ok] + rng.normal(0, NOISE, ok.sum())
        pts = np.stack([z * np.cos(ang[ok]) + tr.LIDAR_X, z * np.sin(ang[ok])], -1)
        st = q + rng.normal(0, [0.03, 0.03, math.radians(5)])
        out.append(tr.fit(F, pts, tr.spread(st))[0] - q)
    return np.array(out)


if __name__ == "__main__":
    d, T = tr.load(sys.argv[1], sys.argv[2]), np.load(sys.argv[3])["truth"]
    if len(sys.argv) > 5:
        T = T[(T[:, 0] >= float(sys.argv[4])) & (T[:, 0] <= float(sys.argv[5]))]
    F = tr.Field()
    print(f"\n{sys.argv[2]}: 스캔 {len(T)}, 믿는 것 {100 * T[:, 6].mean():.1f} %\n")
    print("| 잰 법 | 수 | 자리 중앙값 cm | 자리 95 % cm | 방향 중앙값 도 | 방향 95 % 도 |\n|---|---|---|---|---|---|")
    show("서 있을 때 흩어짐", still(d, T))
    h = halves(d, F, T)
    show("빔 반씩 나눈 차이", h)
    show("가짜 스캔(잡음 1 cm)", synth(F, T, np.random.default_rng(0)))
    c, s = np.cos(T[T[:, 6] > 0][::5, 3]), np.sin(T[T[:, 6] > 0][::5, 3])
    print("\n빔 반씩 나눈 차이의 앞뒤 95 % {:.2f} cm, 옆 95 % {:.2f} cm".format(
        100 * p(c * h[:, 0] + s * h[:, 1]), 100 * p(-s * h[:, 0] + c * h[:, 1])))
