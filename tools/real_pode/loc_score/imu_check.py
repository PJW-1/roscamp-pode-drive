#!/usr/bin/env python3
"""IMU 품질: 서 있을 때 잡음 · 치우침, 축, 시각 도장, 코너에서 자이로 · 바퀴 · 라이다 회전량.

    python3 imu_check.py <bag> <로봇 이름> <truth.npz> [시작 시각 끝 시각]
"""
import math
import sys

import numpy as np

import bagdata as bd
import events as ev
import truth as tr

FIX = 1.035  # 두 로봇의 "튄 값 뺀 자이로" 비율의 가운데 값(기록용, 판정에 쓰지 않는다)


def still_spans(d, t0, t1, need=2.0):
    """2 s 넘게 제자리인 구간. 바퀴 속도 값은 서 있어도 흔들려서 앞뒤 0.5 s의 자리 변화로 본다."""
    g = np.arange(max(t0, d.odom[0, 0]) + 0.5, min(t1, d.odom[-1, 0]) - 0.5, 0.05)
    p = bd.interp_pose(np.stack([g - 0.5, g + 0.5]).ravel(), d.odom[:, 0], d.odom[:, 1:4])
    e = p[len(g):] - p[:len(g)]
    ok = (np.hypot(e[:, 0], e[:, 1]) < 0.001) & (np.abs(e[:, 2]) < math.radians(0.2))
    cut = np.flatnonzero(np.diff(np.concatenate([[0], ok.astype(int), [0]])))
    return [(g[i], g[j - 1]) for i, j in zip(cut[::2], cut[1::2]) if g[j - 1] - g[i] >= need]


def spikes(I):
    """튄 값: 앞뒤 다섯 개의 가운데 값과 20도/s 넘게 다른 자이로 z."""
    from scipy.ndimage import median_filter
    return np.abs(I[:, 3] - median_filter(I[:, 3], 5)) > math.radians(20)


def integrate(t, w):
    return np.concatenate([[0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t))])


def lag(d, t0, t1):
    """자이로가 바퀴 회전 속도보다 늦은 시간(s). 둘의 차가 가장 작은 밀림."""
    g = np.arange(max(t0, d.odom[0, 0]) + 1, min(t1, d.odom[-1, 0]) - 1, 0.01)
    w = np.interp(g, d.odom[:, 0], d.odom[:, 5])
    s = np.arange(-0.15, 0.1501, 0.005)
    e = [np.mean((np.interp(g + x, d.imu[:, 0], d.imu[:, 3]) - w) ** 2) for x in s]
    return s[int(np.argmin(e))]


def main():
    d, T = tr.load(sys.argv[1], sys.argv[2]), np.load(sys.argv[3])["truth"]
    t0, t1 = (float(x) for x in sys.argv[4:6]) if len(sys.argv) > 5 else (0.0, math.inf)
    t1 = min(t1, d.odom[-1, 0])
    t0 = max(t0, T[0, 0])
    I = d.imu
    deg = math.degrees
    z = [I[(I[:, 0] >= a) & (I[:, 0] <= b), 3] for a, b in still_spans(d, t0, t1)]
    z = [x for x in z if len(x) > 10]
    allz = np.concatenate(z)
    bias = [deg(x.mean()) for x in z]
    print(f"\n### {sys.argv[2]}\n")
    print(f"- 서 있던 구간 {len(z)}개, {len(allz) / 28:.0f} s: 치우침 {deg(allz.mean()):+.4f}도/s"
          f" (구간마다 {min(bias):+.3f} ~ {max(bias):+.3f}), 잡음 {deg(allz.std()):.3f}도/s")
    m = (I[:, 0] >= t0) & (I[:, 0] <= t1)
    print(f"- 중력 (x, y, z) = {I[m, 4].mean():+.2f}, {I[m, 5].mean():+.2f}, {I[m, 6].mean():+.2f} m/s²")
    gap = np.diff(d.imu[m, 0])
    print(f"- 시각 도장: 평균 {1 / gap.mean():.1f} Hz, 거꾸로 {int((np.diff(I[:, 0]) <= 0).sum())}개,"
          f" 빈틈 최대 {gap.max():.3f} s, 0.1 s 넘는 빈틈 {int((gap > 0.1).sum())}개")
    print(f"- 바퀴 회전 속도보다 늦은 시간 {1e3 * lag(d, t0, t1):+.0f} ms")
    bad = spikes(I)
    print(f"- 튄 값(20도/s 넘게): {int(bad[m].sum())}개 / {int(m.sum())}개, 최대 {deg(np.abs(I[m, 3]).max()):.0f}도/s")
    E = ev.corners(d, t0, t1)
    C = I[~bad]
    ori = np.unwrap(C[:, 7])
    L = ev.turned(*ev.truth_yaw(T), E)
    G = ev.turned(I[:, 0], integrate(I[:, 0], I[:, 3]), E)
    H = ev.turned(C[:, 0], integrate(C[:, 0], C[:, 3]), E)
    Q = ev.turned(C[:, 0], ori, E)
    O = ev.turned(d.odom[:, 0], np.unwrap(d.odom[:, 3]), E)
    k = lambda a: float(np.sum(a * L) / np.sum(L * L))  # noqa: E731
    print(f"- 코너 {len(E)}개(왼쪽 {int((L > 0).sum())}): 라이다에 대한 비율 자이로 {k(G):.4f},"
          f" 튄 값 뺀 자이로 {k(H):.4f}, IMU 자세 {k(Q):.4f}, 바퀴 {k(O):.4f}")
    print("\n| 무엇 | 중앙값 도 | 절댓값 중앙값 도 | 절댓값 90 % 도 | 최대 도 | 왼쪽 중앙값 | 오른쪽 중앙값 |\n|---|---|---|---|---|---|---|")
    for n, a in (("자이로 - 라이다(판정)", G), ("바퀴 - 라이다", O), ("튄 값 뺀 자이로 - 라이다", H),
                 (f"튄 값 빼고 {FIX}로 나눈 자이로 - 라이다", H / FIX), ("IMU 자세 - 라이다", Q)):
        e = np.degrees(a - L)
        lr = [np.median(e[s]) if s.any() else float("nan") for s in (L > 0, L < 0)]
        print(f"| {n} | {np.median(e):+.2f} | {np.median(abs(e)):.2f} | {np.percentile(abs(e), 90):.2f} |"
              f" {abs(e).max():.2f} | {lr[0]:+.2f} | {lr[1]:+.2f} |")


if __name__ == "__main__":
    main()
