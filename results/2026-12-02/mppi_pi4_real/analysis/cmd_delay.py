"""질문 C: cmd_vel → odom 응답 지연(v, w).
  source /opt/ros/jazzy/setup.bash
  MPPI_AB_BAGS=<풀어 둔 bag 폴더> python3 cmd_delay.py > cmd_delay.txt
방법:
- 1차 지연 모형 맞추기: 명령(영차 유지)을 지연 d만큼 미루고 시정수 tau 1차 지연을 거친 값이 odom 속도와
  가장 맞는(RMSE 최소) d, tau를 격자로 찾는다. 움직이는 동안(|명령| 또는 |odom| > 작은 값)만 본다.
- 계단: 명령이 한 번에 크게 바뀐 곳(v 0.05 m/s, w 0.3 rad/s 이상)에서 odom이 바뀐 양의 10 %, 50 %를
  처음 넘는 시각까지. t10 ≈ 지연, t50 ≈ 지연 + 0.69·tau.
- 시각: cmd는 bag 수신 시각, odom은 header 시각(측정 시각)과 수신 시각을 둘 다 낸다.
"""
from __future__ import annotations

import numpy as np

from bagio import NS, read

RUNS = ["1202_l1", "1202_rpp", "1202_l1_once"]
DT = 0.005


def fopdt(u: np.ndarray, d: float, tau: float) -> np.ndarray:
    n = int(round(d / DT))
    us = np.concatenate([np.full(n, u[0]), u[:len(u) - n]]) if n else u
    a = DT / (tau + DT)
    y = np.empty_like(us)
    acc = us[0]
    for i, x in enumerate(us):
        acc += a * (x - acc)
        y[i] = acc
    return y


def fit(tg, u, y, mask):
    best = (1e9, 0, 0)
    for d in np.arange(0.0, 0.205, 0.005):
        for tau in np.arange(0.01, 0.205, 0.01):
            r = float(np.sqrt(np.mean((fopdt(u, d, tau)[mask] - y[mask]) ** 2)))
            if r < best[0]:
                best = (r, d, tau)
    return best


def steps(tc, uc, to, yo, thr):
    t10, t50 = [], []
    for k in range(1, len(uc)):
        du = uc[k] - uc[k - 1]
        if abs(du) < thr or tc[k] - tc[k - 1] > 0.1:
            continue
        # 앞 0.2 s, 뒤 0.4 s 동안 명령이 거의 안 바뀐 계단만
        pre = (tc >= tc[k] - 0.2) & (tc < tc[k])
        post = (tc > tc[k]) & (tc <= tc[k] + 0.4)
        if not pre.any() or not post.any():
            continue
        if np.ptp(uc[pre]) > 0.2 * abs(du) or np.ptp(uc[post]) > 0.2 * abs(du):
            continue
        y0 = np.interp(tc[k], to, yo)
        sel = (to > tc[k]) & (to <= tc[k] + 0.5)
        if not sel.any():
            continue
        frac = (yo[sel] - y0) / du
        ts = to[sel] - tc[k]
        i10 = np.argmax(frac >= 0.1)
        i50 = np.argmax(frac >= 0.5)
        if frac[i10] >= 0.1:
            t10.append(ts[i10])
        if frac[i50] >= 0.5:
            t50.append(ts[i50])
    return t10, t50


def main() -> None:
    for tag in RUNS:
        bag = read(tag, {f"{NS}/cmd_vel", f"{NS}/odom"})
        tc = np.array([t for t, _ in bag[f"{NS}/cmd_vel"]])
        vc = np.array([m.linear.x for _, m in bag[f"{NS}/cmd_vel"]])
        wc = np.array([m.angular.z for _, m in bag[f"{NS}/cmd_vel"]])
        od = bag[f"{NS}/odom"]
        to_recv = np.array([t for t, _ in od])
        to_hdr = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in od])
        vo = np.array([m.twist.twist.linear.x for _, m in od])
        wo = np.array([m.twist.twist.angular.z for _, m in od])
        print(f"=== {tag} === odom 간격 p50 {np.median(np.diff(to_recv)) * 1000:.1f} ms, "
              f"수신 - header p50 {np.median(to_recv - to_hdr) * 1000:.1f} ms")
        for tname, to in (("header", to_hdr), ("수신", to_recv)):
            tg = np.arange(max(tc[0], to[0]), min(tc[-1], to[-1]), DT)
            idx = np.searchsorted(tc, tg, side="right") - 1
            for name, uc, yo, eps, thr in (("v", vc, vo, 0.01, 0.05), ("w", wc, wo, 0.05, 0.3)):
                u = uc[idx]
                y = np.interp(tg, to, yo)
                mask = (np.abs(u) > eps) | (np.abs(y) > eps)
                r, d, tau = fit(tg, u, y, mask)
                t10, t50 = steps(tc, uc, to, yo, thr)
                s10 = f"t10 p50 {np.median(t10):.3f}" if t10 else "t10 -"
                s50 = f"t50 p50 {np.median(t50):.3f} (n {len(t50)}, p25 {np.percentile(t50, 25):.3f} p75 {np.percentile(t50, 75):.3f})" if t50 else "t50 -"
                print(f"  [{tname}] {name}: 1차 지연 맞추기 d {d:.3f} s, tau {tau:.2f} s, RMSE {r:.4f}; "
                      f"계단 {s10}, {s50} s")


if __name__ == "__main__":
    main()
