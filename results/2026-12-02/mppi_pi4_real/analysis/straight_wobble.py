"""직선 구간 출렁임: 명령(cmd_vel)과 측정(odom)의 v 표준편차, 가속 RMS, w 부호 바뀜/분, w 표준편차.
  source /opt/ros/jazzy/setup.bash
  python3 straight_wobble.py --bag <bag 폴더> --ns /pode2 [--split-handoff] [--json out.json]
정의(results/2026-12-03/mppi_a4/real/README.md 3절):
- 직선 칸(0.05 s): 그때 최신 plan_kept에서 로봇에 가장 가까운 점부터 경로를 따라 0.3 m 안 점들의 이웃 선분 방향
  최대 − 최소 < 0.1 rad, odom v(보간) > 0.05 m/s. 남은 경로가 0.3 m보다 짧으면 남은 점만(2점 미만이면 뺌).
- 가속은 같은 직선 연속 안 이웃 표본의 Δv/Δt, w 부호 바뀜은 |w| < 0.02 표본을 건너뛰고 같은 연속 안에서만 센다.
  분모는 직선 칸 시간 합.
- --split-handoff: handoff_classify의 넘김(넘김 ≤ t ≤ 넘김 + 1.5 s)으로 "after"와 "outside"를 나눠 더 낸다.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path

import numpy as np

from bagio import Poses, path_xy, read_path, topics_of
from handoff_classify import WINDOW, find_handoffs

CELL = 0.05
AHEAD = 0.3
DHEAD = 0.1
VMIN = 0.05
DEADBAND = 0.02


def heading_range(path: np.ndarray, p: tuple[float, float]) -> float | None:
    d = np.hypot(path[:, 0] - p[0], path[:, 1] - p[1])
    i = int(np.argmin(d))
    pts = [path[i]]
    s = 0.0
    for q in range(i + 1, len(path)):
        s += float(np.hypot(*(path[q] - path[q - 1])))
        if s > AHEAD:
            break
        pts.append(path[q])
    if len(pts) < 2:
        return None
    hs = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(pts, pts[1:]) if np.hypot(*(b - a)) > 1e-9]
    if not hs:
        return None
    u = np.unwrap(hs)
    return float(u.max() - u.min())


def stream_stats(samples, cell_of, run_of, group_mask, minutes) -> dict:
    """samples [(t, v, w)]. group_mask[cell]이 참인 칸의 표본만."""
    sel = [(t, v, w, run_of[c]) for t, v, w in samples
           if 0 <= (c := cell_of(t)) < len(group_mask) and group_mask[c]]
    if len(sel) < 2:
        return {"n": len(sel)}
    v = np.array([x[1] for x in sel])
    w = np.array([x[2] for x in sel])
    acc = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(sel, sel[1:]) if a[3] == b[3] and b[0] - a[0] > 1e-6]
    changes = 0
    last = {}
    for t, _, ww, r in sel:
        if abs(ww) < DEADBAND:
            continue
        s = 1 if ww > 0 else -1
        if r in last and last[r] != s:
            changes += 1
        last[r] = s
    return {"n": len(sel), "v_std": float(v.std()), "acc_rms": float(np.sqrt(np.mean(np.square(acc)))) if acc else None,
            "w_flip_per_min": changes / minutes if minutes > 0 else None, "w_std": float(w.std())}


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--ns", required=True)
    ap.add_argument("--split-handoff", action="store_true")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    ns = a.ns.rstrip("/")
    need = [f"{ns}/cmd_vel", f"{ns}/odom", f"{ns}/plan_kept", f"{ns}/tf"]
    have = topics_of(a.bag)
    missing = [t for t in need if t not in have]
    if missing:
        raise SystemExit(f"오류: bag {a.bag}에 토픽 {missing}가 없다")
    bag = read_path(a.bag, set(need))
    P = Poses(bag, ns=ns)
    cmd = [(t, m.linear.x, m.angular.z) for t, m in bag[f"{ns}/cmd_vel"]]
    odom = list(zip(P.ot.tolist(), P.ov.tolist(), P.ow.tolist()))
    kept = bag[f"{ns}/plan_kept"]
    kt = [t for t, _ in kept]
    paths = [path_xy(m) for _, m in kept]
    T0, T1 = cmd[0][0], cmd[-1][0]
    n = int((T1 - T0) / CELL) + 1
    straight = np.zeros(n, bool)
    for k in range(n):
        t = T0 + (k + 0.5) * CELL
        if float(np.interp(t, P.ot, P.ov)) <= VMIN:
            continue
        q = bisect.bisect_right(kt, t) - 1
        if q < 0 or len(paths[q]) < 2:
            continue
        r = heading_range(paths[q], P.map_pose(t)[:2])
        straight[k] = r is not None and r < DHEAD
    groups = {"all": straight.copy()}
    if a.split_handoff:
        after = np.zeros(n, bool)
        for h in find_handoffs(cmd):
            k0 = int(math.ceil((h["t_h"] - T0) / CELL - 0.5))
            k1 = int(math.floor((h["t_h"] + WINDOW - T0) / CELL - 0.5))
            after[max(k0, 0):min(k1, n - 1) + 1] = True
        groups["after"] = straight & after
        groups["outside"] = straight & ~after
    cell_of = lambda t: int((t - T0) // CELL)  # noqa: E731
    out = {"bag": a.bag.name, "topics": need, "cells": {}}
    for g, mask in groups.items():
        run_of = np.cumsum(np.r_[mask[0], mask[1:] & ~mask[:-1]])
        minutes = mask.sum() * CELL / 60.0
        out["cells"][g] = {"straight_s": float(mask.sum() * CELL),
                           "cmd": stream_stats(cmd, cell_of, run_of, mask, minutes),
                           "odom": stream_stats(odom, cell_of, run_of, mask, minutes)}
    if a.json:
        Path(a.json).write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    for g, d in out["cells"].items():
        for s in ("cmd", "odom"):
            x = d[s]
            f = lambda k: "-" if x.get(k) is None else f"{x[k]:.4f}"  # noqa: E731
            print(f"{a.bag.name} {g:8s} {s:4s} 직선 {d['straight_s']:6.1f} s n {x['n']:5d} v_std {f('v_std')} "
                  f"acc_rms {f('acc_rms')} w_flip/min {f('w_flip_per_min')} w_std {f('w_std')}")


if __name__ == "__main__":
    main()
