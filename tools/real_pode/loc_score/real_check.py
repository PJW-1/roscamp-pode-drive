#!/usr/bin/env python3
"""실물 판의 AMCL을 지금 값 기록과 견준다(기준: results/2026-12-17/loc_ekf_amcl/plan.md "실물 판 기준").

    python3 real_check.py <자료 폴더> --base fix1_pode1 na6_pode1 [--new <새 bag 이름> ...] [--t1 <이름>=<끝 시각> ...]

로봇마다 따로 부른다. --new를 안 주면 지금 값의 수치만 낸다. 물체에 닿은 판은 --t1로 닿기 앞까지만 본다.
"""
import argparse
import math
from pathlib import Path

import numpy as np
import score as sc
import sweep
import truth as tr


def read(data, names, t1):
    corner, piece, lost = [], [], 0
    for b in names:
        d, T = tr.load(data / "bags" / b, b[-5:]), np.load(data / "truth" / f"{b}.npz")["truth"]
        end = t1.get(b, math.inf)
        E = sc.errors(d, T, sc.live(d))
        E = E[E[:, 0] <= end]
        corner += list(sc.each_corner(d, E, 0.0, end))
        piece += list(sc.each_piece(d, E))
        lost += sc.lost(E)
    return corner, piece, lost


def verdict(new, base):
    """(새 값 - 지금 값, 그 표준오차, 늘지 않았는지)"""
    (a, sa), (b, sb) = sc.mean_se(new), sc.mean_se(base)
    se = math.hypot(sa, sb)
    return a - b, se, a - b <= 2 * se


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("--base", nargs="+", required=True)
    ap.add_argument("--new", nargs="+", default=[])
    ap.add_argument("--t1", nargs="+", default=[])
    a = ap.parse_args()
    robots = {b[-5:] for b in a.base + a.new}
    if len(robots) != 1:
        ap.error(f"로봇마다 따로 부른다: {sorted(robots)}")
    t1 = {**sweep.T1, **{k: float(v) for k, v in (x.split("=") for x in a.t1)}}
    base = read(a.data, a.base, t1)
    shown = lambda x: "{:.2f} ± {:.2f} ({}개)".format(*sc.mean_se(x), len(x))  # noqa: E731
    print(f"{robots.pop()} 지금 값: 코너 뒤 방향 {shown(base[0])}도, 자리 {shown(base[1])} cm, 위치 잃음 {base[2]}번")
    if not a.new:
        return
    new = read(a.data, a.new, t1)
    print(f"      새 값: 코너 뒤 방향 {shown(new[0])}도, 자리 {shown(new[1])} cm, 위치 잃음 {new[2]}번")
    ok = new[2] == 0
    for name, i in (("코너 뒤 방향(도)", 0), ("자리(cm)", 1)):
        diff, se, good = verdict(new[i], base[i])
        ok &= good
        print(f"  {name}: 차이 {diff:+.2f}, 표준오차의 2배 {2 * se:.2f} -> {'늘지 않음' if good else '늘어남'}")
    print("판정:", "합격" if ok else "미달")


if __name__ == "__main__":
    main()
