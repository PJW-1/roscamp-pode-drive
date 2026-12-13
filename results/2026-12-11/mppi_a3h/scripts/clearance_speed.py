#!/usr/bin/env python3
"""가까운 장애물 거리 구간별 전진 속도(기준 docs/mppi_a3h_criteria_2026-12-11.md 1절 · 4.3절).

실물(12-10, push된 움직임 CSV만, bag 없이):
  python3 clearance_speed.py --real MOTION_DIR SUMMARY_CSV [MOTION_DIR SUMMARY_CSV ...] [--drop 9,10,11,12]
  - MOTION_DIR: exp/mppi-a3-real-2026-12-10의 results/2026-12-10/mppi_a3_real/motion/<TAG>(cmd_vel · odom · scan_min CSV)
  - SUMMARY_CSV: 같은 판의 summary/*.csv(구간마다 idx · kind · controller · t0 · t1). 구간 창 밖 표본은 세지 않는다
  - --drop: 빼는 구간 idx(12-10 ABBA 3바퀴째 9 ~ 12는 장애물 하나를 더 둔 바퀴라 판정에서 뺐다)
거리는 라이다 최솟값(라이다 원점에서 잰 거리, base_link 기준 구역): all = 전 방향, side = 왼쪽 · 오른쪽 구역(45 ~ 135°)의
작은 값. 속도는 명령 cmd_vel vx(> 0.01만, 12-10 speed_vs_clearance.py와 같음)와 바퀴 odom vx(> 0.01만)를 따로 낸다.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import math
import statistics
from pathlib import Path

BINS = [(0.0, 0.10), (0.10, 0.15), (0.15, 0.20), (0.20, 0.30), (0.30, math.inf)]
MOVING = 0.01  # m/s, 이 값 이하의 전진 명령은 세지 않는다(12-10 도구와 같음)
REASON_BIN = 1  # 기준 4.3절의 "가까운 것이 10 ~ 15 cm"


def bin_of(d: float) -> int:
    return next(k for k, (lo, hi) in enumerate(BINS) if lo <= d < hi)


def bin_means(samples):
    """samples = [(거리, 속도)] → {구간 번호: (평균, 수)}. 거리가 None이면 뺀다."""
    out = {}
    for d, v in samples:
        if d is None:
            continue
        out.setdefault(bin_of(d), []).append(v)
    return {k: (statistics.fmean(v), len(v)) for k, v in out.items()}


def latest(times, rows, t):
    """t 직전(같은 시각 포함) 표본. 없으면 None."""
    i = bisect.bisect_right(times, t) - 1
    return rows[i] if i >= 0 else None


def _rows(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _num(text):
    return float(text) if text not in ("", None) else None


def near_end(odom_t, odom, t, t1, skip_m):
    """구간 끝(t1) odom 자리에서 skip_m 안이면 참(goal 앞 감속 빼기). odom 틀 안의 거리라 한 구간 안에서만 쓴다."""
    if skip_m <= 0:
        return False
    a, b = latest(odom_t, odom, t), latest(odom_t, odom, t1)
    if a is None or b is None:
        return False
    return math.hypot(float(a["x"]) - float(b["x"]), float(a["y"]) - float(b["y"])) < skip_m


def real_samples(motion: Path, summary: Path, drop=(), end_skip_m=0.0):
    """{(controller, kind): {"all_cmd" · "side_cmd" · "all_odom" · "side_odom": [(거리, 속도)]}}.
    end_skip_m > 0이면 구간 끝 자리에서 그 거리 안의 표본을 뺀다."""
    legs = [r for r in _rows(summary) if int(r["idx"]) not in drop]
    scan = _rows(motion / "scan_min.csv")
    st = [float(r["t"]) for r in scan]
    odom = _rows(motion / "odom.csv")
    ot = [float(r["t"]) for r in odom]
    out = {}
    for src, vkey in (("cmd_vel.csv", "cmd"), ("odom.csv", "odom")):
        for r in _rows(motion / src):
            t, v = float(r["t"]), float(r["vx"])
            if v <= MOVING:
                continue
            leg = next((g for g in legs if float(g["t0"]) <= t <= float(g["t1"])), None)
            s = latest(st, scan, t)
            if leg is None or s is None or near_end(ot, odom, t, float(leg["t1"]), end_skip_m):
                continue
            side = [x for x in (_num(s["left"]), _num(s["right"])) if x is not None]
            d = out.setdefault((leg["controller"], leg["kind"]), {})
            d.setdefault(f"all_{vkey}", []).append((_num(s["all"]), v))
            d.setdefault(f"side_{vkey}", []).append((min(side) if side else None, v))
    return out


def short(name):
    return "RPP" if name == "FollowPathGoal" else name.replace("FollowPathMPPI_G_settle_", "")


def table(groups, key):
    head = "| controller | 구간 종류 | " + " | ".join(
        f"{lo:.2f} ~ {hi:.2f} m" if hi != math.inf else f">= {lo:.2f} m" for lo, hi in BINS) + " |"
    lines = [head, "|" + "---|" * (len(BINS) + 2)]
    for (ctl, kind), d in sorted(groups.items(), key=lambda x: (short(x[0][0]), x[0][1])):
        m = bin_means(d.get(key, []))
        cells = [f"{m[k][0]:.3f} ({m[k][1]})" if k in m else "-" for k in range(len(BINS))]
        lines.append(f"| {short(ctl)} | {kind} | " + " | ".join(cells) + " |")
    return lines


def merge(groups, by_kind):
    """by_kind가 거짓이면 구간 종류를 '전체'로 합친다."""
    out = {}
    for (ctl, kind), d in groups.items():
        k = (ctl, kind if by_kind else "전체")
        for key, v in d.items():
            out.setdefault(k, {}).setdefault(key, []).extend(v)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", nargs="+", required=True, metavar="MOTION_DIR SUMMARY_CSV")
    ap.add_argument("--drop", default="", help="뺄 구간 idx(쉼표)")
    ap.add_argument("--end-skip", type=float, default=0.0, help="구간 끝 자리에서 이 거리(m) 안의 표본을 뺀다")
    a = ap.parse_args(argv)
    if len(a.real) % 2:
        ap.error("--real은 MOTION_DIR SUMMARY_CSV 짝이다")
    drop = {int(x) for x in a.drop.split(",") if x}
    groups = {}
    for motion, summ in zip(a.real[::2], a.real[1::2], strict=True):
        for k, d in real_samples(Path(motion), Path(summ), drop, a.end_skip).items():
            for key, v in d.items():
                groups.setdefault(k, {}).setdefault(key, []).extend(v)
    for by_kind in (False, True):
        g = merge(groups, by_kind)
        for key, title in (("all_cmd", "라이다 전 방향 최솟값 · 명령 vx"), ("side_cmd", "라이다 옆 구역 최솟값 · 명령 vx"),
                           ("all_odom", "라이다 전 방향 최솟값 · odom vx"), ("side_odom", "라이다 옆 구역 최솟값 · odom vx")):
            print(f"\n{title}{' (구간 종류별)' if by_kind else ''}: 평균 m/s (표본 수)\n")
            print("\n".join(table(g, key)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
