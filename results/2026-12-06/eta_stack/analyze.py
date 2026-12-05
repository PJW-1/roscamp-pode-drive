"""run_compare.py 출력(runs_<갈래>.json)으로 표를 만든다(12-05 eta_plan_wait/analyze.py를 고침).

    python analyze.py DIR BASE_RUNS_OFF > tables.md

BASE_RUNS_OFF는 후보 3 브랜치의 끔 판(results/2026-12-05/eta_plan_wait/runs/runs_off.json)이다.
"""
from __future__ import annotations

import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path

ARMS = ("base", "off", "dep", "early", "early_dep")
CONDS = ("default", "no_cleaner", "d2_default", "d2_no_cleaner")
FAILS = ("ROBOT_ISOLATED", "GOAL_FAILED", "DOCK_FAILED", "RETREAT_FAILED", "ROBOT_TIMEOUT",
         "DEADLOCK_SEEN")
WARNS = ("SILENT_STALL", "ROBOT_IDLE")


def load(d, base=None):
    out = {}
    for arm in ARMS:
        if arm == "base" and base is None:
            continue
        p = Path(base) if arm == "base" else Path(d) / f"runs_{arm}.json"
        if p.exists():
            out[arm] = {(r["condition"], r["seed"]): r
                        for r in json.loads(p.read_text(encoding="utf-8"))["runs"]}
    return out


def merged(runs, key):
    c = Counter()
    for r in runs:
        for v, n in r["hist"].get(key, {}).items():
            c[float(v)] += n
    return c


def hstats(c):
    n = sum(c.values())
    if not n:
        return None
    bias = sum(v * k for v, k in c.items()) / n
    mae = sum(abs(v) * k for v, k in c.items()) / n
    seen, p90 = 0, None
    for v, k in sorted(((abs(v), k) for v, k in c.items())):
        seen += k
        if seen >= 0.9 * n:
            p90 = v
            break
    return n, bias, mae, p90


def verdict(new, old, band):
    if old == 0:
        return "같음" if new == 0 else "나빠짐"
    r = (new - old) / old
    return "나아짐" if r < -band else "나빠짐" if r > band else "같음"


def main():
    d = sys.argv[1]
    data = load(d, sys.argv[2] if len(sys.argv) > 2 else None)
    p = print
    # ---- R1 ----
    if "base" in data and "off" in data:
        same = [k for k in data["base"] if k in data["off"]
                and all(data["base"][k][f] == data["off"][k][f]
                        for f in ("events_sha1", "orders_end", "stalled_at"))]
        p(f"## R1 회귀: 후보 3 끔(base) 대 이 브랜치 끔(off)\n\n같은 판 {len(same)} / {len(data['base'])}"
          f" (off 판 수 {len(data['off'])})\n")
        diff = sorted(set(data["base"]) - set(same))
        if diff:
            p("다른 판: " + ", ".join(f"{c}/{s}" for c, s in diff) + "\n")
    # ---- S, T, W 요약 ----
    p("## 갈래별 안전 · 완료 요약\n")
    p("| 갈래 | 판 | 주문 끝난 판 | 멈춤 판 | 900 s 넘김 | 실패 사건 합 | 불변식 위반 | guard_stops "
      "| SILENT_STALL · ROBOT_IDLE | WORK_EARLY 횟수 |")
    p("|---|---|---|---|---|---|---|---|---|---|")
    for arm, runs in data.items():
        rs = list(runs.values())
        p(f"| {arm} | {len(rs)} | {sum(r['orders_end'] is not None for r in rs)} "
          f"| {sum(r['stalled_at'] is not None for r in rs)} "
          f"| {sum(r['orders_end'] is None and r['stalled_at'] is None for r in rs)} "
          f"| {sum(r['fails'].get(c, 0) for r in rs for c in FAILS)} "
          f"| {sum(r['violations'] for r in rs)} | {sum(r['guard_stops'] for r in rs)} "
          f"| {sum(r['fails'].get(c, 0) for r in rs for c in WARNS)} "
          f"| {sum(r.get('work_early', 0) for r in rs)} |")
    p("")
    p("실패 사건 갈래별 내역: " + "; ".join(
        f"{arm} " + (", ".join(f"{c} {n}" for c, n in sorted(Counter(
            {c: sum(r['fails'].get(c, 0) for r in runs.values()) for c in FAILS + WARNS}).items())
            if n) or "없음") for arm, runs in data.items()) + "\n")
    for arm in ():
        if arm in data:
            ends, other = Counter(), Counter()
            for r in data[arm].values():
                ends.update(r["spot_wait_ends"])
                other.update(r.get("spot_wait_other", {}))
            p(f"{arm} 기다림 끝난 까닭(free 비어서 · limit 상한 · dock 도크 · other 그 밖 · "
              "no_end 끝 사건 없음 · twice 한 기다림의 두 번째 끝, 시각 차례로 짝지음): "
              + ", ".join(f"{k} {ends.get(k, 0)}"
                          for k in ("free", "limit", "dock", "other", "no_end", "twice"))
              + ("; 그 밖: " + ", ".join(f"{k} {n}" for k, n in other.items()) if other else "")
              + "\n")
    # ---- T ----
    p("## T 주문 완료 시간(짝지은 seed, 켬 - off)\n")
    p("| 갈래 | 조건 | 짝 수 | off 평균 s | 켬 평균 s | 차이 평균 s | 표준오차 s | 차이 % | 판정 |")
    p("|---|---|---|---|---|---|---|---|---|")
    for arm in ("dep", "early", "early_dep"):
        if arm not in data or "off" not in data:
            continue
        for cond in CONDS:
            pairs = [(data["off"][k]["orders_end"], data[arm][k]["orders_end"])
                     for k in data[arm] if k[0] == cond and k in data["off"]
                     and data["off"][k]["orders_end"] is not None
                     and data[arm][k]["orders_end"] is not None]
            if not pairs:
                continue
            diffs = [b - a for a, b in pairs]
            off_mean = statistics.mean(a for a, _ in pairs)
            mean = statistics.mean(diffs)
            se = statistics.stdev(diffs) / math.sqrt(len(diffs)) if len(diffs) > 1 else math.nan
            pct = 100 * mean / off_mean
            v = "나아짐" if pct < -2 else "나빠짐" if pct > 2 else "같음"
            if abs(mean) <= 2 * se:
                v += " (차이 확인 못 함)"
            p(f"| {arm} | {cond} | {len(pairs)} | {off_mean:.1f} | "
              f"{statistics.mean(b for _, b in pairs):.1f} | {mean:+.1f} | {se:.1f} | {pct:+.1f} | {v} |")
    p("")
    # ---- E1 ----
    p("## E1 ETA 시간 오차(예측 - 실제, s)\n")
    p("| 갈래 | 묶음 | 표본 | 평균 오차 | 평균 절대 오차 | 90% 절대 오차 |")
    p("|---|---|---|---|---|---|")
    mae = {}
    for arm, runs in data.items():
        for key, label in (("time_nav", "nav_goal 전체"), ("time_nav_longer", "nav_goal 경로 0.1 m 넘게 김"),
                           ("time_fixed", "고정 경로")):
            st = hstats(merged(runs.values(), key))
            if st:
                mae[(arm, key)] = st[2]
                p(f"| {arm} | {label} | {st[0]} | {st[1]:+.3f} | {st[2]:.3f} | {st[3]:.3f} |")
    p("")
    for new, old in (("dep", "off"), ("early", "off"), ("early_dep", "early"), ("early_dep", "off")):
        for key in ("time_nav", "time_nav_longer"):
            if (new, key) in mae and (old, key) in mae:
                p(f"- {new} 대 {old}, {key}: MAE {mae[(new, key)]:.3f} 대 {mae[(old, key)]:.3f} "
                  f"→ {verdict(mae[(new, key)], mae[(old, key)], 0.05)}")
    p("")
    # ---- 거리 ----
    p("## 거리 오차(참고, leg_left 예측 - 달린 거리, m)\n")
    p("| 갈래 | 묶음 | 예측 | 표본 | 평균 오차 | 평균 절대 오차 | 90% 절대 오차 |")
    p("|---|---|---|---|---|---|---|")
    for arm in ("off",):
        if arm not in data:
            continue
        for group, label in (("nav", "nav_goal 전체"), ("longer", "경로 0.1 m 넘게 김"),
                             ("fixed", "고정 경로")):
            for pred, plabel in (("straight", "곧은 선"), ("used", "경로(쓴 거리)"),
                                 ("done", "경로 + 끝 보정")):
                st = hstats(merged(data[arm].values(), f"dist_{group}_{pred}"))
                if st:
                    p(f"| {arm} | {label} | {plabel} | {st[0]} | {st[1]:+.3f} | {st[2]:.3f} "
                      f"| {st[3]:.3f} |")
    p("")
    # ---- 판별 ----
    p("## 판별 목록(멈춤 · 900 s 넘김 · 실패 사건이 있는 판)\n")
    for arm, runs in data.items():
        for (cond, seed), r in sorted(runs.items()):
            bad = (r["stalled_at"] is not None or r["orders_end"] is None
                   or any(r["fails"].get(c) for c in FAILS) or r["violations"])
            if bad:
                p(f"- {arm} {cond}/{seed}: orders_end {r['orders_end']}, 멈춤 {r['stalled_at']}, "
                  f"실패 {r['fails']}, 위반 {r['violations']}, WORK_EARLY {r.get('work_early', 0)}")


if __name__ == "__main__":
    main()
