"""MPPI 경량화 1단계 판정: 두 묶음의 legs.csv를 읽어 장면마다 후보와 L0를 보고서 3절 규칙으로 견준다.
  python3 docs/mppi_light_2026-11-27/verdict.py <A 묶음 legs.csv ...> -- <B 묶음 legs.csv ...>
"""
import csv
import math
import statistics
import sys

BASE = "FollowPathMPPI_L0"
CANDS = ["FollowPathMPPI_L1", "FollowPathMPPI_L2", "FollowPathMPPI_L3", "FollowPathMPPI_L4"]


def load(paths, group):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                r["ok"] = r["ok"] == "True"
                r["time_s"] = float(r["time_s"])
                r["collisions"] = int(r["collisions"])
                ctl = r["controller"]
                # 두 묶음의 RPP를 나눠 부른다
                hz = "20" if group == "A" else "10"
                r["name"] = f"{ctl}@{hz}Hz" if ctl == "FollowPathGoal" else ctl
                rows.append(r)
    return rows


def welch(a, b):
    if len(a) < 2 or len(b) < 2:
        return None, None
    d = statistics.fmean(a) - statistics.fmean(b)
    return d, math.sqrt(statistics.variance(a) / len(a) + statistics.variance(b) / len(b))


def compare(rows, scene, cand, base):
    a = [r for r in rows if r["scenario"] == scene and r["name"] == cand]
    b = [r for r in rows if r["scenario"] == scene and r["name"] == base]
    ka, kb = sum(r["ok"] for r in a), sum(r["ok"] for r in b)
    ca, cb = sum(r["collisions"] > 0 for r in a), sum(r["collisions"] > 0 for r in b)
    d, se = welch([r["time_s"] for r in a if r["ok"]], [r["time_s"] for r in b if r["ok"]])
    same = kb - ka <= 1 and ca <= cb and (d is None or d <= 2 * se)
    if d is None:
        same = False  # 시간을 견줄 수 없으면 '같다'로 보지 않는다
    t = "-" if d is None else f"{d:+.2f} ± {se:.2f}"
    verdict = "같다" if same else "같지 않다"
    return (f"| {scene} | {cand} - {base} | {ka}/{len(a)} vs {kb}/{len(b)} | {ca} vs {cb}"
            f" | {t} | {verdict} |"), same


def main():
    args = sys.argv[1:]
    k = args.index("--")
    rows = load(args[:k], "A") + load(args[k + 1:], "B")
    scenes = list(dict.fromkeys(r["scenario"] for r in rows))
    print("| 장면 | 비교 | 성공 | 접촉 판 | 시간 차이 s (Welch ± SE) | 판정 |")
    print("|---|---|---|---|---|---|")
    verdict = {}
    for cand in CANDS:
        for sc in scenes:
            line, same = compare(rows, sc, cand, BASE)
            verdict.setdefault(cand, []).append(same)
            print(line)
    for sc in scenes:
        print(compare(rows, sc, "FollowPathGoal@10Hz", "FollowPathGoal@20Hz")[0])
        print(compare(rows, sc, "FollowPathGoal@20Hz", BASE)[0])
    ok = [c for c in CANDS if all(verdict[c])]
    print()
    print("모든 장면에서 L0와 같다:", ", ".join(ok) if ok else "없음")


if __name__ == "__main__":
    main()
