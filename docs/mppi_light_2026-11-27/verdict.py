"""MPPI 경량화 1단계 판정: 두 묶음의 legs.csv를 읽어 장면마다 후보와 L0를 보고서 3절 규칙으로 견준다.
  python3 docs/mppi_light_2026-11-27/verdict.py [--all-legs | --truth-band] \
      <A 묶음 legs.csv ...> -- <B 묶음 legs.csv ...>
성공 · 접촉은 모든 판으로 센다. 시간은 통로 판만 쓰고(3절), 장면에 통로 판이 하나도 없으면 모든 판을 쓴다.
한쪽에 성공한 통로 판이 둘 미만이면 시간을 견줄 수 없어 '판정 불가'다.
--all-legs는 시간도 모든 판으로 본다(참고).
--truth-band는 통로 판을 실제 궤적만으로 정한다(truth_in_band, 계획 경로는 보지 않음).
실제 궤적을 모르는 판이 장면에 있으면 그 장면의 시간은 판정 불가다.
어느 장면에도 판이 없는 단계(이번에 돌지 않은 단계)는 건너뛰고,
돈 단계의 판이 한 장면에서 빠지면 그 장면은 판정 불가다.
칸마다 실시간 비 0.9 미만 판 수를 함께 적는다.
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
                r["in_corridor"] = r["in_corridor"] == "True"
                # 실제 궤적을 모르는 판(빈 칸)은 None으로 둔다
                tb = r.get("truth_in_band")
                r["truth_in_band"] = None if tb in (None, "") else tb == "True"
                rtf = r.get("rtf")
                r["rtf"] = float(rtf) if rtf not in (None, "") else None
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


def slow(legs):
    # 실시간 비를 모르는 판이 있으면 셀 수 없다
    return "-" if any(r["rtf"] is None for r in legs) else str(sum(r["rtf"] < 0.9 for r in legs))


def compare(rows, scene, cand, base, all_legs=False, truth=False):
    a = [r for r in rows if r["scenario"] == scene and r["name"] == cand]
    b = [r for r in rows if r["scenario"] == scene and r["name"] == base]
    if not a or not b:
        # 이번에 돌지 않은 단계는 건너뛰고, 돈 단계의 판이 이 장면에서 빠졌으면 판정 불가다
        if not any(r["name"] == cand for r in rows) or not any(r["name"] == base for r in rows):
            return None, None
        return (f"| {scene} | {cand} - {base} | 판 없음 ({len(a)} vs {len(b)}판)"
                " | - | - | - | 판정 불가 |"), False
    band = "truth_in_band" if truth else "in_corridor"
    # 실제 궤적을 모르는 판이 있으면 통로 판을 가를 수 없다
    unknown = truth and not all_legs and any(
        r[band] is None for r in rows if r["scenario"] == scene)
    ka, kb = sum(r["ok"] for r in a), sum(r["ok"] for r in b)
    ca, cb = sum(r["collisions"] > 0 for r in a), sum(r["collisions"] > 0 for r in b)
    corridor = not all_legs and any(r[band] for r in rows if r["scenario"] == scene)
    ta = [r["time_s"] for r in a if r["ok"] and (r[band] or not corridor)]
    tb = [r["time_s"] for r in b if r["ok"] and (r[band] or not corridor)]
    d, se = (None, None) if unknown else welch(ta, tb)
    worse = kb - ka > 1 or ca > cb or (d is not None and d > 2 * se)
    # 시간을 견줄 수 없으면 '같다'로 보지 않는다
    verdict = "같지 않다" if worse else ("판정 불가" if d is None else "같다")
    same = verdict == "같다"
    t = (f"{d:+.2f} ± {se:.2f}" if d is not None else "-") + f" ({len(ta)}/{len(tb)}판"
    t += (", 실제 궤적 통로 판)" if truth else ", 통로 판)") if corridor else ")"
    return (f"| {scene} | {cand} - {base} | {ka}/{len(a)} vs {kb}/{len(b)} | {ca} vs {cb}"
            f" | {t} | {slow(a)} vs {slow(b)} | {verdict} |"), same


def main():
    args = sys.argv[1:]
    all_legs = "--all-legs" in args
    truth = "--truth-band" in args
    args = [a for a in args if a not in ("--all-legs", "--truth-band")]
    k = args.index("--")
    rows = load(args[:k], "A") + load(args[k + 1:], "B")
    scenes = list(dict.fromkeys(r["scenario"] for r in rows))
    print("| 장면 | 비교 | 성공 | 접촉 판 | 시간 차이 s (Welch ± SE, 견준 판 수)"
          " | 실시간 비 0.9 미만 판 | 판정 |")
    print("|---|---|---|---|---|---|---|")
    verdict = {}
    for cand in CANDS:
        for sc in scenes:
            line, same = compare(rows, sc, cand, BASE, all_legs, truth)
            if line:
                verdict.setdefault(cand, []).append(same)
                print(line)
    for sc in scenes:
        for pair in (("FollowPathGoal@10Hz", "FollowPathGoal@20Hz"), ("FollowPathGoal@20Hz", BASE)):
            line = compare(rows, sc, *pair, all_legs, truth)[0]
            if line:
                print(line)
    ok = [c for c in verdict if all(verdict[c])]
    print()
    print("모든 장면에서 L0와 같다:", ", ".join(ok) if ok else "없음")


if __name__ == "__main__":
    main()
