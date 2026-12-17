# ---- 길이 바뀐 까닭:  why.py <runs 폴더> <푼 bag 폴더> > why.txt. 새 판 없이 judge.py와 같은 기록만 읽는다(판정에 쓰지 않음) ----
import bisect
import math
import re
import sys
from collections import Counter

from judge import NEAR_M, changes, load, poses
from drives import CELLS, DRIVES, PHASES, RUNS
from pode_plan_keep.route import check_route, distance_ahead

# 로그 시각은 벽시계라, 적힌 새 길 · 옛 길 길이로 기록과 짝짓는다
LINE = re.compile(r"changed the route: new plan ([\d.]+) m, old ([\d.]+) m \((.*)\)$", re.M)


def kind(reason):
    if "within near_block_m" in reason:
        return "가까운 막힘"
    if "blocked at" in reason:
        return "막힘 2 s"
    return {"the robot is off the kept route": "로봇이 길에서 벗어남", "the new plan is clearly shorter": "새 길이 짧음"}.get(reason, reason)


def rest(way, at):
    return way[min(range(len(way)), key=lambda j: math.dist(way[j], at)):]


def main():
    runs, bags = sys.argv[1:]
    where = {run: poses(f"{bags}/{run}_robot.mcap", r[1]) for run, r in RUNS.items()}
    for cell, label, _ in CELLS:
        count, near = Counter(), []
        for d, (run, first, _, _) in DRIVES.items():
            times, at = where[run]
            for p in PHASES:
                name = f"{runs}/{cell}_{d}_p{str(p).replace('.', '')}"
                _, kept, grids = load(name, RUNS[run][1])
                said = [(float(a), float(b), kind(w)) for a, b, w in LINE.findall(open(name + ".log").read())]
                for t, *_ , side, old, new in changes(kept):
                    why = min(said, key=lambda s: abs(s[0] - new) + abs(s[1] - old), default=(9, 9, ""))
                    why = why[2] if abs(why[0] - new) + abs(why[1] - old) < 0.04 else "길을 못 만든 뒤 새로 받음 · 같은 길로 봄"
                    count[why] += 1
                    if why != "가까운 막힘":
                        continue
                    here = at[max(0, bisect.bisect_right(times, t) - 1)]
                    left = rest([w for s, w in kept if s < t][-1], here)
                    ahead = distance_ahead(left, check_route([g for s, g in grids if s <= t][-1], left))
                    # 그 뒤에 온 지도에서 떠난 길이 처음으로 깨끗해진 때
                    clear = next((s - t for s, g in grids if s > t and not isinstance(check_route(g, left), tuple)), None)
                    near.append((d, p, t - first, ahead, clear, side, new - old))
        print(f"## {label}: 길 바뀜 {sum(count.values())} {dict(count)}")
        if near:
            print(f"가까운 막힘으로 바꾼 {len(near)}번")
            print("  막힌 점까지 거리:", {f"{a} ~ {b} m": sum(n[3] is not None and a <= n[3] < b for n in near)
                                     for a, b in ((0, 0.05), (0.05, 0.2), (0.2, 0.35), (0.35, NEAR_M + 0.01))})
            soon = [n for n in near if n[4] is not None and n[4] <= 2.0]
            print(f"  바꾼 뒤 2 s 안에 떠난 길이 다시 깨끗해짐: {len(soon)} / {len(near)}")
            for n in near:
                print(f"  {n[0]} 늦춤 {n[1]}: 첫 요청 뒤 {n[2]:.1f} s, 막힌 점 {'-' if n[3] is None else format(n[3], '.2f')} m 앞, "
                      f"떠난 길 깨끗해짐 {'안 됨' if n[4] is None else format(n[4], '.1f') + ' s 뒤'}{', 옆 통로로' if n[5] else ''}, 길이 {n[6]:+.2f} m")


main()
