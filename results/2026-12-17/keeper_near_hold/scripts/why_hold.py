# ---- 길이 바뀐 까닭과 재생이 부풀린 몫:  why_hold.py <runs 폴더> <푼 bag 폴더> > why.txt. 판정에 쓰지 않는다(뜻은 ../README.md) ----
import bisect
import math
import re
import sys
from collections import Counter

from judge_hold import CELLS, SKIP_M
from drives import DRIVES, PHASES, RUNS
from judge import changes, load, poses
from pode_plan_keep.route import check_route, distance_to, length

CLEAR_S, OFF_M = 2.0, 0.10
# 로그 시각은 벽시계라, 적힌 새 길 · 옛 길 길이로 기록과 짝짓는다
LINE = re.compile(r"changed the route: new plan ([\d.]+) m, old ([\d.]+) m \((.*)\)$", re.M)
SPOT = re.compile(r"blocked at \((-?[\d.]+), (-?[\d.]+)\)")
BLOCKS = ("몸 앞", "깜빡임", "진짜 막힘")
OTHERS = {"the robot is off the kept route": "로봇이 길에서 벗어남", "the new plan is clearly shorter": "새 길이 짧음"}


def near_index(way, p):
    return min(range(len(way)), key=lambda j: math.dist(way[j], p))


def main():
    runs, bags = sys.argv[1:]
    where = {run: poses(f"{bags}/{run}_robot.mcap", r[1]) for run, r in RUNS.items()}
    for cell, label in CELLS:
        count, puffed, lines = Counter(), Counter(), []
        for d, (run, first, _, _) in DRIVES.items():
            times, at = where[run]
            for p in PHASES:
                name = f"{runs}/{cell}_{d}_p{str(p).replace('.', '')}"
                _, kept, grids = load(name, RUNS[run][1])
                said = [(float(a), float(b), w) for a, b, w in LINE.findall(open(name + ".log").read())]
                read, taken = 0, None  # 읽은 로그 줄, 이 판에서 앞서 바꿔 받은 길
                for t, *_, side, old, new in changes(kept):
                    # 로그도 시간 순서라, 아직 안 쓴 줄에서 길이가 맞는 첫 줄을 쓴다
                    hit = next((i for i in range(read, len(said)) if abs(said[i][0] - new) + abs(said[i][1] - old) < 0.04), None)
                    reason, read = (None, read) if hit is None else (said[hit][2], hit + 1)
                    here = at[max(0, bisect.bisect_right(times, t) - 1)]
                    spot = SPOT.search(reason or "")
                    note = ""
                    if spot:
                        way = [w for s, w in kept if s < t][-1]
                        left = way[near_index(way, here):]
                        ahead = length(left[:near_index(left, (float(spot[1]), float(spot[2]))) + 1])
                        clear = next((s - t for s, g in grids if s > t and not isinstance(check_route(g, left), tuple)), None)
                        why = BLOCKS[0] if ahead < SKIP_M else BLOCKS[1] if clear is not None and clear <= CLEAR_S else BLOCKS[2]
                        note = (f", {'새 규칙' if 'near_block_m' in reason else 'hold_s'}, 막힌 점 {ahead:.2f} m 앞, 떠난 길 깨끗해짐 "
                                f"{'안 됨' if clear is None else format(clear, '.1f') + ' s 뒤'}")
                    else:
                        why = OTHERS.get(reason, "길을 못 만든 뒤 새로 받음 · 같은 길로 봄" if reason is None else reason)
                    count[why] += 1
                    puff = taken is not None and distance_to(taken, here) > OFF_M
                    puffed[why] += puff
                    taken = next(w for s, w in kept if s == t)
                    lines.append(f"  {d} 늦춤 {p}: 첫 요청 뒤 {t - first:.1f} s, {why}{note}{', 옆 통로로' if side else ''}, "
                                 f"길이 {new - old:+.2f} m{', 재생이 부풀림' if puff else ''}")
        print(f"## {label}: 길 바뀜 {sum(count.values())}번, 그 가운데 재생이 부풀린 것 {sum(puffed.values())}번")
        for why, n in count.most_common():
            print(f"- {why}: {n}번(부풀린 것 {puffed[why]})")
        print("\n".join(lines) + "\n")


main()
