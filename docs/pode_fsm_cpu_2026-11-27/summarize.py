#!/usr/bin/env python3
"""rounds.txt에서 갈래 × 조건 CPU 평균 ± SE와, main 대비 바퀴별 차이(평균 ± SE)를 낸다."""
import collections
import math
import re
import sys

pat = re.compile(r"^r(\d+)_(\w+?)_(main|p1|p2|p12): pode_fsm CPU ([\d.]+) %")
vals = collections.defaultdict(dict)
for line in open(sys.argv[1], encoding="utf-8"):
    m = pat.match(line.strip())
    if m:
        r, cond, label, cpu = m.groups()
        vals[(cond, label)][int(r)] = float(cpu)


def mse(xs):
    n = len(xs)
    mean = sum(xs) / n
    se = math.sqrt(sum((x - mean) ** 2 for x in xs) / (n - 1) / n) if n > 1 else math.nan
    return mean, se


for (cond, label), byr in sorted(vals.items()):
    mean, se = mse(list(byr.values()))
    line = f"{cond:11s} {label:5s} n={len(byr)} {mean:5.1f} ± {se:.1f} %"
    base = vals.get((cond, "main"), {})
    if label != "main" and base:
        d = [base[r] - byr[r] for r in byr if r in base]
        dm, ds = mse(d)
        verdict = "2SE 넘게 줄었다" if dm > 2 * ds else "2SE 안 된다"
        line += f"   main-후보 {dm:+5.1f} ± {ds:.1f} %p ({verdict})"
    print(line)
