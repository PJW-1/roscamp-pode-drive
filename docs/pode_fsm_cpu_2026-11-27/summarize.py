#!/usr/bin/env python3
"""rounds.txt에서 갈래 × 조건 CPU 평균 ± SE와, main 대비 바퀴별 차이(평균 ± SE)를 낸다.

주행 조건(drive*) 판은 끝 상태 MOVING, move_to 1개, follow_path 1개, 끝난 move_to 0개일 때만 센다."""
import collections
import math
import os
import re
import sys

pat = re.compile(r"^r(\d+)_(\w+?)_(main|p1|p2|p12): pode_fsm CPU ([\d.]+) %")
check = re.compile(r"^(r\d+_\w+?_(?:main|p1|p2|p12)) (state|move_to sent|follow_path goals"
                   r"|move_to ended): (\S+)")
vals = collections.defaultdict(dict)
facts = collections.defaultdict(dict)
lines = open(sys.argv[1], encoding="utf-8").read().splitlines()
for line in lines:
    m = check.match(line.strip())
    if m:
        facts[m.group(1)][m.group(2)] = m.group(3)
# 끝난 move_to 수: measure.sh가 측정 끝에 적은 값을 쓰고, 없을 때(옛 판)만 재현 로그에서 센다
here = os.path.dirname(os.path.abspath(sys.argv[1]))
for key in list(facts):
    log = os.path.join(here, f"{key}.replay.log")
    if "move_to ended" not in facts[key] and os.path.exists(log):
        with open(log, encoding="utf-8") as f:
            facts[key]["move_to ended"] = str(sum(x.startswith("move_to ended") for x in f))
MIN_PAIRS = 3
GOOD = {"state": "MOVING", "move_to sent": "1", "follow_path goals": "1", "move_to ended": "0"}
for line in lines:
    m = pat.match(line.strip())
    if m:
        r, cond, label, cpu = m.groups()
        key = f"r{r}_{cond}_{label}"
        if cond.startswith("drive") and any(facts[key].get(k) != v for k, v in GOOD.items()):
            print(f"빼는 판 {key}: {facts[key]}")
            continue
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
    if label != "main":
        d = [base[r] - byr[r] for r in byr if r in base]
        if not d:
            print(line + f"   (판정 불가: main과 짝인 바퀴 0개 < {MIN_PAIRS})")
            continue
        dm, ds = mse(d)
        # 채택 조건은 짝 바퀴 3개 이상
        if len(d) < MIN_PAIRS:
            verdict = f"판정 불가: 짝 {len(d)}개 < {MIN_PAIRS}"
        else:
            verdict = "2SE 넘게 줄었다" if dm > 2 * ds else "2SE 안 된다"
        line += f"   main-후보 {dm:+5.1f} ± {ds:.1f} %p ({verdict})"
    print(line)
