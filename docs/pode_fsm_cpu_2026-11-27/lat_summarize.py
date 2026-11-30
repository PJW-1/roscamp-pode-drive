#!/usr/bin/env python3
"""lat_rounds.sh의 lat_rounds.txt를 갈래별로 모아 두 기준을 판정한다.

사용: lat_summarize.py <lat_rounds.txt> <기준 라벨> <후보 라벨>
- 판 시작 때 gz가 돌았거나 1분 load가 3 이상이면 그 판은 두 기준 모두에서 뺀다.
- 자세 지연: 끝 상태 MOVING, move_to 1 · follow_path 1 · 끝난 move_to 0, 지연 표본이 있는 판만 센다.
  판 평균의 갈래 평균을 비교하고, 후보 − 기준이 2 × Welch SE 이하이면 통과(갈래마다 3판 미만이면 판정 불가).
- 종료 경고: fsm 로그에 RCLError, "exception was never retrieved", Destroyable, Traceback 중 하나라도 있는 판을 센다.
  후보의 그런 판 수 ≤ 기준의 수이고 후보 RCLError 판이 0이면 통과(갈래마다 10판 미만이면 판정 불가).
"""
import math
import re
import statistics
import sys
from collections import defaultdict


def parse(path):
    runs, cur = {}, None
    for line in open(path, encoding="utf-8"):
        m = re.match(r"== r(\d+) (\S+) \S+ load ([\d.]+) \S+ \S+ gz (\d+)", line)
        if m:
            cur = f"r{m[1]}_{m[2]}"
            runs[cur] = dict(label=m[2], load=float(m[3]), gz=int(m[4]), lat=None, n=0,
                             state="", drive=None, warn=None, cpu=None)
            continue
        if cur is None or not line.startswith(cur + ":") and not line.startswith(cur + " "):
            continue
        run = runs[cur]
        if m := re.search(r"pose latency n=(\d+) mean=([\d.-]+) ms", line):
            run["n"], run["lat"] = int(m[1]), float(m[2])
        elif m := re.search(r"pode_fsm CPU ([\d.]+) %", line):
            run["cpu"] = float(m[1])
        elif m := re.search(r" state: (\S*)", line):
            run["state"] = m[1]
        elif m := re.search(r"move_to sent (\d+), follow_path goals (\d+), move_to ended (\d+)", line):
            run["drive"] = tuple(int(x) for x in m.groups())
        elif m := re.search(r"RCLError (\d+), never_retrieved (\d+), Destroyable (\d+), "
                            r"Traceback (\d+)", line):
            run["warn"] = tuple(int(x) for x in m.groups())
    return runs


def mean_se(xs):
    m = statistics.fmean(xs)
    return m, (statistics.stdev(xs) / math.sqrt(len(xs)) if len(xs) > 1 else math.nan)


def main():
    path, base, cand = sys.argv[1:4]
    runs = parse(path)
    lat, warn, cpu = defaultdict(list), defaultdict(list), defaultdict(list)
    for name, r in runs.items():
        if r["gz"] > 0 or r["load"] >= 3.0:
            print(f"{name}: excluded (load {r['load']}, gz {r['gz']})")
            continue
        if r["warn"] is not None:
            warn[r["label"]].append((name, r["warn"]))
        if r["state"] == "MOVING" and r["drive"] == (1, 1, 0) and r["n"] > 0:
            lat[r["label"]].append(r["lat"])
            if r["cpu"] is not None:
                cpu[r["label"]].append(r["cpu"])
        else:
            print(f"{name}: latency excluded (state {r['state']!r}, drive {r['drive']}, n {r['n']})")
    for label in (base, cand):
        xs = lat[label]
        if xs:
            m, se = mean_se(xs)
            c = statistics.fmean(cpu[label]) if cpu[label] else math.nan
            print(f"{label}: latency {m:.2f} ± {se:.2f} ms over {len(xs)} runs "
                  f"(run means {', '.join(f'{x:.2f}' for x in xs)}); CPU {c:.1f} %")
    # 자세 지연 판정
    if len(lat[base]) < 3 or len(lat[cand]) < 3:
        print("latency: 판정 불가 (갈래마다 3판 미만)")
    else:
        mb, sb = mean_se(lat[base])
        mc, sc = mean_se(lat[cand])
        se = math.sqrt(sb ** 2 + sc ** 2)
        d = mc - mb
        ok = d <= 2 * se
        print(f"latency: {cand} − {base} = {d:+.2f} ms, Welch SE {se:.2f}, 2 SE {2 * se:.2f} → "
              f"{'통과' if ok else '실패'}")
    # 종료 경고 판정
    bad = {}
    for label in (base, cand):
        rows = warn[label]
        flagged = [n for n, w in rows if any(w)]
        rcl = [n for n, w in rows if w[0]]
        bad[label] = (len(rows), len(flagged), len(rcl))
        print(f"{label}: shutdown runs {len(rows)}, with warning {len(flagged)} {flagged}, "
              f"RCLError {len(rcl)}")
    if bad[base][0] < 10 or bad[cand][0] < 10:
        print("shutdown: 판정 불가 (갈래마다 10판 미만)")
    else:
        ok = bad[cand][1] <= bad[base][1] and bad[cand][2] == 0
        print(f"shutdown: {'통과' if ok else '실패'}")


if __name__ == "__main__":
    main()
