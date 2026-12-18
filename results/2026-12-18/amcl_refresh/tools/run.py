#!/usr/bin/env python3
"""끔 · 켬 재생을 bag마다 · 시작 시각마다 돌려 결과 npz를 남긴다(판정은 judge.py).

    python3 run.py <자료 폴더> <out 폴더> [--jobs 6] [--domain 170] [--bags 이름 ...] [--sets off on]

자료 폴더에는 bags/<이름>/*.mcap과 truth/<이름>.npz가 있다(이름은 로봇 이름으로 끝남).
결과는 <out>/<묶음>_<bag>_<시작 늦춤>.npz. 이미 있으면 다시 돌지 않는다. 실패하면 한 번 더 돈다.
"""
import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

HERE = Path(__file__).resolve().parent
REPLAY = HERE.parents[3] / "tools" / "real_pode" / "loc_score" / "replay.py"
BAGS = ["fix1_pode1", "na6_pode1", "fix1_pode2", "na3_pode2", "na4_pode2", "na5_pode2", "na6_pode2",
        "s8int_pode1", "s8run_pode1", "s8int_pode2", "s8run_pode2", "stoff_pode2", "ston_pode2"]
ALPHA = {f"alpha{i}": 0.05 for i in range(1, 5)}  # real_1217.conf의 AMCL_ALPHA
SETS = {"off": dict(ALPHA), "on": dict(ALPHA, _refresh=dict(period_s=2.0, still_s=1.0))}
SKIPS = (0.0, 0.37, 0.74)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--domain", type=int, default=170)
    ap.add_argument("--bags", nargs="+", default=BAGS)
    ap.add_argument("--sets", nargs="+", default=list(SETS))
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    dom = Queue()
    for i in range(a.jobs):
        dom.put(a.domain + i)

    def once(name, b, s, out):
        n = dom.get()
        try:
            r = subprocess.run(["nice", "-n", "19", sys.executable, str(REPLAY), str(a.data / "bags" / b), b[-5:],
                                str(out), json.dumps(SETS[name]), "--skip", str(s)],
                               capture_output=True, text=True, timeout=1800,
                               env={**os.environ, "ROS_DOMAIN_ID": str(n), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
        except subprocess.TimeoutExpired:
            return "시간 초과"
        finally:
            dom.put(n)
        return r.stdout.strip().splitlines()[-1:] if out.exists() else ("실패", r.stderr.strip().splitlines()[-3:])

    def job(x):
        name, b, s = x
        out = a.out / f"{name}_{b}_{s}.npz"
        if out.exists():
            return name, b, s, "있음"
        msg = once(name, b, s, out)
        if not out.exists():  # plan.md 7절: 한 번 다시 돈다
            msg = (msg, "다시", once(name, b, s, out))
        return name, b, s, msg

    work = [(n, b, s) for b in a.bags for n in a.sets for s in SKIPS]
    with ThreadPoolExecutor(a.jobs) as ex:
        for r in ex.map(job, work):
            print(*r, flush=True)


if __name__ == "__main__":
    main()
