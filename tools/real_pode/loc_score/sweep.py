#!/usr/bin/env python3
"""AMCL 값 묶음을 bag마다 · 시작 시각마다 돌리고 채점한다.

    python3 sweep.py <자료 폴더> <묶음.json> <out.json> <bag 이름 ...> [--jobs 8] [--domain 86]

자료 폴더에는 bags/<이름>/*.mcap과 truth/<이름>.npz가 있고, 이름은 로봇 이름으로 끝난다.
묶음.json은 {"이름": {AMCL 값}}.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

import bagdata as bd
import numpy as np
import score as sc
import truth as tr

HERE = Path(__file__).resolve().parent
T1 = {"fix1_pode2": 1797420172.0}  # 20:22:52 물체에 닿기 앞까지만 채점한다


def ekf_of(over, b, key="_ekf"):
    """묶음의 "_ekf" · "_scan"은 폴더다. 그 안의 <bag 이름>.npz를 쓴다."""
    return str(Path(over[key]) / f"{b}.npz")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("sets")
    ap.add_argument("out")
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--domain", type=int, default=86)
    ap.add_argument("--repeat", type=int, default=3, help="시작을 0.37 s씩 늦춰 되풀이하는 수")
    a = ap.parse_args()
    skips = [round(0.37 * i, 2) for i in range(a.repeat)]
    sets = json.loads(Path(a.sets).read_text())
    data = {b: (tr.load(a.data / "bags" / b, b[-5:]), np.load(a.data / "truth" / f"{b}.npz")["truth"]) for b in a.bags}
    dom = Queue()
    for i in range(a.jobs):
        dom.put(a.domain + i)
    tmp = Path(tempfile.mkdtemp())

    def job(x):
        name, b, s = x
        n, out = dom.get(), tmp / f"{list(sets).index(name)}_{b}_{s}.npz"
        try:
            over = dict(sets[name])
            for key in ("_ekf", "_scan"):
                if key in over:
                    over[key] = ekf_of(over, b, key)
            r = subprocess.run([sys.executable, str(HERE / "replay.py"), str(a.data / "bags" / b), b[-5:], str(out),
                                json.dumps(over), "--skip", str(s)], capture_output=True, text=True, timeout=600,
                               env={**os.environ, "ROS_DOMAIN_ID": str(n), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
        finally:
            dom.put(n)
        if not out.exists():
            return name, b, s, None, r.stderr.strip().splitlines()[-1:]
        z = np.load(out)
        return name, b, s, z["m2o"], (int(z["lost"]), float(np.percentile(z["took"], 90)) * 1e3)

    res = {n: {} for n in sets}
    with ThreadPoolExecutor(a.jobs) as ex:
        for name, b, s, m, info in ex.map(job, [(n, b, s) for n in sets for b in a.bags for s in skips]):
            if m is None:
                print("실패", name, b, s, info, flush=True)
                continue
            d, T = data[b]
            if "_ekf" in sets[name]:
                d = bd.with_odom(d, np.load(ekf_of(sets[name], b))["odom"])
            r = sc.summary(d, T, m, 0.0, T1.get(b, np.inf))
            for k in ("c", "each_corner", "each_piece"):
                r[k] = [round(float(v), 3) for v in r[k]]
            r.update(no_answer=info[0], ms90=info[1])
            if b in T1:  # 닿은 뒤 정답과 벌어진 거리의 최대(기록용)
                E = sc.errors(d, T, m)
                E = E[E[:, 0] > T1[b]]
                r["hit_jump"] = float(100 * np.hypot(E[:, 1], E[:, 2]).max())
            res[name].setdefault(b, []).append({k: (v if isinstance(v, (list, dict)) else round(float(v), 3)) for k, v in r.items()})
    Path(a.out).write_text(json.dumps(res, ensure_ascii=False))
    table(res)


def pooled(res, name, key=90, bags=None):
    c = [v for b, rs in res[name].items() if not bags or b in bags for r in rs for v in r["c"]]
    return float(np.percentile(c, key))


def table(res):
    print("| 묶음 | 코너 뒤 방향 중앙값 · 90 % (도) | bag마다 90 % | 주행 방향 90 % | 자리 중앙값 · 95 % (cm) bag마다 | 잃음 | 갱신 90 % ms |\n|---|---|---|---|---|---|---|")
    for n in sorted((n for n in res if res[n]), key=lambda n: pooled(res, n)):
        m = {b: {k: np.mean([r[k] for r in rs]) for k in ("corner90", "yaw90", "pos50", "pos95", "ms90")} for b, rs in res[n].items()}
        lost = sum(int(r["lost"]) for rs in res[n].values() for r in rs)
        j = lambda k: " · ".join(f"{v[k]:.2f}" for v in m.values())  # noqa: E731
        print(f"| {n} | {pooled(res, n, 50):.2f} · {pooled(res, n):.2f} | {j('corner90')} | {j('yaw90')} |"
              f" {j('pos50')} // {j('pos95')} | {lost} | {np.mean([v['ms90'] for v in m.values()]):.1f} |")


if __name__ == "__main__":
    main()
