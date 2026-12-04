#!/usr/bin/env python3
"""H1 끔 = main: 한 작업 폴더에서 cleaner_defer_sweep.run_one을 조건 x seed로 돌려 판마다 JSON 한 줄로 쓴다.

    python3 h1_runs.py <작업 폴더> <출력.jsonl> [--jobs 4]

조건 default · d2_default · alone · d2_alone, seed 1~20(12-04 H1과 같은 판). 두 작업 폴더의 출력을
h1_compare.py로 견준다. 파라미터는 저장소 기본값 그대로다(clean_static_obstacle · clean_obstacle_skip_rest 끔).
"""
import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

CONDS = ("default", "d2_default", "alone", "d2_alone")


def _one(task):
    repo, name, seed = task
    sys.path.insert(0, str(Path(repo) / "tools"))
    import cleaner_defer_sweep as sweep
    cond = next(c for c in sweep.CONDITIONS if c[0] == name)
    return sweep.run_one(*cond, seed)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("repo")
    ap.add_argument("out")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seeds", type=int, nargs="+", default=list(range(1, 21)))
    args = ap.parse_args()
    tasks = [(str(Path(args.repo).resolve()), c, s) for c in CONDS for s in args.seeds]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        runs = list(pool.map(_one, tasks))
    with open(args.out, "w", encoding="utf-8") as f:
        for (_, c, s), run in zip(tasks, runs, strict=True):
            f.write(json.dumps({"cond": c, "seed": s, "run": run}, sort_keys=True) + "\n")
    print(f"{len(runs)} runs -> {args.out}")


if __name__ == "__main__":
    main()
