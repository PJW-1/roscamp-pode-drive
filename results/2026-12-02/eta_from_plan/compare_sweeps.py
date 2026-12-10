"""고치기 전과 후의 cleaner_defer_sweep json을 판(조건, seed)마다 통째로 비교한다.

    python3 compare_sweeps.py BEFORE.json AFTER.json [...쌍]   # 다 같으면 종료 코드 0
"""
from __future__ import annotations

import json
import sys


def runs(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    keys = [(r["condition"], r["seed"]) for r in data["runs"]]
    if len(set(keys)) != len(keys):
        sys.exit(f"{path}: 같은 (조건, seed)가 겹친다")
    return dict(zip(keys, data["runs"])), data["rows"]


def main(argv):
    if not argv or len(argv) % 2:
        sys.exit("BEFORE AFTER 쌍으로 준다")
    ok = True
    for before, after in zip(argv[::2], argv[1::2]):
        a, rows_a = runs(before)
        b, rows_b = runs(after)
        same = [k for k in a if k in b and a[k] == b[k]]
        differ = sorted(k for k in a if k in b and a[k] != b[k])
        missing = sorted(set(a) ^ set(b))
        print(f"{before} vs {after}: {len(a)} runs, {len(same)} identical, "
              f"{len(differ)} differ, {len(missing)} missing; rows identical: {rows_a == rows_b}")
        for k in sorted(a):
            r = a[k]
            print(f"  {k[0]} seed {k[1]}: orders_end {r['orders_end']} t_end {r['t_end']} "
                  f"lap_s {r.get('lap_s')} deferrals {r.get('deferrals')} "
                  f"{'same' if k in same else 'DIFF'}")
        ok = ok and not differ and not missing and rows_a == rows_b
    print("ALL IDENTICAL" if ok else "NOT IDENTICAL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
