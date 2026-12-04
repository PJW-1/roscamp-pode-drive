#!/usr/bin/env python3
"""compute_bench의 samples.csv에서 경우마다 p95와 50 ms 초과 수를 내고 상한과 견준다. ROS 없이 돈다.
    python3 samples_p95.py logs/compute_bench/<날짜_시각>/samples.csv --max-p95 25 --slow-ms 50
종료 코드: 0 모든 경우 통과, 1 하나라도 미달, 2 자료 없음.
"""
import argparse
import csv
import math
import sys


def p95(values):
    ordered = sorted(values)
    return ordered[max(1, math.ceil(0.95 * len(ordered))) - 1]


def check(rows, max_p95, slow_ms):
    """[{case, ms}] -> [(case, n, p95, over), ...], 모두 통과했는지."""
    by_case = {}
    for r in rows:
        by_case.setdefault(r["case"], []).append(float(r["ms"]))
    out = [(case, len(ms), p95(ms), sum(m > slow_ms for m in ms)) for case, ms in by_case.items()]
    return out, all(p <= max_p95 and over == 0 for _, _, p, over in out)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("samples")
    ap.add_argument("--max-p95", type=float, default=25.0)
    ap.add_argument("--slow-ms", type=float, default=50.0)
    args = ap.parse_args(argv)
    with open(args.samples, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print("no samples")
        return 2
    out, ok = check(rows, args.max_p95, args.slow_ms)
    for case, n, p, over in out:
        print(f"{case}: n={n} p95={p:.2f} ms over_{args.slow_ms:g}ms={over}")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
