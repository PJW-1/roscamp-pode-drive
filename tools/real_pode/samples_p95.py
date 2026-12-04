#!/usr/bin/env python3
"""compute_bench 결과 폴더를 판정한다(docs/smac_lattice_criteria_2026-12-04.md 3절). ROS 없이 돈다.
    python3 samples_p95.py <compute_bench --out 폴더> --cases rpp mppi_l1 --n 600 \\
        [--plans <plan_bench 1 Hz 판>/plans.csv]
폴더에 있어야 할 것: samples.csv · runs.csv(compute_bench), exit_code.txt(compute_bench 종료 코드, 부른 셸이
남긴다), --plans를 줄 때 window.txt(compute_bench 시작 · 끝 epoch 초 두 개).
통과: compute_bench 종료 코드 0, 경우마다 runs.csv의 호출 수가 --n이고 오류 0, samples p95가 상한 이하,
--slow-ms 초과 0. --plans가 있으면 그 창 전체에서 계획이 1 Hz로 겹쳤는지(창 시작 이전의 가장 가까운 계획,
창 안 계획, 창 끝 이후의 가장 가까운 계획이 모두 성공이고 그 연속 간격이 MAX_GAP_S 이하)도 본다.
종료 코드: 0 통과, 1 미달.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

MAX_GAP_S = 2.5  # 1 Hz 계획 사이 간격 상한(한 번 늦어도 2.5 s 안)


def p95(values):
    ordered = sorted(values)
    return ordered[max(1, math.ceil(0.95 * len(ordered))) - 1]


def _rows(path: Path):
    if not path.is_file():
        return None
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def judge(folder, cases, n, max_p95, slow_ms):
    """-> (통과?, 설명 줄들)."""
    folder = Path(folder)
    lines, ok = [], True
    code_file = folder / "exit_code.txt"
    code = code_file.read_text().strip() if code_file.is_file() else None
    if code != "0":
        lines.append(f"compute_bench exit code {code!r} (need 0)")
        ok = False
    runs = {r["case"]: r for r in (_rows(folder / "runs.csv") or [])}
    samples = {}
    for r in _rows(folder / "samples.csv") or []:
        samples.setdefault(r["case"], []).append(float(r["ms"]))
    for case in cases:
        run, ms = runs.get(case), samples.get(case, [])
        if run is None or not ms:
            lines.append(f"{case}: missing in runs.csv or samples.csv")
            ok = False
            continue
        calls, errors = int(run["n"]), int(run["errors"])
        p, over = p95(ms), sum(m > slow_ms for m in ms)
        good = calls == n and len(ms) == n and errors == 0 and p <= max_p95 and over == 0
        lines.append(f"{case}: n={calls}/{n} errors={errors} p95={p:.2f} ms "
                     f"over_{slow_ms:g}ms={over} {'ok' if good else 'FAIL'}")
        ok = ok and good
    return ok, lines


def overlap(folder, plans):
    """compute_bench 창(window.txt) 내내 1 Hz 계획이 돌았는지 -> (통과?, 설명)."""
    start, end = (float(v) for v in (Path(folder) / "window.txt").read_text().split())
    timed = sorted(plans, key=lambda p: float(p["t_wall"]))
    inside = [p for p in timed if start <= float(p["t_wall"]) <= end]
    # 창 경계를 덮는 가장 가까운 앞 · 뒤 계획까지 넣어 연속 간격을 본다
    prev = [p for p in timed if float(p["t_wall"]) <= start][-1:]
    nxt = [p for p in timed if float(p["t_wall"]) >= end][:1]
    edges = [id(p) for p in prev + nxt]
    seq = prev + [p for p in inside if id(p) not in edges] + nxt
    times = [float(p["t_wall"]) for p in seq]
    gaps = [b - a for a, b in zip(times, times[1:], strict=False)]
    before, after = bool(prev), bool(nxt)
    all_ok = all(str(p["ok"]) == "True" for p in seq)
    worst = max(gaps) if gaps else math.inf
    good = before and after and all_ok and bool(inside) and worst <= MAX_GAP_S
    return good, (f"overlap: window {end - start:.0f} s, plans inside {len(inside)}, "
                  f"all ok {all_ok}, planned before/after {before}/{after}, "
                  f"max gap {worst:.2f} s {'ok' if good else 'FAIL'}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--cases", nargs="+", default=["rpp", "mppi_l1"])
    ap.add_argument("--n", type=int, required=True, help="경우마다 잰 호출 수(compute_bench --n)")
    ap.add_argument("--max-p95", type=float, default=25.0)
    ap.add_argument("--slow-ms", type=float, default=50.0)
    ap.add_argument("--plans", help="겹친 plan_bench 판의 plans.csv")
    args = ap.parse_args(argv)
    ok, lines = judge(args.folder, args.cases, args.n, args.max_p95, args.slow_ms)
    if args.plans:
        good, line = overlap(args.folder, _rows(Path(args.plans)) or [])
        ok = ok and good
        lines.append(line)
    print("\n".join(lines))
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
