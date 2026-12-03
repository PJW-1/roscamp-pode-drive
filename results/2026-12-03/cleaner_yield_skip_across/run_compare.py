"""clean_yield_skip_across 끔 · 켬 비교(헤드리스). 레포 뿌리에서:

    nice -n 19 python3 results/2026-12-03/cleaner_yield_skip_across/run_compare.py \
        --seeds 1-120 --jobs 3 --out results/2026-12-03/cleaner_yield_skip_across

판 하나는 tools/cleaner_defer_sweep.py의 run_one(조건, 지도, fleet, 덮어쓰기, seed)이다.
조건: default(v7) · d2_default(d2) × 끔(기본값 그대로) · 켬(clean_yield_skip_across: true).
판마다 runs/<지도>_<끔켬>_<seed>.json, 모아서 summary.json · summary.md를 남긴다.
기준은 docs/cleaner_yield_skip_across_criteria_2026-12-03.md.
"""
import argparse
import json
import statistics
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for sub in ("tools", "pc/fleet_core", "sim/fake_robots"):
    if str(REPO / sub) not in sys.path:
        sys.path.insert(0, str(REPO / sub))
import cleaner_defer_sweep as sw  # noqa: E402

MAPS = {"v7": "default", "d2": "d2_default"}
FLAGS = {"off": {}, "on": {"clean_yield_skip_across": True}}
CONTACT_M = 0.17  # 청소 로봇과 운반 로봇 중심 거리가 몸 지름(2 × footprint_radius_m) 아래면 접촉


def condition(name):
    return next(c for c in sw.CONDITIONS if c[0] == name)


def one(args):
    layout_key, flag, seed, out = args
    path = Path(out) / "runs" / f"{layout_key}_{flag}_{seed}.json"
    if path.exists():
        return json.loads(path.read_text())
    name, layout, kind, extra = condition(MAPS[layout_key])
    r = sw.run_one(name, layout, kind, {**extra, **FLAGS[flag]}, seed, None, False)
    r["map"], r["flag"] = layout_key, flag
    path.write_text(json.dumps(r, ensure_ascii=False))
    return r


def summary(rs):
    laps = [r["lap_s"] for r in rs if r["lap_s"] is not None]
    cov = [r["covered_planned"] for r in rs if r["covered_planned"] is not None]
    gaps = [r["min_gap"] for r in rs if r["min_gap"] is not None]
    ev = lambda c: sum(r["clean_yield_events"][c] for r in rs)  # noqa: E731
    return {
        "runs": len(rs),
        "clean_stuck": ev("CLEAN_STUCK"),
        "clean_home": ev("CLEAN_HOME"),
        "contact_runs": sum(r["min_gap"] is not None and r["min_gap"] < CONTACT_M for r in rs),
        "min_gap_min": min(gaps) if gaps else None,
        "violations": sum(len(r["violations"]) for r in rs),
        "violations_cleaner": sum(r["violations_cleaner"] for r in rs),
        "stalled_runs": sum(r["stalled_at"] is not None for r in rs),
        "unfinished_order_runs": sum(r["orders_end"] is None for r in rs),
        "laps_unfinished": sum(r["lap_s"] is None for r in rs),
        "lap_mean": statistics.mean(laps) if laps else None,
        "lap_median": statistics.median(laps) if laps else None,
        "covered_planned_mean": statistics.mean(cov) if cov else None,
        "lines_done_sum": sum(r["lines_done"] for r in rs),
        "lines_done_mean": statistics.mean(r["lines_done"] for r in rs),
        "lines_total": rs[0]["lines_total"],
    }


ROWS = [("CLEAN_STUCK 합", "clean_stuck", 0), ("CLEAN_HOME 합", "clean_home", 0),
        ("접촉 판(중심 거리 < 0.17 m)", "contact_runs", 0), ("최소 중심 거리(m)", "min_gap_min", 4),
        ("위반 합", "violations", 0), ("청소 로봇 위반", "violations_cleaner", 0),
        ("멈춘 판", "stalled_runs", 0), ("주문 못 끝낸 판", "unfinished_order_runs", 0),
        ("첫 바퀴 못 끝낸 판", "laps_unfinished", 0),
        ("바퀴 시간 평균(s)", "lap_mean", 1), ("바퀴 시간 중앙값(s)", "lap_median", 1),
        ("covered_planned 평균", "covered_planned_mean", 4),
        ("끝낸 줄 합", "lines_done_sum", 0), ("끝낸 줄 평균", "lines_done_mean", 2),
        ("줄 수", "lines_total", 0)]


def fmt(v, d):
    return "-" if v is None else (f"{v:.{d}f}" if d else str(v))


def markdown(table, commit, seeds, wall):
    lines = ["# clean_yield_skip_across 끔 · 켬 헤드리스 비교 요약", "",
             f"- 코드: {commit}", f"- seed: {seeds[0]}~{seeds[-1]} ({len(seeds)}개), 판 {4 * len(seeds)}",
             f"- 벽시계: {wall:.0f} s", "",
             "| 값 | v7 끔 | v7 켬 | d2 끔 | d2 켬 |", "|---|---|---|---|---|"]
    for label, key, d in ROWS:
        lines.append(f"| {label} | " + " | ".join(fmt(table[m][f][key], d)
                                                  for m in MAPS for f in FLAGS) + " |")
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="1-120")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent))
    a = ap.parse_args()
    lo, hi = (int(x) for x in a.seeds.split("-"))
    seeds = list(range(lo, hi + 1))
    out = Path(a.out)
    (out / "runs").mkdir(parents=True, exist_ok=True)
    commit = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True,
                            text=True, check=True).stdout.strip()
    dirty = subprocess.run(["git", "-C", str(REPO), "status", "--porcelain", "pc", "sim", "tools"],
                           capture_output=True, text=True, check=True).stdout.strip()
    if dirty:
        commit += " (작업 중 바뀐 파일 있음)"
    jobs = [(m, f, s, str(out)) for s in seeds for m in MAPS for f in FLAGS]
    t0 = time.time()
    with ProcessPoolExecutor(a.jobs) as ex:
        rs = list(ex.map(one, jobs))
    wall = time.time() - t0
    table = {m: {f: summary([r for r in rs if r["map"] == m and r["flag"] == f]) for f in FLAGS}
             for m in MAPS}
    (out / "summary.json").write_text(json.dumps({"commit": commit, "seeds": seeds, "wall_s": wall,
                                                  "table": table}, ensure_ascii=False, indent=1))
    (out / "summary.md").write_text(markdown(table, commit, seeds, wall))
    print(markdown(table, commit, seeds, wall))


if __name__ == "__main__":
    main()
