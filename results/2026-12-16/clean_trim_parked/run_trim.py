"""clean_trim_parked 헤드리스 판: (clean_nav2_avoid 끔 · 켬) × (clean_trim_parked 끔 · 켬).

    python3 results/2026-12-16/clean_trim_parked/run_trim.py --seeds 141-160 --jobs 9 --out round1

장면과 판은 results/2026-12-16/clean_nav2_avoid/run_scenes.py 그대로다. 이 파일은 칸과 주차 때문에 넘긴 길이 세기만 더한다.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "clean_nav2_avoid"))
import run_scenes as rs  # noqa: E402

TRIM = {"clean_trim_parked": True}
rs.CELLS.update(off_trim=(rs.sweep.FLEET, {**rs.CELLS["off"][1], **TRIM}),
                on_trim=(rs.sweep.FLEET, {**rs.CELLS["on"][1], **TRIM}))
CELLS = ("off", "off_trim", "on", "on_trim")
SCENES = ("S1", "S2", "S3")


def first_lap(events):
    for i, (_, code, _) in enumerate(events):
        if code == "CLEAN_LAP_DONE":
            return events[:i]
    return events


def parked_m(events, lines):
    """첫 바퀴에서 주차한 운반 로봇 때문에 넘긴 길이: (통째로 넘긴 줄 m, 남긴 빈틈 m, 통째로 넘긴 줄 수, 빈틈 수)."""
    whole, gaps, n, left = 0.0, 0.0, 0, {}
    for _, code, detail in first_lap(events):
        if not re.search(r"pode\d is parked", detail):
            continue
        hit = rs.GAP.match(detail)
        if code in ("CLEAN_GAP", "CLEAN_SKIPPED") and hit:
            p = [float(v) for v in hit.groups()[1:]]
            size = math.dist(p[:2], p[2:])
            gaps += size
            if code == "CLEAN_GAP":
                left[int(hit[1])] = left.get(int(hit[1]), 0.0) + size
        elif code == "CLEAN_LINE_SKIPPED" and detail.startswith("line "):
            k = int(detail.split()[1])
            if k < len(lines):
                n += 1
                whole += math.dist(*lines[k]) - left.get(k, 0.0)
    return round(whole, 3), round(gaps, 3), n, len(left)


def run(task):
    from fleet_core.fleet_map import load_fleet_map
    from fleet_core.traffic.zone.cleaning import CleanPlan
    out = rs.run(task)
    out["parked"] = parked_m(out["events"], CleanPlan(load_fleet_map("v7")).lines)
    return out


def report(runs):
    by = {(r["scene"], r["cell"], r["seed"]): r for r in runs}
    seeds = sorted({r["seed"] for r in runs})
    scenes = [s for s in SCENES if any(r["scene"] == s for r in runs)]
    rows = ["| 장면 | Nav2 회피 | 새 스위치 | 주차로 넘긴 길이 m (통째 + 빈틈) | 통째로 넘긴 줄 / 끝만 남긴 줄 | 덮은 비율 | 첫 바퀴 s "
            "| 못 끝낸 주문/바퀴/멈춤 | 위반 | 최소 거리 m |", "|" + "---|" * 10]
    for s in (*scenes, "전체"):
        for cell in CELLS:
            q = [r for r in runs if r["cell"] == cell and s in (r["scene"], "전체")]
            w, g = (rs.mean([r["parked"][i] for r in q]) for i in (0, 1))
            rows.append(
                f"| {s} | {'켬' if cell.startswith('on') else '끔'} | {'켬' if cell.endswith('trim') else '끔'} "
                f"| {w + g:.3f} ({w:.3f} + {g:.3f}) | {sum(r['parked'][2] for r in q)} / {sum(r['parked'][3] for r in q)} "
                f"| {rs.mean([r['covered_received'] for r in q]):.3f} | {rs.mean([r['lap_s'] for r in q]):.1f} "
                f"| {sum(r['orders_end'] is None for r in q)}/{sum(r['lap_s'] is None for r in q)}/"
                f"{sum(r['stalled_at'] is not None for r in q)} | {sum(len(r['violations']) for r in q)} "
                f"| {min(r['min_gap'] for r in q):.4f} |")
    rows.append("")
    for nav in ("off", "on"):
        every = []
        for s in scenes:
            d = [by[s, nav + "_trim", k]["orders_end"] - by[s, nav, k]["orders_end"] for k in seeds
                 if None not in (by[s, nav + "_trim", k]["orders_end"], by[s, nav, k]["orders_end"])]
            every += d
            same = sum(by[s, nav + "_trim", k]["digest"] == by[s, nav, k]["digest"] for k in seeds)
            rows.append(f"- Nav2 회피 {'켬' if nav == 'on' else '끔'} {s}: 새 스위치 켬 − 끔 주문 끝 {len(d)}쌍 평균 "
                        f"{rs.mean(d):+.2f} s ({min(d):+.1f} ~ {max(d):+.1f}), 1 s 넘게 늦은 판 {sum(x > 1 for x in d)} · "
                        f"빠른 판 {sum(x < -1 for x in d)}, 사건 기록이 같은 판 {same}/{len(seeds)}")
        rows.append(f"- **Nav2 회피 {'켬' if nav == 'on' else '끔'} 전체 {len(every)}쌍 평균 {rs.mean(every):+.2f} s**")
    return "\n".join(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=rs.span, default=rs.span("141-160"))
    ap.add_argument("--jobs", type=int, default=9)
    ap.add_argument("--out", default="round1")
    args = ap.parse_args()
    tasks = [(s, c, k) for s in SCENES for c in CELLS for k in args.seeds]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        done = list(pool.map(run, tasks))
    (HERE / f"{args.out}.json").write_text(json.dumps(done, ensure_ascii=False), encoding="utf-8")
    text = report(done)
    (HERE / f"{args.out}.md").write_text(text + "\n", encoding="utf-8")
    print(text)
