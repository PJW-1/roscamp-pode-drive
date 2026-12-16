"""D12 헤드리스 판: 바닥 물체 장면마다 clean_nav2_avoid 끔 · 켬(과 청소 없는 판)을 같은 seed로 돌린다.

    python3 results/2026-12-16/clean_nav2_avoid/run_scenes.py --seeds 101-120 --s0-seeds 101-105 --out final
    python3 results/2026-12-16/clean_nav2_avoid/run_scenes.py --scenes S1 --seeds 1-2 --out smoke

판 하나는 tools/cleaner_defer_sweep.py의 run_one 그대로다. 이 파일은 물체와 비용 지도 넣기, 건너뛴 줄 세기만 더한다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "pc/fleet_core"), str(REPO / "sim/fake_robots")]
import cleaner_defer_sweep as sweep  # noqa: E402

RES, RADIUS, SEEN_M = 0.025, 0.04, 1.0
SCENES = {"S0": None, "S1": (1.10, 0.605), "S2": (0.90, 0.20), "S3": (1.285, 0.155)}
OFF = {"clean_avoid": True, "clean_route_legs": True, "clean_skip_parked": True}
CELLS = {"none": (sweep.NO_CLEANER, OFF), "off": (sweep.FLEET, OFF),
         "on": (sweep.FLEET, {**OFF, "clean_nav2_avoid": True})}
GAP = re.compile(r"line (\d+) \(([-\d.]+), ([-\d.]+)\)-\(([-\d.]+), ([-\d.]+)\)")


def costmap(bounds, at):
    x0, y0, x1, y1 = bounds
    ox, oy = x0 - 0.05, y0 - 0.05
    width, height = math.ceil((x1 - x0 + 0.1) / RES), math.ceil((y1 - y0 + 0.1) / RES)
    cells = [j * width + i for j in range(height) for i in range(width)
             if at and math.hypot(ox + (i + 0.5) * RES - at[0], oy + (j + 0.5) * RES - at[1]) <= RADIUS]
    runs = []
    for c in cells:
        if runs and sum(runs[-1]) == c:
            runs[-1][1] += 1
        else:
            runs.append([c, 1])
    return RES, ox, oy, width, height, [tuple(r) for r in runs]


def world_class(at, box):
    from fake_robots.world import Obstacle
    from fake_robots.world.world import ZoneWorld
    from fleet_core.fleet_map import load_fleet_map
    bounds = load_fleet_map("v7").bounds()
    maps = {False: costmap(bounds, None), True: costmap(bounds, at)}

    class SceneWorld(ZoneWorld):
        def __init__(self, **kw):
            super().__init__(injections=[Obstacle(*at, RADIUS)] if at else [], **kw)
            self.feed_at, self.seen = 0.0, False
            box.append(self)

        def step(self):
            r = self.robots.get(sweep.CLEANER)
            if r is not None and self.t >= self.feed_at:
                self.seen |= at is not None and math.dist((r.x, r.y), at) <= SEEN_M
                self.manager.on_costmap(sweep.CLEANER, *maps[self.seen])
                self.feed_at = self.t + 1.0
            return super().step()

    return SceneWorld


def skipped(w, plan_lines):
    """첫 바퀴가 끝날 때 남은 원래 줄과 건너뛴 길이(m)."""
    lines, metres = set(), 0.0
    lap, _ = sweep.first_lap([(t, e) for t, e in w.events if e.robot == sweep.CLEANER])
    for _, e in lap:
        hit = GAP.match(e.detail)
        if e.code == "CLEAN_SKIPPED" and hit:
            lines.add(int(hit[1]))
            p = [float(v) for v in hit.groups()[1:]]
            metres += math.dist(p[:2], p[2:])
        elif e.code == "CLEAN_LINE_SKIPPED" and e.detail.startswith("line "):
            k = int(e.detail.split()[1])
            if k < len(plan_lines):  # 다시 시도 줄은 CLEAN_SKIPPED가 원래 번호로 남긴다
                lines.add(k)
                metres += math.dist(*plan_lines[k])
    return sorted(lines), round(metres, 3)


def run(task):
    scene, cell, seed = task
    import fake_robots.world.world as ww
    plain, box = ww.ZoneWorld, []
    ww.ZoneWorld = world_class(SCENES[scene], box)
    try:
        kind, over = CELLS[cell]
        out = sweep.run_one(cell, "v7", kind, dict(over), seed, None, False, True)
    finally:
        ww.ZoneWorld = plain
    w = box[0]
    mine = [(round(t, 2), e.code, e.detail) for t, e in w.events if e.robot == sweep.CLEANER]
    out.update(scene=scene, cell=cell, digest=hashlib.sha1(repr(
        [(round(t, 2), e.robot, e.code, e.detail) for t, e in w.events]).encode()).hexdigest()[:12])
    if cell != "none":
        out["skipped_lines"], out["skipped_m"] = skipped(w, w.traffic._clean_plan.lines)
        codes = Counter(c for _, c, _ in mine)
        out["codes"] = {c: codes[c] for c in ("CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP",
                                              "CLEAN_SKIPPED", "CLEAN_LINE_SKIPPED", "CLEAN_DETOUR_FAILED",
                                              "CLEAN_STUCK", "CLEAN_LINE_WAIT", "CLEAN_HOME")}
        out["why_gap"] = Counter(re.sub(r"[-(]?\d[\d.,)]*", "#", d.split(" m: ")[1].split(", retries")[0])
                                 for _, c, d in mine if c == "CLEAN_AVOID_GAP")
        out["events"] = mine
    return out


def mean(v):
    v = [x for x in v if x is not None]
    return sum(v) / len(v) if v else math.nan


def report(runs):
    rows = ["| 장면 | 칸 | 판 | 건너뛴 줄 평균(판별) | 건너뛴 길이 m | 덮은 비율 | 첫 바퀴 s | 지연 평균 s | 못 끝낸 주문/바퀴/멈춤 "
            "| 위반 | 최소 거리 m | STUCK | Nav2 다리/실패 |", "|" + "---|" * 13]
    by = {(r["scene"], r["cell"], r["seed"]): r for r in runs}
    for scene in dict.fromkeys(r["scene"] for r in runs):
        for cell in ("none", "off", "on"):
            rs = [r for r in runs if (r["scene"], r["cell"]) == (scene, cell)]
            if not rs:
                continue
            base = [by.get((scene, "none", r["seed"])) for r in rs]
            delay = mean([r["orders_end"] - b["orders_end"] for r, b in zip(rs, base, strict=True)
                          if b and r["orders_end"] is not None and b["orders_end"] is not None])
            bad = (f"{sum(r['orders_end'] is None for r in rs)}/"
                   f"{sum(cell != 'none' and r['lap_s'] is None for r in rs)}/"
                   f"{sum(r['stalled_at'] is not None for r in rs)}")
            viol = sum(len(r["violations"]) for r in rs)
            if cell == "none":
                rows.append(f"| {scene} | 청소 없음 | {len(rs)} | - | - | - | - | - | {bad} | {viol} | - | - | - |")
                continue
            n = [len(r["skipped_lines"]) for r in rs]
            rows.append(
                f"| {scene} | {'켬' if cell == 'on' else '끔'} | {len(rs)} | {mean(n):.2f} ({min(n)}~{max(n)}) "
                f"| {mean([r['skipped_m'] for r in rs]):.2f} | {mean([r['covered_received'] for r in rs]):.3f} "
                f"| {mean([r['lap_s'] for r in rs]):.1f} | {delay:.2f} | {bad} | {viol} "
                f"| {min(r['min_gap'] for r in rs):.4f} | {sum(r['codes']['CLEAN_STUCK'] for r in rs)} "
                f"| {sum(r['codes']['CLEAN_AVOID_AROUND'] for r in rs)}/"
                f"{sum(r['codes']['CLEAN_DETOUR_FAILED'] for r in rs)} |")
    rows.append("")
    every = []
    for scene in dict.fromkeys(r["scene"] for r in runs):
        on = [r for r in runs if (r["scene"], r["cell"]) == (scene, "on")]
        pairs = [(r, by[scene, "off", r["seed"]]) for r in on if (scene, "off", r["seed"]) in by]
        d = [a["orders_end"] - b["orders_end"] for a, b in pairs
             if a["orders_end"] is not None and b["orders_end"] is not None]
        if not d:
            continue
        if scene != "S0":
            every += d
        rows.append(f"- {scene} 켬 − 끔 주문 끝: {len(d)}/{len(pairs)}쌍 평균 {mean(d):+.2f} s ({min(d):+.1f} ~ {max(d):+.1f}, "
                    f"늦어진 판 {sum(x > 0.05 for x in d)} / 빨라진 판 {sum(x < -0.05 for x in d)}), "
                    f"사건 기록이 같은 판 {sum(a['digest'] == b['digest'] for a, b in pairs)}/{len(pairs)}")
    if every:
        rows.append(f"- 물체 장면 {len(every)}쌍 전체: 평균 {mean(every):+.2f} s")
    return "\n".join(rows)


def span(text):
    a, _, b = text.partition("-")
    return list(range(int(a), int(b or a) + 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", nargs="+", default=list(SCENES), choices=list(SCENES))
    ap.add_argument("--seeds", type=span, default=span("101-120"))
    ap.add_argument("--s0-seeds", type=span, default=None)
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=list(CELLS))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--out", default="final")
    args = ap.parse_args()
    tasks = [(s, c, seed) for s in args.scenes for c in args.cells
             for seed in ((args.s0_seeds or args.seeds) if s == "S0" else args.seeds)]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        runs = list(pool.map(run, tasks))
    here = Path(__file__).parent
    (here / f"{args.out}.json").write_text(json.dumps(runs, ensure_ascii=False), encoding="utf-8")
    text = report(runs)
    (here / f"{args.out}.md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
