#!/usr/bin/env python3
"""TT-75 v2 헤드리스 판(머리 없는 세계, 청소 혼자). python3 headless_v2.py <저장소> <출력.json>

장면(12-04 headless_on.py와 같은 자리, 반지름 0.04 m 원):
  line = 통로 (1.413, 0.638), wide = 넓은 곳 (0.375, 0.488).
판 묶음:
  H0  상자 없음(덮은 비율 기준), seed 1~10
  H2  상자가 끝까지 있음, seed 1~10
  H3  같은 seed H2 판의 첫 CLEAN_OBSTACLE + 5 s에 치움
구성 둘을 같은 판으로 돌린다:
  v1 = 12-03 동작(clean_static_obstacle 켬, 기다림 10 s)
  v2 = 새 동작(clean_static_obstacle · clean_obstacle_skip_rest 켬, 기다림 5 s)
clean_max_laps 1, 첫 CLEAN_LAP_DONE에서 끝, 상한 900 s. 판정 기준은 정하지 않는다(숫자만 낸다).
"""
import json
import math
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

REPO = Path(sys.argv[1]).resolve()
for sub in ("pc/fleet_core", "sim/fake_robots"):
    sys.path.insert(0, str(REPO / sub))

CLEANER = "pode3"
SPOTS = {"line": (1.413, 0.638), "wide": (0.375, 0.488)}
CONFIGS = {
    "v1": {"clean_static_obstacle": True, "clean_obstacle_wait_s": 10.0},
    "v2": {"clean_static_obstacle": True, "clean_obstacle_skip_rest": True,
           "clean_obstacle_wait_s": 5.0},
}
SEEDS = range(1, 11)
LIMIT = 900.0
AT = re.compile(r"at \(([-\d.]+), ([-\d.]+)\)")
COVER = re.compile(r"covered ([\d.]+) of the clean grid")
LEFT = re.compile(r"obstacles left (\d+) cells uncovered")
CELLS = re.compile(r"(\d+) cells left")


def play(task):
    from fake_robots.world import Obstacle, ZoneWorld
    config, seed, box = task
    inj = [] if box is None else [Obstacle(box[0], box[1], radius=0.04, t1=box[2])]
    w = ZoneWorld(layout="v7", seed=seed, robots={CLEANER: "P-1"}, orders=[], cleaners=(CLEANER,),
                  overrides={**CONFIGS[config], "clean_max_laps": 1}, injections=inj)
    while w.t < LIMIT:
        w.step()
        if any(e.code == "CLEAN_LAP_DONE" and e.robot == CLEANER for _, e in w.events):
            break
    return [(round(t, 2), e.code, e.detail) for t, e in w.events if e.robot == CLEANER]


def box_gap(p, xy):
    return math.hypot(max(abs(p[0] - xy[0]) - 0.04, 0.0), max(abs(p[1] - xy[1]) - 0.04, 0.0))


def summary(ev, xy):
    lap = next(((t, d) for t, c, d in ev if c == "CLEAN_LAP_DONE"), None)
    notes = [d for _, c, d in ev if c == "CLEAN_OBSTACLE"]
    hit = blank = far = 0
    for d in notes:
        m = AT.search(d)
        if xy is None or not m:
            blank += m is None
            far += m is not None
        elif box_gap((float(m.group(1)), float(m.group(2))), xy) <= 0.10:
            hit += 1
        else:
            far += 1
    cover = COVER.search(lap[1]) if lap else None
    left = LEFT.search(lap[1]) if lap else None
    return {
        "lap_s": lap[0] if lap else None,
        "covered": float(cover.group(1)) if cover else None,
        "left_cells": int(left.group(1)) if left else None,
        "skips": sum("skips the rest" in d for d in notes),
        "skip_cells": sum(int(m.group(1)) for d in notes if "skips the rest" in d
                          and (m := CELLS.search(d))),
        "retry_rounds": sum(c == "CLEAN_OBSTACLE_RETRY" for _, c, _ in ev),
        "retry_failed": sum("retry failed" in d for d in notes),
        "near_defers": sum("near obstacle" in d for d in notes),
        "deferred": sum(c == "CLEAN_LINE_DEFERRED" for _, c, _ in ev),
        "skipped": sum(c == "CLEAN_LINE_SKIPPED" for _, c, _ in ev),
        "alerts": len(notes), "box_alerts": hit, "false_no_point": blank, "false_far": far,
        "stuck": sum(c == "CLEAN_STUCK" for _, c, _ in ev),
        "lap_detail": lap[1] if lap else None,
    }


def main():
    out = Path(sys.argv[2])
    rows = []
    with ProcessPoolExecutor(max_workers=4) as pool:
        base = [(c, s, None) for c in CONFIGS for s in SEEDS]
        h2 = [(c, s, (*xy, math.inf)) for c in CONFIGS for xy in SPOTS.values() for s in SEEDS]
        res0 = list(pool.map(play, base))
        res2 = list(pool.map(play, h2))
        h3 = []
        for (c, s, box), ev in zip(h2, res2, strict=True):
            first = next((t for t, code, _ in ev if code == "CLEAN_OBSTACLE"), None)
            h3.append((c, s, (box[0], box[1], first + 5.0)) if first is not None else None)
        res3 = list(pool.map(play, [t for t in h3 if t is not None]))
    for (c, s, _), ev in zip(base, res0, strict=True):
        rows.append({"h": "H0", "config": c, "spot": "-", "seed": s, **summary(ev, None)})
    spot_of = {xy: name for name, xy in SPOTS.items()}
    for (c, s, box), ev in zip(h2, res2, strict=True):
        rows.append({"h": "H2", "config": c, "spot": spot_of[box[:2]], "seed": s,
                     **summary(ev, box[:2])})
    it = iter(res3)
    for task in h3:
        if task is None:
            continue
        c, s, box = task
        rows.append({"h": "H3", "config": c, "spot": spot_of[box[:2]], "seed": s,
                     "removed_at": box[2], **summary(next(it), box[:2])})
    out.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{len(rows)} rows -> {out}, H3 without an alert in H2: {sum(t is None for t in h3)}")


if __name__ == "__main__":
    main()
