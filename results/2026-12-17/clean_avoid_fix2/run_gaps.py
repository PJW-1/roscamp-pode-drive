"""앞 막힘 검사 빈틈 메우기 헤드리스 판: 고치기 전(38ad281e2), 지금 코드의 스위치 끔 · 켬을 같은 장면 · seed로 돌린다.

    python3 results/2026-12-17/clean_avoid_fix2/run_gaps.py --before ../clean-avoid-fix2-before --out round1

S0 ~ S5와 판 하나(세 바퀴)는 ../../2026-12-16/clean_avoid_fix/run_see.py 그대로다. 새 장면은 실물처럼 1 cm 비용 지도에
진열대 · 벽을 3 cm 밖에 함께 찍고, 청소 로봇이 고정 경로에서 물체를 스스로 보지 못하게 한다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE, BEFORE = Path(__file__).resolve().parent, "38ad281e"
CODE = Path(os.environ.get("RUN_GAPS_CODE", HERE.parents[2])).resolve()
os.environ["RUN_SEE_CODE"] = str(CODE)
sys.path.insert(0, str(CODE / "results/2026-12-16/clean_avoid_fix"))
import run_see  # noqa: E402

rr, rs, CLEANER = run_see.rr, run_see.rr.rs, run_see.CLEANER
SWITCHES = ("clean_avoid_near_shelf", "clean_avoid_edge", "clean_avoid_hold", "clean_avoid_sweep")
OLD, RES, OFF_M = run_see.SCENES, 0.01, 0.03
SHELF_Y = 0.754  # 북쪽 진열대의 남쪽 면
NEW = {  # 이름: (물체 중심, 반지름 m, 비용 지도가 옮겨 찍히나, 파라미터)
    "P3": ((1.40, SHELF_Y - 0.03 + 0.02), 0.02, False, {}),  # 진열대에서 3 · 4 · 5 cm 튀어나온 물체(줄 6 옆)
    "P4": ((1.40, SHELF_Y - 0.04 + 0.02), 0.02, False, {}),
    "P5": ((1.40, SHELF_Y - 0.05 + 0.02), 0.02, False, {}),
    "E1": ((1.28, 0.01), 0.04, False, {"clean_edge_every": 1}),  # 남쪽 벽에서 5 cm 튀어나온 물체: 가장자리 다리에만 걸린다
    "B1": ((1.35, 0.695), 0.04, True, {}),  # S5 자리. 급행로 운반 로봇의 30 cm 경계를 칸이 넘나든다
    "Y1": ((0.28, 0.44), 0.04, False, {}),  # 서쪽 홀에서 남쪽으로 비키는 다리 옆
}
SCENES, LIMIT_S = (*OLD, *NEW), rr.LIMIT_S
SHIFTS = ((0.0, 0.0), (0.0, 0.02), (0.0, 0.0), (0.0, -0.02), (0.02, 0.0))  # B1: 지도마다 물체가 이만큼 옮겨 찍힌다


def costmap(at, r, site):
    """1 cm 치명 칸: 물체, OFF_M 밖에 찍힌 진열대와 바깥 벽."""
    x0, y0, x1, y1 = site.bounds()
    ox, oy = x0 - 0.15, y0 - 0.15
    width, height = round((x1 - x0 + 0.3) / RES), round((y1 - y0 + 0.3) / RES)
    runs = []
    for j in range(height):
        for i in range(width):
            x, y = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            if not (math.dist((x, y), at) <= r or min(x - x0, x1 - x, y - y0, y1 - y) <= OFF_M
                    or any(a - OFF_M <= x <= c + OFF_M and b - OFF_M <= y <= d + OFF_M for a, b, c, d in site.shelves)):
                continue
            n = j * width + i
            if runs and sum(runs[-1]) == n:
                runs[-1][1] += 1
            else:
                runs.append([n, 1])
    return RES, ox, oy, width, height, [tuple(q) for q in runs]


def scene_world(r, shifted):
    def make(at, box):
        from fake_robots.world import Obstacle
        from fake_robots.world.runs import FollowRun
        from fake_robots.world.world import ZoneWorld
        from fleet_core.fleet_map import load_fleet_map
        site = load_fleet_map("v7")
        maps = [costmap((at[0] + dx, at[1] + dy), r, site) for dx, dy in (SHIFTS if shifted else SHIFTS[:1])]

        class Scene(ZoneWorld):
            def __init__(self, **kw):
                super().__init__(injections=[Obstacle(*at, r)], **kw)
                self.feeds = 0
                box.append(self)

            def step(self):
                if CLEANER in self.robots and self.t >= self.feeds:
                    self.manager.on_costmap(CLEANER, *maps[self.feeds % len(maps)])
                    self.feeds += 1
                return super().step()

            def bodies(self, robot):
                discs, bones = super().bodies(robot)
                if robot.name == CLEANER and isinstance(robot.run, FollowRun):
                    discs = [d for d in discs if tuple(d[:2]) != tuple(at)]
                return discs, bones
        return Scene
    return make


def run(task):
    scene, cell, seed, on = task
    extra = dict.fromkeys(SWITCHES, True) if on else {}
    cells, world, radius = dict(rr.CELLS), rs.world_class, rs.RADIUS
    if scene in NEW:
        at, r, shifted, over = NEW[scene]
        rs.SCENES[scene], rs.world_class, rs.RADIUS = at, scene_world(r, shifted), r
        extra.update(over)
    rr.CELLS[cell] = {**cells[cell], **extra}
    try:
        out = run_see.run((scene, cell, seed))
    finally:
        rr.CELLS.update(cells)
        rs.world_class, rs.RADIUS = world, radius
    out["switches"] = on
    return out


def play(tasks, jobs):
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        return list(pool.map(run, tasks, chunksize=1))


def hits(r):
    return rr.touched(r)


def codes(r):
    return Counter(v.split()[0] for v in r["violations"])


def lap_mean(rs_):
    v = [s for r in rs_ for s in r["laps"].values()]
    return sum(v) / len(v) if v else math.nan


def order_mean(rs_):
    return sum(LIMIT_S if r["orders_end"] is None else r["orders_end"] for r in rs_) / len(rs_)


def report(before, off, on):
    by = [{(r["scene"], r["cell"], r["seed"]): r for r in part} for part in (before, off, on)]
    rows = ["| 장면 | 기억 | 판 | 물체에 닿은 판(아무 로봇) | 청소 로봇 - 물체 틈 최소 m | 위반 | 끝낸 바퀴 | 끝낸 바퀴의 평균 시간 s "
            "| 주문이 끝난 시각 평균 s | 덮은 비율 평균 | 앞 막힘 멈춤 |", "|" + "---|" * 11]
    fails = {1: [], 2: [], 3: []}
    for scene in SCENES:
        for cell in ("off", "on"):
            keys = [k for k in by[2] if k[:2] == (scene, cell)]
            if not keys:
                continue
            a, b = [by[0][k] for k in keys], [by[2][k] for k in keys]

            def pair(fn, a=a, b=b):
                return f"{fn(a)} → {fn(b)}"
            gap = "-" if scene == "S0" else pair(lambda q: f"{min(r['object_gap'][CLEANER] for r in q):.4f}")
            rows.append(f"| {scene} | {'켬' if cell == 'on' else '끔'} | {len(keys)} | " + " | ".join([
                pair(lambda q: sum(bool(hits(r)) for r in q)), gap, pair(lambda q: sum(len(r["violations"]) for r in q)),
                pair(lambda q: sum(len(r["laps"]) for r in q)), pair(lambda q: f"{lap_mean(q):.1f}"),
                pair(lambda q: f"{order_mean(q):.1f}"), pair(lambda q: f"{rs.mean([v for r in q for v in r['covered']]):.3f}"),
                pair(lambda q: sum(sum(r["stops"].values()) for r in q))]) + " |")
            fails[1] += [f"{scene} {cell} {r['seed']}: {hits(r)} {min(r['object_gap'].values()):.4f} m" for r in b if hits(r)]
            for k, p, q in zip(keys, a, b, strict=True):
                new = set(codes(q)) - set(codes(p))
                if new:
                    fails[2].append(f"{k}: 새 위반 {sorted(new)} {q['violations'][:4]}")
            for name, fn in (("바퀴 시간", lap_mean), ("주문 끝", order_mean)):
                if not fn(b) <= 1.2 * fn(a):
                    fails[3].append(f"{scene} {cell} {name}: {fn(a):.1f} → {fn(b):.1f} s")
    for n, what in ((1, "물체 접촉 0"), (2, "같은 seed의 고치기 전에 없던 종류의 위반 0"), (3, "바퀴 시간 · 주문 끝 20 % 안")):
        rows += ["", f"기준 {n}({what}): {'통과' if not fails[n] else '미달'}", *(f"- {x}" for x in fails[n])]
    same = [k for k in by[1] if by[1][k]["digest"] == by[0][k]["digest"]]
    rows += ["", f"스위치를 모두 끈 지금 코드가 고치기 전과 사건 기록까지 같은 판: {len(same)} / {len(by[1])}"]
    count = [sum((codes(r) for r in part), Counter()) for part in (before, on)]
    rows += ["", f"위반 종류별 수: 고치기 전 {dict(count[0])}, 고친 뒤 {dict(count[1])}"]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--before", required=True)
    ap.add_argument("--scenes", nargs="+", default=list(SCENES), choices=SCENES)
    ap.add_argument("--seeds", type=rs.span, default=rs.span("191-195"))
    ap.add_argument("--s0-seeds", type=rs.span, default=rs.span("191-192"))
    ap.add_argument("--jobs", type=int, default=9)
    ap.add_argument("--out", default="round1")
    ap.add_argument("--child", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()
    tasks = [(s, c, k) for s in args.scenes for c in ("off", "on") for k in (args.s0_seeds if s == "S0" else args.seeds)]
    if args.child:
        print(json.dumps(play([(*q, False) for q in tasks], args.jobs), ensure_ascii=False))
        return
    tree = Path(args.before).resolve()
    head = subprocess.run(["git", "-C", str(tree), "describe", "--always", "--dirty", "--abbrev=8", "--exclude=*"],
                          capture_output=True, text=True, check=True).stdout.strip()
    if head != BEFORE:
        sys.exit(f"--before must be a clean checkout of {BEFORE}, got {head}")
    both = play([(*q, on) for on in (False, True) for q in tasks], args.jobs)
    off, on = both[:len(tasks)], both[len(tasks):]
    child = subprocess.run([sys.executable, __file__, "--child", *sys.argv[1:]], check=True, text=True,
                           stdout=subprocess.PIPE, env={**os.environ, "RUN_GAPS_CODE": str(tree)})
    before = json.loads(child.stdout.splitlines()[-1])
    text, out = report(before, off, on), HERE / args.out
    out.with_suffix(".json").write_text(json.dumps({"before": before, "off": off, "on": on}, ensure_ascii=False), encoding="utf-8")
    out.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
