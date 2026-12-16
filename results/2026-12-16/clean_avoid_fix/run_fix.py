"""D49 줄 끝 · 시작점 띄우기 헤드리스 판: 고치기 전(91be2ab8)과 뒤를 같은 장면 · seed로 돌린다.

    python3 results/2026-12-16/clean_avoid_fix/run_fix.py --before ../clean-nav2-avoid-1216 --out round1

장면 · 배치 · 세는 법은 ../clean_avoid_remember/run_remember.py 그대로다. 이 파일은 바퀴별 청소 로봇 - 물체 최소 거리와
두 코드의 비교, 한쪽 면 지도(기록만)를 더한다. --before는 91be2ab8을 꺼내 둔 작업 폴더다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE, BEFORE = Path(__file__).resolve().parent, "91be2ab8"
# 고치기 전 코드를 돌리는 자식은 CODE로 그 작업 폴더의 도구 · 관제 · 가짜 로봇을 읽는다
CODE = Path(os.environ.get("RUN_FIX_CODE", HERE.parents[2])).resolve()
sys.path.insert(0, str(CODE / "results/2026-12-16/clean_avoid_remember"))
import run_remember as rr  # noqa: E402

SCENES = ("S0", "S1", "S2", "S3")


def facing(grid, at, robot):
    """비용 지도에서 물체의 로봇 쪽 절반 칸만 남긴다(12-16 실물 na6: 돌아온 로봇의 지도에는 한쪽 면만 있었다)."""
    res, ox, oy, width, height, runs = grid
    keep = []
    for start, count in runs:
        for c in range(start, start + count):
            x, y = ox + (c % width + 0.5) * res, oy + (c // width + 0.5) * res
            if (x - at[0]) * (robot.x - at[0]) + (y - at[1]) * (robot.y - at[1]) > 0.0:
                keep.append((c, 1))
    return res, ox, oy, width, height, keep


def run(task):
    """rr.run에 바퀴별 청소 로봇 중심 - 물체 중심 최소 거리를 더한다. 칸 half는 켬 + 바퀴 끝 다시 시도부터 한쪽 면 지도."""
    real, gaps, half = rr.rs.world_class, {}, task[1] == "half"
    task = (task[0], "on", task[2]) if half else task

    def watched(at, box):
        class Watched(real(at, box)):
            def __init__(self, **kw):
                super().__init__(**kw)
                whole = self.manager.on_costmap

                def feed(name, *grid):
                    job = self.traffic._cleaners[name]
                    late = job.lap >= 2 or job.avoid_retried
                    whole(name, *(facing(grid, at, self.robots[name]) if late else grid))
                if half:
                    self.manager.on_costmap = feed

            def step(self):
                out = super().step()
                r, job = self.robots.get(rr.rs.sweep.CLEANER), self.traffic._cleaners[rr.rs.sweep.CLEANER]
                if at is not None and r is not None and not r.removed:
                    gaps[job.lap] = min(gaps.get(job.lap, math.inf), math.dist((r.x, r.y), at))
                return out
        return Watched

    rr.rs.world_class = watched
    try:
        out = rr.run(task)
    finally:
        rr.rs.world_class = real
    out["cleaner_object_m"] = gaps
    out["cell"] = "half" if half else out["cell"]
    return out


def play(tasks, jobs):
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        return list(pool.map(run, tasks))


def late(r):
    """2 · 3바퀴째 청소 로봇 중심과 물체 중심 사이 최소 거리(m)."""
    return min((d for lap, d in r["cleaner_object_m"].items() if int(lap) >= 2), default=math.inf)


def gap_rows(title, old, new):
    rows = ["", f"### {title}: 2 · 3바퀴째 청소 로봇 중심 - 물체 중심 최소 거리 m (고치기 전 → 뒤)", "",
            "| 장면 | 줄어든 판 | 접촉 판(세 대, 모든 바퀴) | 기억한 구간 앞 멈춤 · 다시 보냄 | 장면 최소 | seed마다 |", "|" + "---|" * 6]
    for scene in SCENES[1:]:
        keys = [k for s, k in new if s == scene]
        if not keys:
            continue
        pairs = [(k, late(old[scene, k]), late(new[scene, k])) for k in keys]
        both = [[runs[scene, k] for k in keys] for runs in (old, new)]
        rows.append(f"| {scene} | {sum(b < a for _, a, b in pairs)} / {len(pairs)} | "
                    + " → ".join(str(sum(bool(rr.touched(r)) for r in q)) for q in both) + " | "
                    + " → ".join(f"{sum(len(r['bad_stops']) for r in q)} · {sum(len(r['bad_retries']) for r in q)}"
                                 for q in both) + " | "
                    + f"{min(a for _, a, _ in pairs):.4f} → {min(b for *_, b in pairs):.4f} | "
                    + ", ".join(f"{k}: {a:.4f} → {b:.4f}" for k, a, b in pairs) + " |")
    return rows


def report(before, after):
    def of(runs, cell):
        return {(r["scene"], r["seed"]): r for r in runs if r["cell"] == cell}

    old, new = of(before, "on"), of(after, "on")
    rows = ["### D49 기준 2 ~ 4 (고친 뒤)", "", rr.report([r for r in after if r["cell"] != "half"]),
            *gap_rows("판정", old, new), *gap_rows("기록만, 한쪽 면 지도", of(before, "half"), of(after, "half"))]
    rows += ["", "### 기록만: 고치기 전 → 뒤 평균(켬)", "", "| 장면 | 덮은 비율 1 · 2 · 3바퀴 | 바퀴 시간 s 1 · 2 · 3 | 세 바퀴 끝냄 |",
             "|---|---|---|---|"]
    for scene in SCENES:
        q = [(old[s, k], r) for (s, k), r in new.items() if s == scene]
        if not q:
            continue
        mean = rr.rs.mean
        cover = " · ".join(" → ".join(f"{mean([x[i]['covered'][n] for x in q]):.3f}" for i in (0, 1)) for n in range(3))
        laps = " · ".join(" → ".join(f"{mean([x[i]['laps'].get(str(n), x[i]['laps'].get(n)) for x in q]):.0f}"
                                     for i in (0, 1)) for n in (1, 2, 3))
        done = " → ".join(str(sum(len(x[i]["laps"]) == 3 for x in q)) for i in (0, 1))
        rows.append(f"| {scene} | {cover} | {laps} | {done} / {len(q)} |")
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--before", required=True)
    ap.add_argument("--scenes", nargs="+", default=list(SCENES), choices=list(SCENES))
    ap.add_argument("--seeds", type=rr.rs.span, default=rr.rs.span("166-170"))
    ap.add_argument("--s0-seeds", type=rr.rs.span, default=rr.rs.span("166-167"))
    ap.add_argument("--jobs", type=int, default=9)
    ap.add_argument("--out", default="round1")
    ap.add_argument("--child", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()
    cells = ["on", "half"] if args.child else ["off", "on", "half"]
    tasks = [(s, c, k) for s in args.scenes for c in cells for k in (args.s0_seeds if s == "S0" else args.seeds)
             if (s, c) != ("S0", "half")]
    if args.child:
        print(json.dumps(play(tasks, args.jobs), ensure_ascii=False))
        return
    tree = Path(args.before).resolve()
    head = subprocess.run(["git", "-C", str(tree), "describe", "--always", "--dirty", "--abbrev=8", "--exclude=*"],
                          capture_output=True, text=True, check=True).stdout.strip()
    if head != BEFORE:
        sys.exit(f"--before must be a clean checkout of {BEFORE}, got {head}")
    after = play(tasks, args.jobs)
    child = subprocess.run([sys.executable, __file__, "--child", *sys.argv[1:]], check=True, text=True,
                           stdout=subprocess.PIPE, env={**os.environ, "RUN_FIX_CODE": str(tree)})
    before = json.loads(child.stdout.splitlines()[-1])
    text = report(before, after)
    out = HERE / args.out
    out.with_suffix(".json").write_text(json.dumps({"before": before, "after": after}, ensure_ascii=False),
                                        encoding="utf-8")
    out.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
