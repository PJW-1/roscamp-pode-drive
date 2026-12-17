"""물체 인식 고침 헤드리스 판: 고치기 전(81ac10dd5)과 뒤를 같은 장면 · seed로 돌린다.

    python3 results/2026-12-16/clean_avoid_fix/run_see.py --before ../clean-avoid-before-1216 --out see1

S0 ~ S3과 세는 법은 ../clean_avoid_remember/run_remember.py 그대로다. S4 · S5는 물체가 줄 바로 옆에 있어
치명 칸이 청소 격자 빈칸에 하나도 걸리지 않는 자리이고(12-16 실물 fix1에서 닿은 배치), 고정 경로의 자체 충돌 검사를 끈다.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE, BEFORE = Path(__file__).resolve().parent, "81ac10dd"
CODE = Path(os.environ.get("RUN_SEE_CODE", HERE.parents[2])).resolve()
sys.path.insert(0, str(CODE / "results/2026-12-16/clean_avoid_remember"))
import run_remember as rr  # noqa: E402

BESIDE = {"S4": (0.89, 0.485), "S5": (1.35, 0.695)}  # 줄 8 남쪽 옆, 줄 6 북쪽 옆
rr.rs.SCENES.update(BESIDE)
SCENES, CLEANER = ("S0", "S1", "S2", "S3", "S4", "S5"), rr.rs.sweep.CLEANER


def run(task):
    """rr.run. S4 · S5에서는 청소 로봇이 고정 경로를 달릴 때 물체를 스스로 보지 못하게 한다(실물 설정: 고정 경로 충돌 검사 끔)."""
    from fake_robots.world.runs import FollowRun
    real = rr.rs.world_class

    def blind(at, box):
        class Blind(real(at, box)):
            def bodies(self, robot):
                discs, bones = super().bodies(robot)
                if robot.name == CLEANER and isinstance(robot.run, FollowRun):
                    discs = [d for d in discs if tuple(d[:2]) != tuple(at)]
                return discs, bones
        return Blind

    if task[0] not in BESIDE:
        return rr.run(task)
    rr.rs.world_class = blind
    try:
        return rr.run(task)
    finally:
        rr.rs.world_class = real


def play(tasks, jobs):
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        return list(pool.map(run, tasks))


def report(before, after):
    old, new = ({(r["scene"], r["cell"], r["seed"]): r for r in runs} for runs in (before, after))
    rows = ["### 고친 뒤, D49 표", "", rr.report([r for r in after if r["scene"] not in BESIDE]), "",
            "### 고치기 전 → 뒤 (켬)", "",
            "| 장면 | 청소 로봇이 물체에 닿은 판 | 청소 로봇 - 물체 틈 최소 m | 위반 | 앞 막힘 멈춤(모든 바퀴) | 세 바퀴 끝냄 "
            "| 덮은 비율 1 · 2 · 3바퀴 | 바퀴 시간 s 1 · 2 · 3 |", "|" + "---|" * 8]
    for scene in SCENES:
        q = [(old[key], r) for key, r in new.items() if key[0] == scene and key[1] == "on"]
        if not q:
            continue

        def pair(fn):
            return " → ".join(str(fn([x[i] for x in q])) for i in (0, 1))

        def lap(r, n):
            return r["laps"].get(str(n), r["laps"].get(n))
        gap = "-" if scene == "S0" else pair(lambda rs: f"{min(r['object_gap'][CLEANER] for r in rs):.4f}")
        rows.append(f"| {scene} | " + " | ".join([
            pair(lambda rs: sum(CLEANER in rr.touched(r) for r in rs)) + f" / {len(q)}", gap,
            pair(lambda rs: sum(len(r["violations"]) for r in rs)),
            pair(lambda rs: sum(sum(r["stops"].values()) for r in rs)),
            pair(lambda rs: sum(len(r["laps"]) == 3 for r in rs)) + f" / {len(q)}",
            " · ".join(pair(lambda rs, n=n: f"{rr.rs.mean([r['covered'][n] for r in rs]):.3f}") for n in range(3)),
            " · ".join(pair(lambda rs, n=n: f"{rr.rs.mean([lap(r, n) for r in rs]):.0f}") for n in (1, 2, 3))]) + " |")
    bad = [f"{s} {c} {k}: {v}" for (s, c, k), r in new.items() for v in r["violations"]]
    rows += ["", f"고친 뒤 모든 장면 · 끔과 켬의 위반: {len(bad)}", *bad]
    same = [key for key, r in new.items() if key[0] == "S0" and r["digest"] == old[key]["digest"]]
    rows += ["", f"S0 사건 기록이 고치기 전과 같은 판: {len(same)} / {sum(k[0] == 'S0' for k in new)}"]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--before", required=True)
    ap.add_argument("--scenes", nargs="+", default=list(SCENES), choices=SCENES)
    ap.add_argument("--seeds", type=rr.rs.span, default=rr.rs.span("171-175"))
    ap.add_argument("--s0-seeds", type=rr.rs.span, default=rr.rs.span("171-172"))
    ap.add_argument("--jobs", type=int, default=9)
    ap.add_argument("--out", default="see1")
    ap.add_argument("--child", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()
    tasks = [(s, c, k) for s in args.scenes for c in ("off", "on") for k in (args.s0_seeds if s == "S0" else args.seeds)]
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
                           stdout=subprocess.PIPE, env={**os.environ, "RUN_SEE_CODE": str(tree)})
    before = json.loads(child.stdout.splitlines()[-1])
    text, out = report(before, after), HERE / args.out
    out.with_suffix(".json").write_text(json.dumps({"before": before, "after": after}, ensure_ascii=False), encoding="utf-8")
    out.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
