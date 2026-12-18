"""판정 뒤에 더한 확인(README 4절): 헛걸음 고침(clean_rejoin_check)은 판정 헤드리스 장면에 물체가 없어 한 번도
돌지 않았다. 12-16 물체 장면(../../2026-12-16/clean_avoid_fix/run_see.py의 S0 ~ S5, 세 바퀴, 1 cm 비용 지도)에서
끔 · 켬을 같은 seed로 닫힌 고리로 돌려 멈춤 · 바퀴 끝냄 · 덮은 비율 · 물체 틈 · 위반을 본다.

    python results/2026-12-18/clean_fixes/run_rejoin.py --out after
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
os.environ["RUN_SEE_CODE"] = str(ROOT)
sys.path[:0] = [str(ROOT / "results/2026-12-16/clean_avoid_fix"), str(ROOT / "pc/fleet_core"),
                str(ROOT / "sim/fake_robots")]

import run_see  # noqa: E402

rr = run_see.rr
BASE = dict(rr.CELLS["on"])  # 물체 기억(clean_avoid_remember) 켬: 실물 설정과 같다
CELLS = {"F 끔": BASE, "F 켬": {**BASE, "clean_rejoin_check": True}}
rr.CELLS.clear()
rr.CELLS.update(CELLS)
CLEANER = run_see.CLEANER


def run(task):
    r = run_see.run(task)
    ev = r["events"]
    home_stuck = [at for at, code, detail in ev if code == "CLEAN_STUCK" and detail.startswith("cannot go home")]
    return {**{k: r[k] for k in ("scene", "cell", "seed", "t_end", "orders_end", "stalled_at", "laps", "covered",
                                 "violations", "object_gap", "codes")},
            "isolated_at": [at for at, code, _ in ev if code == "ROBOT_ISOLATED"],
            "home_stuck_first": home_stuck[0] if home_stuck else None, "home_stuck": len(home_stuck)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="dev")
    ap.add_argument("--seeds", default="351-355")
    ap.add_argument("--jobs", type=int, default=5)
    ap.add_argument("--scenes", nargs="+", default=list(run_see.SCENES))
    ap.add_argument("--report", action="store_true", help="판을 돌리지 않고 rejoin_<out>.jsonl에서 표만 다시 쓴다")
    args = ap.parse_args()
    jsonl = HERE / f"rejoin_{args.out}.jsonl"
    if args.report:
        rows = [json.loads(x) for x in jsonl.read_text(encoding="utf-8").splitlines() if x.strip()]
    else:
        lo, _, hi = args.seeds.partition("-")
        tasks = [(s, c, seed) for s in args.scenes for c in CELLS for seed in range(int(lo), int(hi or lo) + 1)]
        with ProcessPoolExecutor(args.jobs) as pool:
            rows = list(pool.map(run, tasks))
        jsonl.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    out = ["| 장면 | 칸 | 판 | 멈춤(stalled) | 세 바퀴 끝냄 | 덮은 비율 평균(바퀴별) | 물체 틈 최소(m) | 위반 | 우회 · 건너뜀(GAP) · 넘김(SKIPPED) |",
           "|---|---|---|---|---|---|---|---|---|"]
    for scene in args.scenes:
        for c in CELLS:
            q = [r for r in rows if r["scene"] == scene and r["cell"] == c]
            laps = sum(len(r["laps"]) >= rr.LAPS for r in q)
            # covered는 바퀴마다 덮은 비율의 리스트다(run_remember). 못 돈 바퀴는 0
            cover = [round(sum(r["covered"][n] if n < len(r["covered"]) else 0 for r in q) / len(q), 3)
                     for n in range(rr.LAPS)] if q else "-"
            gaps = [r["object_gap"][CLEANER] for r in q if r["object_gap"]]
            out.append(f"| {scene} | {c} | {len(q)} | {sum(r['stalled_at'] is not None for r in q)} | {laps} | {cover} | "
                       f"{min(gaps):.4f} | {sum(len(r['violations']) for r in q)} | "
                       f"{sum(r['codes']['CLEAN_AVOID_AROUND'] for r in q)} · {sum(r['codes']['CLEAN_AVOID_GAP'] for r in q)} · "
                       f"{sum(r['codes']['CLEAN_SKIPPED'] for r in q)} |" if gaps else
                       f"| {scene} | {c} | {len(q)} | {sum(r['stalled_at'] is not None for r in q)} | {laps} | {cover} | - | "
                       f"{sum(len(r['violations']) for r in q)} | {sum(r['codes']['CLEAN_AVOID_AROUND'] for r in q)} · "
                       f"{sum(r['codes']['CLEAN_AVOID_GAP'] for r in q)} · {sum(r['codes']['CLEAN_SKIPPED'] for r in q)} |")
    text = "\n".join(out)
    (HERE / f"rejoin_{args.out}.md").write_text(text + "\n", encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
