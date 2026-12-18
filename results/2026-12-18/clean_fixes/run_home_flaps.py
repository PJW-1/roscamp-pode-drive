"""판정 뒤에 더한 기록(README 4절): 헤드리스 판(run_fixes.run, 판정과 같은 seed · 도킹 · 자세 0.2 s)에서 되풀이를
집 가는 경로 다리 보내기(ORDER_SENT)까지 넣어 센다. replay_check.flaps()는 CLEAN_SENT만 보내기로 센다.

    python results/2026-12-18/clean_fixes/run_home_flaps.py --out after
"""
from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import run_fixes as rf  # noqa: E402
from replay_home import ON, all_flaps  # noqa: E402

CELLS = {"끔": {}, "집 만남 켬": rf.CELLS["집 만남 켬"], "되풀이 켬": rf.CELLS["되풀이 켬"], "켤 설정": dict(ON)}
SEEDS = range(351, 371)


def counted(mine) -> list:
    return all_flaps([(t, c, d) for t, _, c, d in mine])


def work(task):
    import replay_check

    cell, seed, dock_s = task
    plain = replay_check.flaps
    got = {}

    def both(mine):
        got["all"] = len(counted(mine))
        return plain(mine)
    replay_check.flaps = both
    try:
        r = rf.run(cell, seed, dock_s, overrides=CELLS[cell])
    finally:
        replay_check.flaps = plain
    return {"cell": cell, "seed": seed, "dock_s": dock_s, "flaps": r["flaps"], "flaps_all": got["all"],
            "home_stops": r["home_stops"], "home_stop_s": r["home_stop_s"], "home_goes_on": r["home_goes_on"],
            "contact": rf.SAFETY["접촉"](r), "isolated": len(r["isolated"]), "violations": len(r["violations"])}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="dev")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    todo = [(c, s, d) for c in CELLS for s in SEEDS for d in rf.DOCKS]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(work, todo))
    (HERE / f"home_flaps_{args.out}.jsonl").write_text(
        "".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    out = ["| 칸 | 판 | 되풀이(CLEAN_SENT만) | 되풀이(경로 다리 보내기 포함) | 집 가다 섬 | 집 가다 선 시간(s) | 오래 서서 다시 감 | 접촉 | 격리 | 위반 |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for c in CELLS:
        q = [r for r in rows if r["cell"] == c]
        out.append(f"| {c} | {len(q)} | " + " | ".join(str(round(sum(r[k] for r in q), 1)) for k in (
            "flaps", "flaps_all", "home_stops", "home_stop_s", "home_goes_on", "contact", "isolated", "violations")) + " |")
    text = "\n".join(out)
    (HERE / f"home_flaps_{args.out}.md").write_text(text + "\n", encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
