#!/usr/bin/env python3
"""고장마다 결과 · 그 고장을 푸는 동안 낸 후진 수 · 그 로봇의 다음 고장 전 격리를 적고, 칸마다 걸린 시간과 닿은 횟수를 더한다(README.md 4절).
per_fault.py <지난 판들의 뿌리> <후진 판들의 뿌리> <후진 판 이름,...>   판정에는 쓰지 않는다."""
import statistics as st
import sys
from pathlib import Path

import side_by_side as sb  # 판 도구의 자리를 sys.path에 넣으므로 먼저 읽는다

import compare as cp  # isort: skip
import fault_judge as fj  # isort: skip
import faultlib as fl  # isort: skip
import pick_judge as pj  # isort: skip


def touches(folder):
    """닿은 횟수. 로봇끼리 닿은 것은 두 로봇에서 다 보이므로 한 번만 센다(지난 문서의 15 · 24와 같은 셈)."""
    tracks, objects, layout = fj.tracks_of(folder), fj.objects_of(folder), fl.layout_boxes(folder / "obstacles.yaml")
    return sum(len(got) for r, tr in tracks.items()
               for other, got in fj.touch_spans(tracks, objects, layout, r, tr[0][0], tr[-1][0]).items() if other not in tracks or r < other)


def main():
    old, new = Path(sys.argv[1]).expanduser(), Path(sys.argv[2]).expanduser()
    for arm, root, names in (("rule", old, sb.RULE), ("agent", old, sb.AGENT), ("back-up", new, sys.argv[3].split(","))):
        took, with_backup, after, hits = {}, 0, 0, 0
        for r in (cp.load(root / n) for n in names):
            events, faults = pj.events_of(root / r["name"]), r["faults"]
            hits += touches(root / r["name"])
            for i, f in enumerate(faults):
                mine = [(float(e["t"]), e["code"], e["detail"][:12]) for e in events if e["source"] == f["robot"]]
                end = next((g["injected"] for g in faults[i + 1:] if g["robot"] == f["robot"]), float("inf"))
                backs = sum(c == "PLAN_BACKUP" and f["injected"] - 1 <= t <= (f.get("cleared") or end) for t, c, _ in mine)
                isolated = [(t, d.split(";")[0]) for t, c, d in mine if c == "ROBOT_ISOLATED" and f["injected"] <= t < end]
                solved = f["outcome"] == "solved"
                if solved:
                    took.setdefault(f["id"][:2], []).append(f["took_s"])
                    with_backup += backs > 0
                    after += bool(isolated)
                print(arm, r["name"], f["id"], f["robot"], f["outcome"], f.get("took_s"), f"back-ups {backs}", f"isolated {isolated}")
        every = [t for ts in took.values() for t in ts]
        print("TOTAL", arm, {k: f"{len(ts)} solved, median {st.median(ts):.1f} s, {min(ts):.1f} ~ {max(ts):.1f} s" for k, ts in sorted(took.items())},
              f"all median {st.median(every):.1f} s, solved with a back-up {with_backup}, solved but isolated before its next fault {after}, touches {hits}")


if __name__ == "__main__":
    main()
