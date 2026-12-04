"""모형 결과 json들을 잡음 방식별로 합친다.
  python3 model_summary.py <json> ...
- 옆 꼴(side_*)은 따로 센다. 앞 꼴 = 그 밖 전부.
"""
from __future__ import annotations

import json
import sys


def main():
    for f in sys.argv[1:]:
        d = json.load(open(f))
        for grp, pred in (("앞", lambda k: not k.startswith("side")), ("옆", lambda k: k.startswith("side"))):
            for mode in ("fixed", "regen"):
                ks = [k for k in d if k.endswith(mode) and pred(k)]
                if not ks:
                    continue
                n = sum(d[k]["n"] for k in ks)
                arr = sum(d[k]["arrived"] for k in ks)
                st = sum(d[k]["stall10"] for k in ks)
                mx = max((d[k]["arrive_s_max"] or 0) for k in ks)
                where = [(k, d[k]["stall10"]) for k in ks if d[k]["stall10"]]
                ends = [r["end_goal_m"] for k in ks for r in d[k]["not_arrived"] if r["stall"]]
                print(f"{f}\t{grp}\t{mode}\t판 {n}\t도착 {arr}\t10 s 멈춤 {st}\t도착 최대 {mx} s"
                      f"\t멈춘 끝 거리 {min(ends) if ends else '-'}~{max(ends) if ends else '-'}\t{where}")


if __name__ == "__main__":
    main()
