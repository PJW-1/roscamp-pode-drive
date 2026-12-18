#!/usr/bin/env python3
"""peer_log.py <판 폴더>: 로봇 로그의 닿기 전 양보(PEER_STOP · PEER_GO)와 관제 기록의 LOCAL_YIELD를 센다(기록만, 판정 안 함).
launch.log 줄 예: [pode_fsm-12] [INFO] [1734...] [pode3.pode_fsm]: PEER_STOP peer=pode2 gap=0.52"""
import csv
import re
import sys
from collections import Counter
from pathlib import Path

LINE = re.compile(r"\[(pode\d)[./]?[^\]]*\]: (PEER_STOP|PEER_GO) (.*)")


def main(folder: Path) -> None:
    stops, goes, why = Counter(), Counter(), Counter()
    rows = []
    log = folder / "launch.log"
    if log.exists():
        for line in log.read_text(errors="replace").splitlines():
            m = LINE.search(line)
            if not m:
                continue
            robot, kind, rest = m.groups()
            rows.append(f"{robot} {kind} {rest}")
            if kind == "PEER_STOP":
                stops[robot] += 1
            else:
                goes[robot] += 1
                w = re.search(r"why=(\w+)", rest)
                why[w.group(1) if w else "?"] += 1
    yields = Counter()
    ev = folder / "events.csv"
    if ev.exists():
        with ev.open(newline="") as f:
            for r in csv.DictReader(f):
                if r.get("code") == "LOCAL_YIELD" and r.get("detail") == "wait":
                    yields[r.get("source") or r.get("robot") or "?"] += 1
    print(f"PEER_STOP {sum(stops.values())} {dict(stops)}")
    print(f"PEER_GO {sum(goes.values())} {dict(goes)} why {dict(why)}")
    print(f"LOCAL_YIELD wait {sum(yields.values())} {dict(yields)}")
    print("\n".join(rows))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
