"""Gazebo 전 · 후 판 판정 숫자(기준 문서 3절). python3 analyze_gz.py <판 폴더 루트>

출고 수, CLEAN_STUCK, O_IN 0.15 m 안에서 10 s 넘게 선 구간(관제가 받은 로봇 상태, 11-30과 같은 정의),
로봇 사이 최소 거리와 접촉(fleet_check.json), 청소 사건 수를 판마다 한 줄로 낸다.
"""
import json
import math
import sys
from pathlib import Path

from fleet_core.fleet_map import load_fleet_map

ROOT = Path(sys.argv[1])
O_IN = load_fleet_map("v7").node_pose("O_IN")[:2]


def record(path):
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def o_in_stops(rec):
    by = {}
    for r in rec:
        if r.get("in") == "on_robot_state":
            a = r["args"]
            by.setdefault(a[0], []).append((r["t"], a[1], a[2], a[4]))
    stops = []
    for robot, seq in by.items():
        start = None
        for (t, x, y, st), nxt in zip(seq, seq[1:] + [None]):
            near = math.hypot(x - O_IN[0], y - O_IN[1]) < 0.15
            still = nxt is not None and math.hypot(nxt[1] - x, nxt[2] - y) < 0.005
            if near and still:
                start = t if start is None else start
            else:
                if start is not None and t - start > 10:
                    stops.append((robot, round(start, 1), round(t - start, 1), st))
                start = None
    return stops


rows = []
for run in sorted(p for p in ROOT.iterdir() if p.is_dir() and (p / "fleet_record.jsonl").exists()):
    rec = record(run / "fleet_record.jsonl")
    ev = [r for r in rec if r.get("out") == "EventOut"]
    ship = [(r["t"], r["order_id"]) for r in rec
            if r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED"]
    codes = {}
    for r in ev:
        codes[r["code"]] = codes.get(r["code"], 0) + 1
    check = run / "fleet_check.json"
    row = {"run": run.name, "meta": (run / "run_meta.txt").read_text(encoding="utf-8").splitlines(),
           "orders_shipped": len(ship), "last_ship_s": round(max(t for t, _ in ship), 1) if ship else None,
           "clean_stuck": [(round(r["t"], 1), r["detail"]) for r in ev if r["code"] == "CLEAN_STUCK"],
           "clean_home": [(round(r["t"], 1), r["detail"][:90]) for r in ev if r["code"] == "CLEAN_HOME"],
           "o_in_stops_over_10s": o_in_stops(rec),
           "clean_codes": {k: v for k, v in sorted(codes.items()) if k.startswith("CLEAN")},
           "warn_error_codes": sorted({r["code"] for r in ev if r["level"] in ("WARN", "ERROR")}),
           "fleet_check": json.loads(check.read_text()) if check.exists() else None}
    rows.append(row)
    print(json.dumps(row, ensure_ascii=False))
(ROOT / "summary.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
