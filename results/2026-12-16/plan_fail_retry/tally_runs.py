"""헤드리스 판 폴더(r<회차>/<장면>/result)를 읽어 criteria.md 3절 값을 판마다 한 줄로 낸다.

사용: python3 tally_runs.py <판 폴더> <나올 csv>
"""
import csv
import json
import re
import sys
from pathlib import Path

root, out = Path(sys.argv[1]), sys.argv[2]
rows = []
for d in sorted(root.glob("r*/no_plan_*")):
    f = d / "result" / "events.csv"
    if not f.exists():
        rows.append({"run": d.parent.name, "scene": d.name, "pass": "no result"})
        continue
    ev = [(float(r[0]), r[2], r[3], ",".join(r[4:])) for r in csv.reader(f.open())
          if re.match(r"^[0-9.]+$", r[0])]
    s = json.loads((d / "result" / "summary.json").read_text())
    iso = [t for t, _, e, _ in ev if e == "ROBOT_ISOLATED"]
    end = iso[0] if iso else 1e9
    steps = [x for t, who, e, x in ev if e == "LOCAL_YIELD" and who == "pode1" and t <= end]
    shipped = [x for _, _, e, x in ev if e == "ORDER_SHIPPED"]
    rows.append({
        "run": d.parent.name, "scene": d.name, "pass": s["pass"], "shipped": s["orders_shipped"],
        "shipped_pode1": sum("robot=pode1" in x for x in shipped),
        "isolated": len(iso), "isolated_who": " ".join(w for _, w, e, _ in ev if e == "ROBOT_ISOLATED"),
        "goal_failed": sum(e == "GOAL_FAILED" for _, _, e, _ in ev),
        "waits": steps.count("wait"), "backups": steps.count("backup"),
        "blocked_before": any(e in ("BLOCKED_WAIT", "ZONE_MARKED_BLOCKED") and w == "pode1" and t <= end
                              for t, w, e, _ in ev),
        "isolated_at_s": f"{iso[0]:.0f}" if iso else "", "duration_s": f"{s['duration_s']:.0f}",
        "failed_checks": " ".join(k for k, v in s["checks"].items() if not v["ok"])})
with open(out, "w", newline="") as f:
    w = csv.DictWriter(f, max(rows, key=len).keys())
    w.writeheader()
    w.writerows(rows)
for r in sorted(rows, key=lambda r: (r["scene"], r["run"])):
    print(*r.values(), sep=" | ")
