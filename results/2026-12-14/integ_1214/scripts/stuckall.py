"""판마다 CLEAN_STUCK 자리 · 앞 CLEAN_HOME 까닭 · 그 자리에 서 있던 시간 · CLEAN_ESCAPE. 사용: stuckall.py <판 폴더>..."""
import bisect, csv, json, math, sys
from pathlib import Path
for run in map(Path, sys.argv[1:]):
    if not (run / "fleet_record.jsonl").exists():
        continue
    ev = [json.loads(l) for l in open(run / "fleet_record.jsonl")]
    ev = [d for d in ev if d.get("code")]
    pos = []
    if (run / "robots.csv").exists():
        pos = [(float(r["time_s"]), float(r["x"]), float(r["y"])) for r in csv.DictReader(open(run / "robots.csv")) if r["robot"] == "pode3"]
    ts = [p[0] for p in pos]
    out = []
    for i, d in enumerate(ev):
        if d["code"] not in ("CLEAN_STUCK", "CLEAN_ESCAPE"):
            continue
        t = float(d["t"])
        why = next((e["detail"] for e in reversed(ev[:i]) if e.get("robot") == "pode3" and e["code"] == "CLEAN_HOME"), "")
        if pos:
            k = min(bisect.bisect_left(ts, t), len(pos) - 1); x, y = pos[k][1], pos[k][2]
            a = k
            while a > 0 and math.hypot(pos[a - 1][1] - x, pos[a - 1][2] - y) < 0.03: a -= 1
            b = k
            while b < len(pos) - 1 and math.hypot(pos[b + 1][1] - x, pos[b + 1][2] - y) < 0.03: b += 1
            where = f"({x:.3f}, {y:.3f}) stood {pos[a][0]:.1f}-{pos[b][0]:.1f} s ({pos[b][0]-pos[a][0]:.1f} s)"
        else:
            where = "(no robots.csv)"
        out.append(f"  {t:6.1f} {d['code']:12} {where} | {d['detail'][:110]} | home why: {why[:90]}")
    print(f"== {run.parent.parent.name}/{run.name}: {len(out)}")
    print("\n".join(out))
