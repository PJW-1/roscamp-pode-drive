"""진단(판정에 안 씀): 판마다 CLEAN_HOME(집으로 감) 사건과 그때 pode3 보고 자세, 붙어 서기 수, CLEAN_LAPS_END 유무를 찍는다."""
import json
import sys
from pathlib import Path

for run in map(Path, sys.argv[1:]):
    rec = [json.loads(l) for l in (run / "fleet_record.jsonl").read_text(encoding="utf-8", errors="replace").splitlines() if l.strip()]
    ev = [r for r in rec if r.get("out") == "EventOut" and r.get("robot") == "pode3"]
    st = [r for r in rec if r.get("in") == "on_robot_state" and r["args"][0] == "pode3"]
    homes = [r for r in ev if r.get("code") == "CLEAN_HOME"]
    tucks = [r for r in ev if r.get("code") == "CLEAN_YIELD" and "tucks in" in r.get("detail", "")]
    laps = [r for r in ev if r.get("code") == "CLEAN_LAPS_END"]
    print(f"== {run.parent.parent.name}/{run.name}: CLEAN_HOME {len(homes)}, tucks {len(tucks)}, CLEAN_LAPS_END {len(laps)}, last t {rec[-1].get('t')}")
    for h in homes:
        prev = [s for s in st if s["t"] <= h["t"]]
        p = prev[-1]["args"] if prev else None
        pose = f"({p[1]:.3f}, {p[2]:.3f}, yaw {p[3]:.2f}) {p[4]}" if p else "-"
        print(f"   {h['t']:7.1f} {h['detail']} | pode3 {pose}")
