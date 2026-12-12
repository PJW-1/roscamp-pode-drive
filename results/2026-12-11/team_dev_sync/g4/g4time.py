"""G4 운반 왕복 판들의 출고 시각 · 주차 · 막힘을 견준다(창 3 costmap만 바꾼 판 vs 팀 동기화 판)."""
import csv, json, sys, re
from pathlib import Path
runs = sys.argv[1:]
print("| 판 | duration_s | R-001 .. R-008 출고 시각(사건 시각, s) | 마지막 출고 → 끝 | 주차(앞 자리 → DOCKED P) s | W_F/O_F 앞 자리 → DOCKED s 합(건) | BLOCKED_WAIT · REROUTE |")
print("|---|---|---|---|---|---|---|")
for d in runs:
    d = Path(d); rows = list(csv.DictReader(open(d / "events.csv", encoding="utf-8")))
    dur = json.load(open(d / "summary.json"))["duration_s"]
    ship = {}
    for r in rows:
        if r["code"] == "ORDER_SHIPPED":
            m = re.match(r"(R-\d+)", r["detail"]); ship[m.group(1)] = float(r["time_s"])
    front = {}; park = []; st = []
    for r in rows:
        t = float(r["time_s"]); rob = r["source"]
        if r["code"] == "DOCK_FRONT":
            front[rob] = (t, r["detail"])
        elif r["code"] == "DOCKED" and rob in front:
            t0, det = front.pop(rob)
            (park if r["detail"].startswith("at P") else st).append(round(t - t0, 1))
    bw = sum(1 for r in rows if r["code"] == "BLOCKED_WAIT"); rr = sum(1 for r in rows if r["code"] == "REROUTE")
    last = max(ship.values()) if ship else None
    print(f"| {d.parent.parent.name}/{d.name} | {dur:.1f} | {' · '.join(f'{ship[k]:.0f}' for k in sorted(ship))} | "
          f"{'' if last is None else f'{dur - last:.1f}'} | {park or '-'} | {round(sum(st),1)} ({len(st)}) | {bw} · {rr} |")
