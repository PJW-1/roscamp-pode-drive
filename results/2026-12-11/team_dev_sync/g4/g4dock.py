"""도크 하나마다: 바로 앞 구간 끝 → 도크(또는 앞 자리) 도착 구간, 도착 → DOCKED, DOCKED → 다음 구간 끝."""
import csv, sys, statistics as st, re
from pathlib import Path
print("| 판 | 출고 간격 평균 s | 도크 접근 구간 s(WORK/OUT) | 도착 → DOCKED s | DOCKED → 다음 구간 끝 s |")
print("|---|---|---|---|---|")
for d in sys.argv[1:]:
    d = Path(d); rows = list(csv.DictReader(open(d / "events.csv", encoding="utf-8")))
    ships = sorted(float(r["time_s"]) for r in rows if r["code"] == "ORDER_SHIPPED")
    by = {}
    for r in rows:
        by.setdefault(r["source"], []).append((float(r["time_s"]), r["code"], r["detail"]))
    app = {"W": [], "O": []}; dk = []; out = []
    for rob, ev in by.items():
        segs = [(t, det) for t, c, det in ev if c == "SEGMENT_DONE"]
        for i, (t, c, det) in enumerate(ev):
            if c != "DOCKED" or not (det.startswith("at WORK") or det.startswith("at OUTBOUND")):
                continue
            kind = "W" if det.startswith("at WORK") else "O"
            prev = [s for s in segs if s[0] <= t]
            if len(prev) < 2:
                continue
            arr, before = prev[-1], prev[-2]
            if not re.search(r"to (W|O|W_F|O_F)$", arr[1]):
                continue
            app[kind].append(arr[0] - before[0]); dk.append(t - arr[0])
            nxt = [s for s in segs if s[0] > t]
            if nxt:
                out.append(nxt[0][0] - t)
    gap = (ships[-1] - ships[0]) / (len(ships) - 1)
    f = lambda xs: f"{st.mean(xs):.1f}" if xs else "-"
    print(f"| {d.parent.parent.name}/{d.name} | {gap:.1f} | {f(app['W'])} / {f(app['O'])} | {f(dk)} | {f(out)} |")
