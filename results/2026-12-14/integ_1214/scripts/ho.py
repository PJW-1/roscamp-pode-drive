"""출고(O) 넘겨주기 시간: 앞 로봇이 O에서 떠나는 허락을 받은 순간부터
(1) 기다리던 뒤 로봇이 OUT_DOCK 허락을 받기까지, (2) 뒤 로봇이 OUTBOUND에 DOCKED가 되기까지.
뒤 로봇이 앞 로봇이 떠나기 전에 DOCK_QUEUED(OUTBOUND)였던 경우만 센다. 그리고 crossing 허락 수와 주요 사건 수.
사용: ho.py <판 폴더>"""
import json
import sys
from collections import Counter
from pathlib import Path

run = Path(sys.argv[1])
ev = []
for line in (run / "fleet_record.jsonl").open(encoding="utf-8"):
    d = json.loads(line)
    if d.get("code"):
        ev.append((float(d["t"]), d.get("robot", ""), d["code"], d.get("detail", "")))
ev.sort()

docked_out = [(t, r) for t, r, c, x in ev if c == "DOCKED" and "OUTBOUND" in x]
rows = []
for t_dock, a in docked_out:
    leave = next(((t, x) for t, r, c, x in ev if r == a and t > t_dock and c == "ZONE_GRANTED"), None)
    if not leave:
        continue
    t_leave = leave[0]
    # 떠나기 전에 OUTBOUND를 기다리던 다른 로봇
    waiting = {r for t, r, c, x in ev if c == "DOCK_QUEUED" and "OUTBOUND" in x and r != a and t_dock - 60 < t <= t_leave}
    for b in sorted(waiting):
        g = next((t for t, r, c, x in ev if r == b and t > t_leave - 0.01 and c == "ZONE_GRANTED"
                  and "OUT_DOCK" in x.split(" to ")[0] and x.split(" to ")[-1] in ("O", "O_F")), None)
        d2 = next((t for t, r, c, x in ev if r == b and g is not None and t > g and c == "DOCKED" and "OUTBOUND" in x), None)
        if g is None:
            continue
        rows.append((t_leave, a, b, g - t_leave, (d2 - t_leave) if d2 else None))
print(f"O handovers (waiting robot only): {len(rows)}")
for t, a, b, dg, dd in rows:
    print(f"  {t:7.1f} {a} leaves -> {b} granted +{dg:4.1f} s, docked +{dd:4.1f} s" if dd else
          f"  {t:7.1f} {a} leaves -> {b} granted +{dg:4.1f} s, not docked")
if rows:
    gs = [r[3] for r in rows]
    ds = [r[4] for r in rows if r[4] is not None]
    print(f"  mean grant +{sum(gs) / len(gs):.2f} s, mean docked +{(sum(ds) / len(ds)) if ds else float('nan'):.2f} s")
cross = [(t, r, x) for t, r, c, x in ev if c == "ZONE_GRANTED" and "cross" in x.lower()]
print(f"crossing grants: {len(cross)}")
for t, r, x in cross[:12]:
    print(f"  {t:7.1f} {r} {x[:110]}")
keys = ("ROBOT_ISOLATED", "DOCK_FAILED", "GOAL_RETRY", "DOCK_REAPPROACH", "CLEAN_STUCK", "CLEAN_SKIPPED",
        "CLEAN_LINE_SKIPPED", "CLEAN_AVOID_STOP", "CLEAN_AVOID_GAP", "CLEAN_LAPS_END", "CLEAN_YIELD", "CLEAN_TUCK",
        "CLEAN_HOME", "CLEAN_DEFER", "DEADLOCK", "BASE_END_WAIT", "DOCK_QUEUED")
cnt = Counter(c for _, _, c, _ in ev)
print("events: " + ", ".join(f"{k} {cnt[k]}" for k in keys if cnt[k]))
other = sorted((c, n) for c, n in cnt.items() if c.startswith("CLEAN_") and c not in keys)
print("other CLEAN_: " + ", ".join(f"{c} {n}" for c, n in other))
