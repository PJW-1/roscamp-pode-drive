"""판 하나: 기다림 사건(wait_start · wait_end)과 기다리는 동안 몇 초마다 띠 · 둘레 값, 사람 · 로봇 중심 거리."""
import json, math, sys
from bisect import bisect_left
from pathlib import Path
rec = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
step = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
diag = [(t, d) for t, d in rec.get("people_diag", []) if isinstance(d, dict)]
truth = rec["truth"]
mv = [(t, xyz[0], xyz[1]) for t, xyz in rec["movers"]]
def at(track, t):
    ts = [r[0] for r in track]
    return track[min(bisect_left(ts, t), len(track) - 1)]
last = -1e9
print("t_start", rec["t_start"], "t_end", rec["t_end"], "status", rec["status"])
for t, d in diag:
    ev = d.get("event")
    if ev in ("wait_start", "wait_end", "watch_moved_drop_band") or (d.get("state") == "wait" and t - last >= step):
        r, p = at(truth, t), at(mv, t)
        print(round(t, 2), ev, d.get("state"), "waited", d.get("waited"), "hit", d.get("hit"), "held", d.get("held_hit"),
              "now", d.get("now_hit"), "around_pts", d.get("around_pts"), "around_hit", d.get("around_hit"),
              "around_d", d.get("around_d"), "end", d.get("end_reason") if ev == "wait_end" else "",
              "robot", (round(r[1], 3), round(r[2], 3)), "person", (round(p[1], 3), round(p[2], 3)),
              "d", round(math.hypot(p[1] - r[1], p[2] - r[2]), 3))
        if d.get("state") == "wait":
            last = t
