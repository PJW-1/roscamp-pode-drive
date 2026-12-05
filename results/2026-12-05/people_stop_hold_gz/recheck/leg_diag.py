"""판 하나의 people_diag 줄을 시각순으로(사건 줄 전부 + 상태가 바뀐 줄만), 사람 · 로봇 자세와 함께 찍는다."""
import json, math, sys
from bisect import bisect_left
from pathlib import Path
rec = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
print("keys", sorted(rec.keys()))
diag = [(t, d) for t, d in rec.get("people_diag", []) if isinstance(d, dict)]
print("diag n", len(diag), "first keys", sorted(diag[0][1].keys()) if diag else None)
truth, movers = rec["truth"], rec["movers"]
def at(track, t):
    ts = [r[0] for r in track]
    k = min(bisect_left(ts, t), len(track) - 1)
    return track[k]
mv = [(t, xyz[0], xyz[1]) for t, xyz in movers]
prev = None
for t, d in diag:
    key = (d.get("event"), d.get("state"), d.get("hit"), d.get("held_hit"), d.get("now_hit"), d.get("around_hit"), d.get("waiting"))
    if d.get("event") or key != prev:
        r = at(truth, t)
        try:
            p = at(mv, t)
            dist = round(math.hypot(p[1] - r[1], p[2] - r[2]), 3)
            pp = (round(p[1], 3), round(p[2], 3))
        except Exception as e:
            dist, pp = None, str(e)[:30]
        short = {k: v for k, v in d.items() if k not in ("band", "held_band")}
        print(round(t, 2), "robot", (round(r[1], 3), round(r[2], 3)), "person", pp, "d", dist, json.dumps(short, ensure_ascii=False)[:330])
    prev = key
