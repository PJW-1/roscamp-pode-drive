"""v8b 판의 static_watch 표본: 끼임 둘레(t0..t1) 표본 수 · 간격 · 값."""
import sys
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w6-tt75fix/results/2026-12-06/cleaner_static_v3_gz/scripts")
import analyze
d, t0, t1 = Path(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
bag = analyze.read_bag(d / "bag", ["/pode3/sim/truth", "/pode3/FollowWall/static_watch", "/pode3/FollowWall/state"])
pairs = [(t, analyze._stamp(m.header.stamp)) for t, m in bag["/pode3/sim/truth"]]
clock = analyze.SimClock(pairs)
w = [(clock(t), m.obstacle, m.suspect, m.no_progress) for t, m in bag["/pode3/FollowWall/static_watch"]]
print(d.name, "watch samples", len(w), "any no_progress", any(x[3] for x in w))
sel = [x for x in w if t0 <= x[0] <= t1]
print("in window", len(sel))
for x in sel:
    print(f"{x[0]:.3f} {x[1]} {x[2]} {x[3]}")
st = bag.get("/pode3/FollowWall/state", [])
print("FollowWall/state msgs", len(st))
for t, m in st:
    tt = clock(t)
    if t0 <= tt <= t1:
        print(f"state {tt:.3f} {m}"[:300])
