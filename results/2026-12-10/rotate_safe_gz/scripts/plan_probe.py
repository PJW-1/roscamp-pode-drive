import sys, math, bisect
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/rotsafe-1210/results/2026-12-10/rotate_safe_gz/scripts")
import gz_common as gc, scenes
from pathlib import Path
run = Path(sys.argv[1]); rect = scenes.rs_cart_rect("cartq"); fp = gc.footprint()
bag = gc.read_bag(run / "bag", ["/pode3/plan", "/pode3/state", "/pode3/sim/truth"])
pairs = [(t, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) for t, m in bag["/pode3/sim/truth"]]
ws = [p[0] for p in pairs]; ss = [p[1] for p in pairs]
def sim(w):
    i = min(max(bisect.bisect_left(ws, w), 1), len(ws) - 1)
    return ss[i-1] + (ss[i]-ss[i-1]) * (w - ws[i-1]) / max(ws[i]-ws[i-1], 1e-9)
truth = [(m.header.stamp.sec + m.header.stamp.nanosec*1e-9, m.pose.pose.position.x, m.pose.pose.position.y) for _, m in bag["/pode3/sim/truth"]]
tt = [r[0] for r in truth]
print("state type", type(bag["/pode3/state"][0][1]).__name__ if bag["/pode3/state"] else None)
for w, m in bag["/pode3/plan"]:
    t = sim(w)
    if 51.5 <= t <= 58.5:
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        gaps = []
        for i in range(1, len(pts)):
            a = math.atan2(pts[i][1]-pts[i-1][1], pts[i][0]-pts[i-1][0])
            gaps.append((gc.box_gap(rect, pts[i][0], pts[i][1], a, fp)[0], pts[i]))
        mg = min(gaps) if gaps else None
        print("plan t=%.2f frame=%s n=%d first=%s last=%s min truth gap along plan=%s" % (t, m.header.frame_id, len(pts), pts[0] if pts else None, pts[-1] if pts else None, ("%.4f at (%.3f,%.3f)" % (mg[0], *mg[1])) if mg else None))
st = bag["/pode3/state"]
if st:
    m0 = st[0][1]
    print("state fields", [f for f in m0.get_fields_and_field_types()][:20])
