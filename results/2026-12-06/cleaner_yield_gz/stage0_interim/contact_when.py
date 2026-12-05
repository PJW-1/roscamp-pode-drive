# fleet8_stage0_2의 pode2-pode3 접촉 시각과 그 둘레 관제 사건, fleet8_stage0_3의 마지막 사건을 뽑는다
import sys, math
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w6-yieldgz/results/2026-12-06/cleaner_yield_gz/scripts")
import yield_metrics as ym
from pathlib import Path
R = Path("/home/pjw/gz_runs/cleaner_yield_gz")
def load_raw(run):
    topics = ["/central/events", *[f"/{r}/sim/truth" for r in ym.ROBOTS]]
    bag = ym.read_bag(R / run / "bag", topics)
    pairs = [(t, ym._stamp(m.header.stamp)) for t, m in bag[f"/{ym.CLEANER}/sim/truth"]]
    truth = {r: [(ym._stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                  ym._yaw(m.pose.pose.orientation)) for _, m in bag[f"/{r}/sim/truth"]] for r in ym.ROBOTS}
    clock = ym.SimClock(pairs)
    events = [(ym._stamp(m.stamp) or clock(t), m.code, m.source, m.detail) for t, m in bag["/central/events"]]
    return truth, events
truth, events = load_raw("fleet8_stage0_2")
gaps = ym.pair_gaps(ym.Track(truth["pode2"]), ym.Track(truth["pode3"]))
low = [(t, g) for t, g in gaps if g < 0.03]
print("pode2-pode3 gap < 3 cm:", f"{low[0][0]:.1f}..{low[-1][0]:.1f} s" if low else "none")
tmin, gmin = min(gaps, key=lambda x: x[1]); print(f"min gap {gmin*1000:.1f} mm at t={tmin:.1f}")
p2 = ym.Track(truth["pode2"]).at(tmin, 1.0); p3 = ym.Track(truth["pode3"]).at(tmin, 1.0)
print("pode2 at", [round(v, 3) for v in p2[1:]], " pode3 at", [round(v, 3) for v in p3[1:]])
for t, c, s, d in events:
    if tmin - 25 <= t <= tmin + 8: print(f"  {t:7.1f} {s:8} {c:22} {d[:150]}")
truth3, ev3 = load_raw("fleet8_stage0_3")
print("== stage0_3 last events")
for t, c, s, d in ev3[-25:]: print(f"  {t:7.1f} {s:8} {c:22} {d[:150]}")
