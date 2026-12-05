# 접촉 둘레 두 로봇의 속도와 청소 로봇 사건, stage0_3의 막힘 때 자리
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
def pose(tr, t): q = ym.Track(tr).at(t, 1.0); return None if q is None else tuple(round(v, 3) for v in q[1:])
def speed(tr, t):
    a, b = ym.Track(tr).at(t - 0.5, 1.0), ym.Track(tr).at(t + 0.5, 1.0)
    return None if a is None or b is None else round(math.hypot(b[1] - a[1], b[2] - a[2]) / max(b[0] - a[0], 1e-6), 3)
truth, events = load_raw("fleet8_stage0_2")
for t in (244, 246, 248, 249, 250, 250.1, 251, 252):
    print(f"t={t}: pode2 {pose(truth['pode2'], t)} v={speed(truth['pode2'], t)} | pode3 {pose(truth['pode3'], t)} v={speed(truth['pode3'], t)}")
print("pode3 events 205-282:")
for t, c, s, d in events:
    if s == "pode3" and 205 <= t <= 282: print(f"  {t:7.1f} {c:22} {d[:170]}")
truth3, ev3 = load_raw("fleet8_stage0_3")
print("== stage0_3 at 260 / 600 / 890:")
for t in (260, 600, 890):
    print(t, {r: pose(truth3[r], t) for r in ym.ROBOTS})
print("stage0_3 pode3 events 150-260:")
for t, c, s, d in ev3:
    if s == "pode3" and 150 <= t <= 260: print(f"  {t:7.1f} {c:22} {d[:170]}")
print("stage0_3 zone grants to Q1 150-260:")
for t, c, s, d in ev3:
    if 150 <= t <= 260 and "Q1" in d and c.startswith("ZONE"): print(f"  {t:7.1f} {s:6} {c:16} {d[:120]}")
