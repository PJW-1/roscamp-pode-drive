"""접촉 들어가기 전후 pode3 참 자세(위치 · 방향)와 cmd_vel: 들어갈 때 앞으로 갔나 돌았나."""
import math, sys
from pathlib import Path
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w6-tt75fix/results/2026-12-06/cleaner_static_v3_gz/scripts")
import analyze
R = Path.home() / "gz_runs/cleaner_v3_gz"
for arg in sys.argv[1:]:
    name, t0, t1, ox, oy = arg.split(":")
    t0, t1 = float(t0), float(t1)
    obj = {"shape": "box", "xy": (float(ox), float(oy))}
    bag = analyze.read_bag(R / name / "bag", ["/pode3/sim/truth", "/pode3/cmd_vel"])
    pairs = [(t, analyze._stamp(m.header.stamp)) for t, m in bag["/pode3/sim/truth"]]
    clock = analyze.SimClock(pairs)
    tr = [(analyze._stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
           analyze._yaw(m.pose.pose.orientation)) for _, m in bag["/pode3/sim/truth"]]
    cmd = [(clock(t), m.linear.x, m.angular.z) for t, m in bag["/pode3/cmd_vel"]]
    print("==", name)
    last = None
    for t, x, y, yaw in tr:
        if t0 <= t <= t1 and (last is None or t - last >= 0.25):
            g = analyze.object_gap(obj, x, y, yaw)[0]
            c = [v for v in cmd if abs(v[0] - t) < 0.06]
            cv = f"cmd v={c[-1][1]:+.3f} w={c[-1][2]:+.3f}" if c else "cmd -"
            print(f"t={t:7.2f} x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):7.1f} gap_mm={g*1000:6.1f} {cv}")
            last = t
