"""짧은 bag 읽기: 판정 원인 확인용(판 도구 함수 그대로 씀)."""
import math
import sys
from pathlib import Path

T = "/mnt/c/Users/pjw/ros2camp/wt/w7-yield1s/results/2026-12-06/cleaner_yield_gz/scripts"
sys.path.insert(0, T)
import yield_metrics as ym  # noqa: E402
from fleet_core import coverage  # noqa: E402
from fleet_core.fleet_map import load_fleet_map  # noqa: E402

R = Path.home() / "gz_runs/cleaner_yield_gz_s1"
plan = coverage.make_plan(load_fleet_map("v7"))
print("footprint", ym.footprint())
for k, ln in enumerate(plan.lines):
    print("line", k, [round(c, 4) for c in (*ln[0], *ln[1])])


def read(run):
    topics = [f"/{r}/sim/truth" for r in ym.ROBOTS]
    bag = ym.read_bag(R / run / "bag", topics)
    return {r: ym.Track([(ym._stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                          ym._yaw(m.pose.pose.orientation)) for _, m in bag[f"/{r}/sim/truth"]]) for r in ym.ROBOTS}


mode = sys.argv[1]
for arg in sys.argv[2:]:
    run, *win = arg.split(":")
    tr = read(run)
    if mode == "leg":
        t0, t1 = float(win[0]), float(win[1])
        print("==", run, t0, t1)
        t = t0
        while t <= t1 + 1e-6:
            c, a, b = tr["pode3"].at(t), tr["pode1"].at(t), tr["pode2"].at(t)
            print(f"  t {t:.1f} pode3 ({c[1]:.3f},{c[2]:.3f},{math.degrees(c[3]):.0f}) "
                  f"pode1 ({a[1]:.3f},{a[2]:.3f}) pode2 ({b[1]:.3f},{b[2]:.3f})")
            t += 1.0
        continue
    print("==", run)
    if mode == "p3":
        gaps = ym.pair_gaps(tr["pode3"], tr["pode1"], 95, 115)
        t, g = min(gaps, key=lambda x: x[1])
        print("min pode1-pode3 95..115", round(t, 3), round(g * 1000, 1))
        for tt in [t - 3, t - 2, t - 1, t, t + 1, t + 2, t + 3]:
            c, p = tr["pode3"].at(tt), tr["pode1"].at(tt)
            gg = min(gaps, key=lambda x: abs(x[0] - tt))[1]
            print(f"  t {tt:.2f} pode3 ({c[1]:.3f},{c[2]:.3f}, yaw {math.degrees(c[3]):.0f}) pode1 ({p[1]:.3f},{p[2]:.3f})"
                  f" center {math.hypot(c[1]-p[1], c[2]-p[2]):.3f} gap {gg*1000:.1f}")
        gaps0 = ym.pair_gaps(tr["pode3"], tr["pode1"], 0, 40)
        t0, g0 = min(gaps0, key=lambda x: x[1])
        c, p = tr["pode3"].at(t0), tr["pode1"].at(t0)
        print("min pode1-pode3 0..40", round(t0, 3), round(g0 * 1000, 1), f"pode3 ({c[1]:.3f},{c[2]:.3f}) pode1 ({p[1]:.3f},{p[2]:.3f})")
    elif mode == "solid":
        solid = ym.solid_gap_fn()
        seq = tr["pode3"].seq
        was = False
        for t, x, y, yaw in seq:
            g = solid(x, y, yaw)
            now = g < ym.CONTACT_M
            if now and not was:
                print(f"  contact start t {t:.3f} pode3 ({x:.3f},{y:.3f}, yaw {math.degrees(yaw):.0f}) gap {g*1000:.1f}")
            if was and not now:
                print(f"  contact end   t {t:.3f} pode3 ({x:.3f},{y:.3f}) gap {g*1000:.1f}")
            was = now
        site = load_fleet_map("v7")
        print("  bounds", site.bounds(), "shelves", getattr(site, "sim_shelves", None))
