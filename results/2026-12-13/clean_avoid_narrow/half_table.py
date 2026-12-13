"""clean_avoid 돌아가는 다리 띠 반폭별 계산 표 (Gazebo 없이).

띠 검사는 cleaning.py _strip_refusal과 같다: keepout_rects(site, 0.0)의 사각형마다
segment_rect_distance(띠 선분, 사각형) <= half 이면 거절.
"""
import math, sys
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/clean-avoid-1213/pc/fleet_core")
from itertools import pairwise
from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.keepout import keepout_rects
from fleet_core.fleet_map.geometry import segment_rect_distance
from fleet_core.traffic.zone import cleaning as C

BODY = 0.085
HALVES = [0.185, 0.155, 0.135, 0.115]
STEP = 0.005
site = load_fleet_map("v7")
plan = C.CleanPlan(site, 0.12)
rects = keepout_rects(site, 0.0)
print("keepout rects (pad 0):")
for r in rects:
    print("  ", r)


def pt_gap(p):
    best = (1e9, None)
    for r in rects:
        d = segment_rect_distance(p, p, r)
        if d < best[0]:
            best = (d, r)
    return best


def strip_gap(strip):
    best = (1e9, None)
    for r in rects:
        for c, d in pairwise(strip):
            g = segment_rect_distance(c, d, r)
            if g < best[0]:
                best = (g, r)
    return best


print("\n== lines ==")
rows = []
for k, (a, b) in enumerate(plan.lines):
    span = math.dist(a, b)
    n = max(1, round(span / STEP))
    ss = [span * i / n for i in range(n + 1)]
    pts = [(a[0] + (b[0] - a[0]) * s / span, a[1] + (b[1] - a[1]) * s / span) for s in ss]
    gaps = [pt_gap(p) for p in pts]
    dmin, rmin = min(gaps, key=lambda g: g[0])
    cols = []
    for h in HALVES:
        ok = [g[0] > h for g in gaps]
        ivs, start = [], None
        for i, o in enumerate(ok):
            if o and start is None:
                start = i
            if (not o or i == len(ok) - 1) and start is not None:
                end = i if o else i - 1
                ivs.append((ss[start], ss[end]))
                start = None
        if all(ok):
            cols.append("ALL")
        elif not any(ok):
            cols.append("NONE")
        else:
            cols.append("PART " + ",".join(f"{x0:.2f}-{x1:.2f}" for x0, x1 in ivs))
        # 허락되는 점 가운데 금지 구역에 가장 가까운 중심 거리
        clear = [g[0] for g, o in zip(gaps, ok) if o]
        cols[-1] += f" [min clear {min(clear):.4f}]" if clear else ""
    print(f"line {k:2d} ({a[0]:.4f},{a[1]:.4f})->({b[0]:.4f},{b[1]:.4f}) span {span:.3f} "
          f"dmin {dmin:.4f} near {rmin}")
    for h, c in zip(HALVES, cols):
        print(f"    half {h:.3f}: {c}")

print("\n== scenes (12-13 stop pose, s_back from the README pre-run calc) ==")
L0 = plan.lines[0]
L6 = plan.lines[6]
L7 = plan.lines[7]
print("line0", L0, "line6", L6, "line7", L7)


def on(seg, s):
    (a, b) = seg
    span = math.dist(a, b)
    return (a[0] + (b[0] - a[0]) * s / span, a[1] + (b[1] - a[1]) * s / span)


scenes = {
    # S1 1: CLEAN_AVOID_STOP line 0 stops at (0.128, 0.244), off the line -> s0 = 0
    "S1 line0 (12-13 stop)": [(0.128, 0.244), on(L0, 0.0), on(L0, 0.428)],
    "S1 line0 (line part only)": [on(L0, 0.0), on(L0, 0.428)],
    # S2 1: stops at (1.118, 0.637), here = -0.0445 >= -tol/2 -> on line, s0 = 0
    "S2 line6 (12-13 stop)": [(1.118, 0.637), on(L6, 0.0), on(L6, 0.443)],
    # S2 1: line 7 stop at (1.133, 0.637), off line 7 -> s0 = 0; s_back about (1.24, 0.5375)
    "S2 line7 (12-13 stop, not judged)": [(1.133, 0.637), on(L7, 0.0),
                                           on(L7, math.dist(L7[0], (1.24, 0.5375)))],
}
shared = C.SHARED
for name, strip in scenes.items():
    g, r = strip_gap(strip)
    verdict = "  ".join(f"{h:.3f}:{'OK' if g > h else 'REFUSED'}" for h in HALVES)
    print(f"{name}: strip {[(round(x, 4), round(y, 4)) for x, y in strip]}")
    print(f"    min centre gap {g:.4f} to {r} (body edge {g - BODY:+.4f}) -> {verdict}")
    # 쥐기: 띠 0.185 안 지점 + 다리 [(m), back] 0.18 안 지점. 비공용이면 _clean_conflict가 거절
    near = []
    for nm in site.nodes:
        pose = site.node_pose(nm)
        gs = C._path_gap(pose, strip)
        gl = C._path_gap(pose, [strip[0], strip[-1]])
        if gs <= 0.185 or gl <= 0.18:
            z = site.nodes[nm].zone
            kind = site.zones[z].kind if z is not None else None
            near.append(f"{nm}(zone {z}, {kind}, strip {gs:.3f}, leg {gl:.3f})")
    print("    nodes gripped:", near or "none")
    nonshared = [s for s in near if f", {shared}," not in s]
    print("    non-shared gripped (refuses):", nonshared or "none")
