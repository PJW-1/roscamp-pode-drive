"""TB 플러그인 규칙을 그대로(창 제한 · 꼭짓점 최근접 · 그 점에서 직선 0.15 m 이상 첫 점, 끝점 0.2 m 안 건너뜀) bag에 다시 적용해
옛 규칙과 고친 규칙의 띠 안 시간을 센다. 플러그인 집계(band_cycles)와 맞춰 보려는 것."""
import json, math, sys
from pathlib import Path
W = Path("/mnt/c/Users/pjw/ros2camp/wt/tbwatch-1213/results/2026-12-13/turn_band_watch")
sys.path.insert(0, str(W))
import watch_detail as wd  # noqa: E402
S, GOAL = 0.15, 0.2

def sample(path, near):
    fx, fy = path[near]
    for i in range(near + 1, len(path)):
        if math.hypot(path[i][0] - fx, path[i][1] - fy) >= S:
            return i
    return len(path) - 1

def angle(path, pose, k):
    dx, dy = path[k][0] - pose[0], path[k][1] - pose[1]
    return math.degrees(math.atan2(-math.sin(pose[2]) * dx + math.cos(pose[2]) * dy,
                                   math.cos(pose[2]) * dx + math.sin(pose[2]) * dy))

def near_windowed(path, pose):
    reach = math.hypot(path[0][0] - pose[0], path[0][1] - pose[1]) + S
    best, near, along = math.inf, 0, 0.0
    for i, q in enumerate(path):
        if i:
            along += math.dist(path[i - 1], q)
            if along > reach:
                break
        d = math.hypot(q[0] - pose[0], q[1] - pose[1])
        if d < best:
            best, near = d, i
    return near

for cell in sys.argv[1:]:
    c = Path(cell)
    est, _ = wd.read_bag(next(c.glob("*/bag")))
    for f in sorted((c / "legs").glob("*.json"), key=lambda x: x.stat().st_mtime):
        rec = json.loads(f.read_text(encoding="utf-8"))
        if "_tb" not in rec.get("controller", ""):
            continue
        lo, hi = wd.band_for(rec, c / "watch_override.yaml")
        t0, t1 = rec["t_start"], rec["t_end"]
        kept = [k for k in rec.get("kept", []) if k[1]]
        poses = [p for p in est if t0 <= p[0] <= t1]
        old = new = skip = tot = 0.0
        amax = []
        turned = False
        ost = nst = 0.0
        for a, b in zip(poses, poses[1:]):
            dt = b[0] - a[0]
            if dt <= 0 or dt > 0.5:
                continue
            prev = [k for k in kept if k[0] <= a[0]]
            if not prev or len(prev[-1][1]) < 2:
                continue
            path, pose = prev[-1][1], a[1:4]
            tot += dt
            if math.hypot(path[-1][0] - pose[0], path[-1][1] - pose[1]) < GOAL:
                skip += dt
                continue
            ao = angle(path, pose, sample(path, 0))
            an = angle(path, pose, sample(path, near_windowed(path, pose)))
            if not turned and abs(ao) < 11.46:
                turned = True  # RotationShim angular_disengage_threshold 0.2 rad: 첫 제자리 회전이 끝남
            if turned:
                ost += dt * (lo <= abs(ao) <= hi)
                nst += dt * (lo <= abs(an) <= hi)
            old += dt * (lo <= abs(ao) <= hi)
            new += dt * (lo <= abs(an) <= hi)
            amax.append(abs(an))
        amax.sort()
        print(f"{c.name[-11:]} 판 {rec.get('rep', '?')}: 잰 {tot:.1f} s | 끝점 0.2 m 안 {skip:.1f} s | 띠 안: 옛 규칙 {old:.1f} s, "
              f"고친 규칙 {new:.1f} s | 첫 회전 뒤 띠 안: 옛 {ost:.1f} s, 고친 {nst:.1f} s | 고친 규칙 |각| 최대 {amax[-1] if amax else float('nan'):.1f}°, 95 % {amax[int(0.95*(len(amax)-1))] if amax else float('nan'):.1f}°")
