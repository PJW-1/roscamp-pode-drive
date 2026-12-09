"""G-B 원자료 조사(2026-12-09): 상자가 scan에 언제 보였나, 언제 닿았나, 그때 cmd_vel · odom · AMCL · FollowWall 상태.

    python3 box_probe.py <판 폴더>...   (ws_simplify install을 source한 셸에서: FleetEvent · FollowWallState)
라이다는 rplidar_link가 base_link에 대해 yaw 180도(bag tf_static)라 빔 각에 pi를 더한다.
"""
import json, math, sys
from bisect import bisect_left
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import gz_common as gc

R = "pode3"
HALF = 0.04

def st(s): return s.sec + s.nanosec * 1e-9
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def interp(seq, t):
    ts = [s[0] for s in seq]
    i = bisect_left(ts, t)
    if i <= 0: return seq[0]
    if i >= len(seq): return seq[-1]
    return seq[i] if ts[i]-t < t-ts[i-1] else seq[i-1]

def run(d):
    d = Path(d)
    box = None
    for l in open(d/"board_mover.jsonl"):
        e = json.loads(l)
        if e.get("ev") == "place":
            box = (e["x"], e["y"]); tplace = e["t"]; break
    topics = ["/central/events", f"/{R}/sim/truth", f"/{R}/odom", f"/{R}/amcl_pose", f"/{R}/cmd_vel",
              f"/{R}/scan", f"/{R}/tf_static", f"/{R}/FollowWall/state"]
    bag = gc.read_bag(d/"bag", topics)
    pairs = [(t, st(m.header.stamp)) for t, m in bag[f"/{R}/sim/truth"]]
    clock = gc.SimClock(pairs)
    truth = [(st(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation)) for _, m in bag[f"/{R}/sim/truth"]]
    odom = [(st(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation)) for _, m in bag[f"/{R}/odom"]]
    amcl = [(st(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation)) for _, m in bag[f"/{R}/amcl_pose"]]
    cmd = [(clock(t), m.linear.x, m.angular.z) for t, m in bag[f"/{R}/cmd_vel"]]
    ev = [(st(m.stamp) or clock(t), m.code, m.source, m.detail) for t, m in bag["/central/events"]]
    lx = ly = 0.0
    for _, m in bag[f"/{R}/tf_static"]:
        for tr in m.transforms:
            if "laser" in tr.child_frame_id or "lidar" in tr.child_frame_id or "scan" in tr.child_frame_id:
                lx, ly = tr.transform.translation.x, tr.transform.translation.y
                print("  laser tf", tr.header.frame_id, "->", tr.child_frame_id, round(lx,3), round(ly,3), round(tr.transform.translation.z,3))
    rect = gc.box_rect(box, HALF)
    print(f"== {d.name}: box at {box} placed t={tplace}")
    # 줄 6 다리
    for t, c, s, det in ev:
        if s == R and c.startswith("CLEAN_") and ("line 5" in det or "line 6" in det or "line 7" in det):
            print(f"  {t:7.2f} {c} {det[:90]}")
    # scan에 상자 점
    first_seen = None; seen = []
    for _, m in bag[f"/{R}/scan"]:
        t = st(m.header.stamp)
        if t < tplace: continue
        _, x, y, th = interp(truth, t)
        r = np.asarray(m.ranges); a = m.angle_min + np.arange(len(r))*m.angle_increment
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        cx, cy = x + lx*math.cos(th) - ly*math.sin(th), y + lx*math.sin(th) + ly*math.cos(th)
        px = cx + r[ok]*np.cos(th + math.pi + a[ok]); py = cy + r[ok]*np.sin(th + math.pi + a[ok])
        n = int(np.sum((px > rect[0]-0.02) & (px < rect[2]+0.02) & (py > rect[1]-0.02) & (py < rect[3]+0.02)))
        dist = math.hypot(box[0]-x, box[1]-y)
        if n: seen.append((t, n, dist))
        if n >= 3 and first_seen is None: first_seen = (t, n, dist)
    print("  first scan with >=3 box pts:", first_seen and tuple(round(v,3) for v in first_seen))
    near = [s for s in seen if s[2] < 0.6]
    print("  box pts while within 0.6 m (t, n, center dist):", [(round(a,1), b, round(c,3)) for a,b,c in near[::max(1,len(near)//12)]])
    # 닿음
    fp = gc.footprint()
    contact = None; worst = (9, None)
    for t, x, y, th in truth:
        if t < tplace: continue
        g, ins = gc.box_gap(rect, x, y, th, fp)
        if g < worst[0]: worst = (g, t)
        if contact is None and g < gc.CONTACT_M: contact = t
    print(f"  first contact t={contact}, min gap {worst[0]*1000:.1f} mm at t={worst[1]}")
    if contact:
        t0 = contact
        print("  around contact: t | cmd vx wz | truth v | odom v | truth xy | odom-derived | amcl xy | gap mm")
        def spd(seq, t, w=0.5):
            a = interp(seq, t-w); b = interp(seq, t)
            return math.hypot(b[1]-a[1], b[2]-a[2])/max(1e-6, b[0]-a[0])
        for k in np.arange(-3, 8.01, 0.5):
            t = t0 + k
            c = interp(cmd, t); tr = interp(truth, t); am = interp(amcl, t)
            g, _ = gc.box_gap(rect, tr[1], tr[2], tr[3], fp)
            print(f"  {t:7.2f} | {c[1]:+.3f} {c[2]:+.2f} | {spd(truth,t):.3f} | {spd(odom,t):.3f} | ({tr[1]:.3f},{tr[2]:.3f},{math.degrees(tr[3]):.0f}) | amcl ({am[1]:.3f},{am[2]:.3f}) err {math.hypot(am[1]-tr[1], am[2]-tr[2]):.3f} | {g*1000:.0f}")
        # 줄이 끝난 때 위치 차
        done = [t for t, c, s, det in ev if s == R and c == "CLEAN_LINE_DONE" and t > t0]
        if done:
            t = done[0]; tr = interp(truth, t); am = interp(amcl, t); od = interp(odom, t)
            print(f"  next LINE_DONE t={t:.2f}: truth ({tr[1]:.3f},{tr[2]:.3f}) amcl ({am[1]:.3f},{am[2]:.3f}) err {math.hypot(am[1]-tr[1], am[2]-tr[2]):.3f}")
        # odom 이동 vs 참 이동, 접촉 동안
        a, b = interp(odom, t0), interp(odom, t0+5); ta, tb = interp(truth, t0), interp(truth, t0+5)
        print(f"  contact..+5 s: odom moved {math.hypot(b[1]-a[1], b[2]-a[2]):.3f} m, truth moved {math.hypot(tb[1]-ta[1], tb[2]-ta[2]):.3f} m")
        fw = bag[f"/{R}/FollowWall/state"]
        rows = [(st(m.header.stamp), m.wall_seen, m.side, m.error, m.applied_shift) for _, m in fw if t0-3 <= st(m.header.stamp) <= t0+6]
        print("  FollowWall state near contact (t, wall_seen, side, e, shift):", [(round(a,1), b, c, round(e,3), round(f,3)) for a,b,c,e,f in rows[::max(1,len(rows)//10)]])

if __name__ == "__main__":
  for d in sys.argv[1:]:
    run(d)
