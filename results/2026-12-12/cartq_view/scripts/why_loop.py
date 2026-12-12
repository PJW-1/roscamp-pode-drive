"""cartq 다시 보기 판 분석(읽기만): 위치 추정 어긋남, 전역 costmap의 지도에 없는 막힘, 집 앞까지 길이 있는지, 몸과 벽 · 진열대 틈.
사용: python3 why_loop.py <map.pkl> <run_dir> [...]   (map.pkl은 snap.py가 받은 /pode3/map)
"""
import json, math, pickle, re, sys
from collections import deque
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from fleet_interfaces.msg import RobotState

GOAL = (0.14, 0.29)                    # back_nav 목표(planner_server 로그의 to)
BAND = (0.15, 1.25, 0.18, 0.36)        # 남쪽 통로(x0, x1, y0, y1)
L, W, CX = 0.12, 0.112, -0.018         # 몸 직사각형(params rotate_guard_body_*)

def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi

def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9

def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("", ""))
    want = {"/pode3/sim/truth": Odometry, "/pode3/state": RobotState, "/pode3/odom": Odometry,
            "/pode3/global_costmap/costmap": OccupancyGrid, "/pode3/plan": Path}
    out = {k: [] for k in want}
    while r.has_next():
        t, data, _ = r.read_next()
        if t in want:
            out[t].append(deserialize_message(data, want[t]))
    return out

def grid(m):
    i = m.info
    return np.array(m.data, dtype=np.int16).reshape(i.height, i.width), i.resolution, i.origin.position.x, i.origin.position.y

def occ_points(mp):
    a = np.frombuffer(mp["data"], dtype=np.uint8).reshape(mp["h"], mp["w"])
    js, iis = np.nonzero((a > 50) & (a != 255))
    return np.stack([mp["ox"] + (iis + 0.5) * mp["res"], mp["oy"] + (js + 0.5) * mp["res"]], axis=1)

def body_gap(pts, x, y, th):
    """몸 직사각형과 점들 사이 가장 작은 거리(안이면 음수, 칸 크기 반은 빼지 않음)."""
    c, s = math.cos(th), math.sin(th)
    d = pts - (x, y)
    near = d[(np.abs(d[:, 0]) < 0.3) & (np.abs(d[:, 1]) < 0.3)]
    if not len(near):
        return 9.0
    lx = c * near[:, 0] + s * near[:, 1] - CX
    ly = -s * near[:, 0] + c * near[:, 1]
    qx, qy = np.abs(lx) - L / 2, np.abs(ly) - W / 2
    out = np.hypot(np.maximum(qx, 0), np.maximum(qy, 0))
    inside = np.minimum(np.maximum(qx, qy), 0)
    return float(np.min(out + inside))

def reachable(a, res, ox, oy, start, goal, clear_r=0.06):
    """OccupancyGrid 값 < 99(INSCRIBED 99 · LETHAL 100이 아님, 모름 -1은 allow_unknown이라 지나감) 칸만 지나 start에서 goal 칸(±0.05 m)까지 갈 수 있는가(출발 칸 둘레는 비운다)."""
    h, w = a.shape
    free = a < 99
    si, sj = int((start[0] - ox) / res), int((start[1] - oy) / res)
    r = int(clear_r / res)
    free[max(sj - r, 0):sj + r + 1, max(si - r, 0):si + r + 1] = True
    gi, gj = int((goal[0] - ox) / res), int((goal[1] - oy) / res)
    tol = int(0.05 / res)
    seen = np.zeros_like(free)
    q = deque([(sj, si)]); seen[sj, si] = True
    while q:
        j, i = q.popleft()
        if abs(i - gi) <= tol and abs(j - gj) <= tol:
            return True
        for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nj, ni = j + dj, i + di
            if 0 <= nj < h and 0 <= ni < w and free[nj, ni] and not seen[nj, ni]:
                seen[nj, ni] = True; q.append((nj, ni))
    return False

def events(run):
    rows = []
    for line in open(f"{run}/fleet_record.jsonl"):
        m = re.search(r'"(CLEAN_[A-Z_]+)"', line)
        if m:
            d = json.loads(line)
            rows.append((float(d.get("t", 0)), m.group(1), str(d.get("detail") or d.get("msg") or "")))
    return rows

def leg_at(evs, t):
    last = ""
    for te, k, msg in evs:
        if te > t:
            break
        if k == "CLEAN_SENT":
            last = msg.split(",")[0]
    return last

def main():
    mp = pickle.load(open(sys.argv[1], "rb"))["/pode3/map"]
    static = occ_points(mp)
    sa = np.frombuffer(mp["data"], dtype=np.uint8).reshape(mp["h"], mp["w"])
    report = {}
    for run in sys.argv[2:]:
        b = read(f"{run}/bag")
        evs = events(run)
        truth = [(stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw_q(m.pose.pose.orientation)) for m in b["/pode3/sim/truth"]]
        tt = np.array([t[0] for t in truth])
        # 1) 보고한 자세(AMCL) - 참 자세
        errs = []
        for m in b["/pode3/state"]:
            ts = m.stamp.sec + m.stamp.nanosec * 1e-9
            k = int(np.clip(np.searchsorted(tt, ts), 0, len(tt) - 1))
            _, x, y, th = truth[k]
            errs.append((ts, math.hypot(m.pose.x - x, m.pose.y - y), abs(math.degrees(wrap(m.pose.theta - th))), m.state))
        errs = [e for e in errs if e[0] > 10.0]  # 처음 10 s(첫 자세 잡기 전)는 뺀다
        first = {lim: next((round(e[0], 1) for e in errs if e[2] > lim), None) for lim in (10, 30)}
        emax = max(errs, key=lambda e: e[2]) if errs else None
        # 바퀴 기록(odom)의 방향 변화 - 참 방향 변화(100 s 기준): 바퀴가 미끄러지면 벌어진다
        od = [(stamp(m.header), yaw_q(m.pose.pose.orientation)) for m in b["/pode3/odom"]]
        odt = np.array([o[0] for o in od])
        def at(series_t, series, t):
            return series[int(np.clip(np.searchsorted(series_t, t), 0, len(series) - 1))]
        t0 = 100.0
        o0, r0 = at(odt, od, t0)[1], at(tt, truth, t0)[3]
        slip = []
        for t in (105, 110, 115, 117, 118, 119, 120, 121, 122, 123, 125, 130, 140):
            o, r = at(odt, od, t)[1], at(tt, truth, t)[3]
            e = min(errs, key=lambda e: abs(e[0] - t)) if errs else (t, 0, 0, "")
            slip.append((t, round(math.degrees(wrap((o - o0) - (r - r0))), 1), round(e[2], 1), round(e[1], 3)))
        # 2) 몸과 벽 · 진열대 틈(참 자세, 지도 칸 중심 기준)
        gaps = [(t, body_gap(static, x, y, th)) for t, x, y, th in truth[::5]]
        gmin = min(gaps, key=lambda g: g[1])
        touch = [(round(t, 1), round(g, 4), leg_at(evs, t)) for t, g in gaps if g <= 0.005]
        # 3) 전역 costmap: 통로에서 지도에 없는 막힘 칸 수, 집 앞까지 길이 있는가(보고한 자세 출발)
        cm = []
        st = [(m.stamp.sec + m.stamp.nanosec * 1e-9, m.pose.x, m.pose.y) for m in b["/pode3/state"]]
        stt = np.array([s[0] for s in st])
        for m in b["/pode3/global_costmap/costmap"]:
            a, res, ox, oy = grid(m)
            ts = stamp(m.header)
            x0, x1, y0, y1 = BAND
            i0, i1, j0, j1 = int((x0 - ox) / res), int((x1 - ox) / res), int((y0 - oy) / res), int((y1 - oy) / res)
            lethal = a[j0:j1, i0:i1] >= 99  # OccupancyGrid 비용 지도: 99 INSCRIBED, 100 LETHAL
            # 지도(같은 원점 · 해상도라고 보고 같은 칸)에 점유 칸이 8 cm 안에 없는 막힘 칸
            r = int(0.08 / mp["res"])
            phantom = 0
            for j, i in zip(*np.nonzero(lethal)):
                gj, gi = j + j0, i + i0
                if not ((sa[max(gj - r, 0):gj + r + 1, max(gi - r, 0):gi + r + 1] > 50) & (sa[max(gj - r, 0):gj + r + 1, max(gi - r, 0):gi + r + 1] != 255)).any():
                    phantom += 1
            k = int(np.clip(np.searchsorted(stt, ts), 0, len(stt) - 1))
            ok = reachable(a, res, ox, oy, (st[k][1], st[k][2]), GOAL)
            cm.append((round(ts, 1), phantom, ok))
        first_phantom = next((c for c in cm if c[1] >= 20), None)
        first_noway = next((c for c in cm if not c[2] and c[0] > 100), None)
        report[run] = dict(
            end=evs[-1][1] if evs else None, n_back_nav=sum(1 for e in evs if e[2].startswith("back_nav")),
            pose_err=dict(max_yaw_deg=round(emax[2], 1) if emax else None, at=round(emax[0], 1) if emax else None,
                          max_pos_m=round(max(e[1] for e in errs), 3), first_yaw_over_10=first[10], first_yaw_over_30=first[30],
                          leg_at_10=leg_at(evs, first[10]) if first[10] else None,
                          by_t_odom_slip_deg_amcl_yaw_err_deg_pos_err_m=slip),
            body_gap=dict(min_m=round(gmin[1], 4), at=round(gmin[0], 1), leg=leg_at(evs, gmin[0]), n_touch_samples=len(touch), touches=touch[:12]),
            costmap=dict(n=len(cm), max_phantom_cells=max(c[1] for c in cm), first_phantom_ge20=first_phantom,
                         first_no_way_home_after_100s=first_noway, last=cm[-1] if cm else None))
        print(json.dumps({run: report[run]}, ensure_ascii=False))
        np.save(f"{run}/why_err.npy", np.array([(e[0], e[1], e[2]) for e in errs]))
    json.dump(report, open(sys.argv[2] + "/../why_loop_report.json", "w"), ensure_ascii=False, indent=1)

if __name__ == "__main__":
    main()
