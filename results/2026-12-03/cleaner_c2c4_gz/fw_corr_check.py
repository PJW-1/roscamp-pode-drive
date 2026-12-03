"""FollowWall이 실제로 건 보정을 주기마다 본다(보고서 11.8.15). python3 fw_corr_check.py [--rows 폴더] <판 폴더>...

판 폴더마다, 두 자리(edge 2 동쪽 벽 토막, edge 1 남쪽 벽 표본)마다 한 줄 JSON을 낸다.
구간은 그 다리의 CLEAN_SENT부터 표본(stub_split.py와 같은 조건) 끝까지이고, 표본 앞을 "앞", 표본을 "토막"이라 부른다.
주기(FollowWall/state 한 건)마다:
  - 기록된 값: wall_seen, side, e, 거른 값, 옮긴 양.
  - 다시 계산한 값: 그 주기에 쓰였을 scan과 추정 자세(map -> odom tf x odom)로 wall_geometry.cpp의 판정을 다시 돌려,
    벽 쪽 옆이 어느 검사에서 걸렸는지 낸다(min_points, max_fit_rms, map_fit, max_angle_diff, max_error,
    max_expected_dist, outer_wall_only). map_fit은 지도 쪽 가상 점의 직선 맞추기 실패다.
  - 기준 경로에서 벗어난 양(벽이 있는 오른쪽이 +, mm): 참 자세(d_true), 추정 자세(d_est).
    토막의 "controller가 본 추종 오차"는 d_est - 몸 자리에서 실제로 옮겨진 양(applied_shift x 경로 끝 감쇠 x 벽 법선의
    벽 쪽 성분, stub_split.shift_to)이다.
  - 거부 주기는 쓰인 scan을 기록으로 가릴 수 없어(진단 값이 0), 기록 시각으로 가장 새 scan의 사유를 내고, 바로 앞 scan으로
    계산해도 같은 사유인지 센다(rejected_same_why_with_previous_scan).
거른 값이 0으로 돌아간 때(벽 맞추기가 끊기거나 고른 옆이 바뀜)를 "초기화"로 센다.
추정 자세는 controller가 쓴 값이다: 그때까지 받은 마지막 odom -> base와, 그 시각의 map -> odom을 tf2 버퍼처럼 header
시각으로 끼워 읽은 값(AMCL은 transform_tolerance 1.0 s만큼 앞선 시각으로 내므로 약 1 s 전에 낸 값이 읽힌다).
"돌기 시작"은 토막 바로 앞에서 제자리 회전이 아니면서 |w| >= 0.45 rad/s가 이어진 구간의 첫 주기다. 그때 추정 자세가
참 자세보다 진행 방향으로 앞선 양(along, 뒤처지면 -)과 옆으로 벗어난 양(across, 오른쪽 +)을 낸다.
--rows를 주면 주기마다의 값을 <폴더>/<판>_<다리>.csv로 쓴다.
"""
import csv
import json
import math
import statistics
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
W = HERE.parents[2]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(W / "tools"))
import follow_wall_bag_check as F  # noqa: E402
import stub_split as S  # noqa: E402

A, C = S.A, S.C
MAP = W / "sim/fleet_gz_sim/maps/arena_v7_fine.yaml"
# cleaner_follow_wall.yaml 값
MAX_EXPECTED = 0.15
DEADBAND = 0.005
MAX_CORR = 0.02
ALPHA = 0.1
SCAN_TIMEOUT = 0.3
TURN_W = 0.45
SPOTS = (("edge 2", "E"), ("edge 1", "S"))
REASONS = ("min_points", "max_fit_rms", "map_fit", "max_angle_diff", "max_error", "max_expected_dist",
           "outer_wall_only")


def fit_with_ends(points, params=F.FIT):
    """fitLine과 같되 인라이어를 직선에 투영한 양 끝도 낸다. (fit, 이유, 양 끝)"""
    n = len(points)
    need = max(2, params.min_points)
    if n < need:
        return F.LineFit(inliers=n), "min_points", None
    p = np.asarray(points, dtype=float)
    mt = F.Mt19937(42)
    best, best_n = None, 0
    for _ in range(params.ransac_iterations):
        i = F.uniform_int(mt, 0, n - 1)
        j = F.uniform_int(mt, 0, n - 1)
        if i == j:
            j = (j + 1) % n
        ux, uy = p[j] - p[i]
        ln = math.hypot(ux, uy)
        if ln < 1e-6:
            continue
        nx, ny = -uy / ln, ux / ln
        mask = np.abs(nx * (p[:, 0] - p[i, 0]) + ny * (p[:, 1] - p[i, 1])) <= params.ransac_threshold
        k = int(mask.sum())
        if k > best_n:
            best, best_n = mask, k
    if best_n < need:
        return F.LineFit(inliers=best_n), "min_points", None
    q = p[best]
    f = F.least_squares(q)
    t = f.dx * (q[:, 0] - f.cx) + f.dy * (q[:, 1] - f.cy)
    ends = ((f.cx + t.min() * f.dx, f.cy + t.min() * f.dy), (f.cx + t.max() * f.dx, f.cy + t.max() * f.dy))
    f.ok = f.rms <= params.max_rms
    return f, (None if f.ok else "max_fit_rms"), ends


def is_outer_wall(grid, x0, y0, theta, thr):
    """isOuterWall: 광선이 처음 만난 점유 칸 뒤로 지도 끝까지 다른 점유 칸이 없으면 참."""
    res = grid.resolution
    h, w = grid.data.shape
    c, s = math.cos(grid.oyaw), math.sin(grid.oyaw)
    rx, ry = x0 - grid.ox, y0 - grid.oy
    gx, gy = (c * rx + s * ry) / res, (-s * rx + c * ry) / res
    dx, dy = math.cos(theta - grid.oyaw), math.sin(theta - grid.oyaw)
    ix, iy = int(math.floor(gx)), int(math.floor(gy))
    inf = math.inf
    sx, sy = (1 if dx > 0.0 else -1), (1 if dy > 0.0 else -1)
    tmx = inf if abs(dx) < 1e-12 else ((ix + (1 if dx > 0.0 else 0)) - gx) / dx
    tmy = inf if abs(dy) < 1e-12 else ((iy + (1 if dy > 0.0 else 0)) - gy) / dy
    tdx = inf if abs(dx) < 1e-12 else 1.0 / abs(dx)
    tdy = inf if abs(dy) < 1e-12 else 1.0 / abs(dy)
    phase = 0
    while True:
        if ix < 0 or iy < 0 or ix >= w or iy >= h:
            return phase > 0
        occ = int(grid.data[iy, ix]) >= thr
        if phase == 0 and occ:
            phase = 1
        elif phase == 1 and not occ:
            phase = 2
        elif phase == 2 and occ:
            return False
        if tmx < tmy:
            tmx += tdx
            ix += sx
        else:
            tmy += tdy
            iy += sy


def measure_side(pts_all, grid, pose, side, p=F.WALL):
    """measureSide를 그대로 따르고, 걸린 검사 이름들을 낸다(빈 목록이면 통과)."""
    out = {"side": side, "valid": False, "why": [], "window": 0, "pts": 0, "rms": 0.0, "meas": 0.0, "exp": 0.0,
           "e": 0.0, "adiff": 0.0}
    pts = F.select_window(pts_all, side, p.window)
    out["window"] = len(pts)
    m, why, _ = fit_with_ends(pts, p.fit)
    out.update(pts=m.inliers, rms=m.rms, meas=m.dist)
    if why:
        out["why"] = [why]
        return out
    exp = F.expected_points(grid, pose, pts, p.window.range + p.max_error, p.occupied_threshold)
    x, why, ends = fit_with_ends(exp, p.fit)
    out["exp"] = x.dist
    if why:
        out["why"] = ["map_fit"]
        return out
    dot = m.dx * x.dx + m.dy * x.dy
    out["adiff"] = math.acos(min(1.0, abs(dot)))
    out["e"] = m.dist - x.dist
    if out["adiff"] > p.max_angle_diff:
        out["why"].append("max_angle_diff")
    if abs(out["e"]) > p.max_error:
        out["why"].append("max_error")
    if out["why"]:
        return out
    if x.dist > MAX_EXPECTED:
        out["why"] = ["max_expected_dist"]
        return out
    yaw = pose[2]
    rays = (yaw + math.atan2(x.ny, x.nx), yaw + math.atan2(ends[0][1], ends[0][0]),
            yaw + math.atan2(ends[1][1], ends[1][0]))
    if not all(is_outer_wall(grid, pose[0], pose[1], a, p.occupied_threshold) for a in rays):
        out["why"] = ["outer_wall_only"]
        return out
    out["valid"] = True
    return out


def signed_offset(poly, p):
    """꺾은선에서 p가 벗어난 양: 진행 방향의 오른쪽이 +."""
    best = None
    for a, b in zip(poly, poly[1:]):
        L = math.dist(a, b)
        if L < 1e-9:
            continue
        u = max(0.0, min(1.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / L ** 2))
        q = (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))
        d = math.dist(p, q)
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if best is None or d < best[0]:
            best = (d, -math.copysign(d, cross) if cross else 0.0)
    return best[1]


class TfPair:
    """tf 한 쌍(부모 -> 자식)의 기록: tf2 버퍼처럼 header 시각으로 끼워 읽는다."""

    def __init__(self, bag, parent, child):
        rows = []
        for rx, m in bag["/pode3/tf"]:
            for tr in m.transforms:
                if tr.header.frame_id.strip("/").endswith(parent) and tr.child_frame_id.strip("/").endswith(child):
                    t = tr.transform
                    rows.append((rx, S.stamp(tr), t.translation.x, t.translation.y, A.yaw_of(t.rotation)))
        self.rows = rows
        self.rx = np.array([r[0] for r in rows])
        self.outside = 0   # stamp를 사이에 둔 둘이 없어 가까운 값을 쓴 횟수(tf2라면 실패)

    def latest(self, rx):
        """rx까지 받은 것 가운데 마지막(받은 시각 기준)."""
        k = int(np.searchsorted(self.rx, rx, side="right")) - 1
        return self.rows[k] if k >= 0 else None

    def at(self, stamp, rx):
        """rx까지 받은 것 가운데 stamp를 사이에 둔 둘을 끼워 읽는다(앞뒤가 없으면 가까운 쪽)."""
        k = int(np.searchsorted(self.rx, rx, side="right"))
        if k == 0:
            return None
        lo = max(0, k - 60)
        seg = sorted(self.rows[lo:k], key=lambda r: r[1])
        st = [r[1] for r in seg]
        i = int(np.searchsorted(st, stamp, side="right"))
        if i == 0:
            self.outside += 1
            return seg[0][2:]
        if i == len(seg):
            self.outside += 1
            return seg[-1][2:]
        a, b = seg[i - 1], seg[i]
        f = 0.0 if b[1] <= a[1] else (stamp - a[1]) / (b[1] - a[1])
        return (a[2] + f * (b[2] - a[2]), a[3] + f * (b[3] - a[3]),
                a[4] + f * math.remainder(b[4] - a[4], 2 * math.pi))


def static_base_to(bag, frame):
    static = {}
    for _, m in bag["/pode3/tf_static"]:
        for tr in m.transforms:
            t = tr.transform
            static[(tr.header.frame_id, tr.child_frame_id)] = (0.0, 0.0, t.translation.x, t.translation.y,
                                                               A.yaw_of(t.rotation))
    return F.static_base_to(static, frame)


def check(run: Path, rows_dir=None):
    grid = F.load_map(MAP)
    topics = ["/central/events", "/pode3/FollowWall/state", "/pode3/sim/truth", "/pode3/tf",
              "/pode3/tf_static", "/pode3/scan", "/pode3/is_rotating_to_heading", "/pode3/cmd_vel"]
    bag = A.read_bag(run / "bag", topics)
    truth_raw = bag["/pode3/sim/truth"]
    rec_t = np.array([t for t, _ in truth_raw])
    sim_t = np.array([S.stamp(m) for _, m in truth_raw])
    to_sim = lambda t: float(np.interp(t, rec_t, sim_t))  # noqa: E731
    pose = lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, A.yaw_of(m.pose.pose.orientation))  # noqa: E731
    truth = S.Track([(S.stamp(m), *pose(m)) for _, m in truth_raw])
    tf_mo = TfPair(bag, "map", "odom")
    tf_ob = TfPair(bag, "odom", "base_footprint")
    scans = bag["/pode3/scan"]
    scan_rx = np.array([t for t, _ in scans])
    base_scan = static_base_to(bag, scans[0][1].header.frame_id)
    rot = [(t, m.data) for t, m in bag["/pode3/is_rotating_to_heading"]]
    rot_t = np.array([t for t, _ in rot])
    cmd = [(t, getattr(m, "twist", m)) for t, m in bag["/pode3/cmd_vel"]]
    cmd_t = np.array([t for t, _ in cmd])
    clean = [(to_sim(t), m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    sent = {}
    for t, m in clean:
        if m.code == "CLEAN_SENT":
            sent.setdefault(" ".join(m.detail.split(" ")[:2]), t)
    edge_names = [" ".join(m.detail.split(" ")[:2]) for _, m in clean
                  if m.code == "CLEAN_SENT" and m.detail.startswith("edge ")]
    paths = C.edge_paths(C.records(run))
    pts_cache = {}

    def scan_pts(k):
        if k not in pts_cache:
            s = scans[k][1]
            pts_cache[k] = F.scan_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                                         *base_scan)[0]
        return pts_cache[k]

    out = []
    for leg, side in SPOTS:
        res = {"run": run.name, "leg": leg, "wall": side}
        sp = S.split(run, leg, side)
        if not sp.get("n") or leg not in sent or leg not in edge_names:
            res["error"] = sp.get("error", "no samples")
            out.append(res)
            continue
        ref = S.rounded(paths[edge_names.index(leg)][1], S.TURN_R)
        t0, (s0, s1) = sent[leg], sp["t_range"]
        u = S.WALLS[side][0]
        rows, prev = [], None
        for rx, m in bag["/pode3/FollowWall/state"]:
            ts = S.stamp(m)
            if not t0 <= ts <= s1:
                continue
            # controller가 쓴 추정 자세: 그때까지 받은 마지막 odom -> base, 그 시각의 map -> odom(tf2처럼 끼워 읽음).
            # AMCL은 map -> odom을 transform_tolerance(1.0 s)만큼 앞선 시각으로 내므로, 지금 시각에 읽히는 값은
            # 약 1 s 전에 낸 것이다
            ob = tf_ob.latest(rx)
            mo = tf_mo.at(ob[1], rx) if ob else None
            if mo is None:
                continue
            est = S.compose(mo, ob[2:])
            newest = tf_mo.latest(rx)
            est_new = S.compose(newest[2:], ob[2:])   # 가장 새 AMCL 값을 바로 썼다면
            tr = truth.at(ts)
            # 벽 쪽 옆: 추정 자세에서 본 벽 방향
            wall_side = 1 if (-math.sin(est[2]) * u[0] + math.cos(est[2]) * u[1]) > 0 else -1
            k = int(np.searchsorted(scan_rx, rx, side="right")) - 1
            tried = [kk for kk in (k, k - 1, k - 2, k + 1) if 0 <= kk < len(scans)]
            # 기록된 잰 거리와 같은 scan을 고른다(RANSAC 시드가 고정이라 같은 scan이면 값이 같다)
            pick, off = None, None
            for kk in tried:
                o = {sd: measure_side(scan_pts(kk), grid, est, sd) for sd in (1, -1)}
                if pick is None:
                    pick, off = kk, o
                if m.wall_seen and abs(o[int(m.side)]["meas"] - m.measured_dist) < 1e-6:
                    pick, off = kk, o
                    break
            scan_age = ts - S.stamp(scans[pick][1])
            w = off[wall_side]
            other = off[-wall_side]
            # 거부 주기는 어느 scan이 쓰였는지 기록으로 가릴 수 없다: 바로 앞 scan으로도 사유가 같은지 본다
            why_prev = None
            if not m.wall_seen and pick - 1 >= 0:
                why_prev = "+".join(measure_side(scan_pts(pick - 1), grid, est, wall_side)["why"]) or "(valid)"
            i = int(np.searchsorted(rot_t, rx, side="right")) - 1
            j = int(np.searchsorted(cmd_t, rx, side="right")) - 1
            reset = prev is not None and prev["filt"] != 0.0 and (not m.wall_seen or int(m.side) != prev["side"])
            row = {"t": round(ts, 2), "part": "stub" if ts >= s0 else "pre",
                   "x": tr[0], "y": tr[1], "yaw_deg": math.degrees(tr[2]) % 360,
                   "seen": int(m.wall_seen), "side": int(m.side), "e": m.error, "filt": m.filtered_error,
                   "shift": m.applied_shift, "rec_pts": m.fit_points, "rec_meas": m.measured_dist,
                   "wall_side": wall_side, "off_valid": int(w["valid"]), "off_why": "+".join(w["why"]),
                   "off_e": w["e"], "off_meas": w["meas"], "off_exp": w["exp"], "off_pts": w["pts"],
                   "off_window": w["window"], "off_rms": w["rms"], "off_adiff": w["adiff"],
                   "other_valid": int(other["valid"]), "scan_age": scan_age, "scan_same": int(
                       bool(m.wall_seen) and abs(off[int(m.side)]["meas"] - m.measured_dist) < 1e-6),
                   "rot": int(rot[i][1]) if i >= 0 else -1, "v": cmd[j][1].linear.x if j >= 0 else 0.0,
                   "w": cmd[j][1].angular.z if j >= 0 else 0.0,
                   "d_true": signed_offset(ref, tr[:2]), "d_est": signed_offset(ref, est[:2]),
                   "d_est_new": signed_offset(ref, est_new[:2]), "off_exp_diff": w["exp"] - m.expected_dist,
                   "est_dx": est[0] - tr[0], "est_dy": est[1] - tr[1],
                   "est_dyaw_deg": math.degrees(math.remainder(est[2] - tr[2], 2 * math.pi)),
                   "new_dx": est_new[0] - tr[0], "new_dy": est_new[1] - tr[1],
                   "reset": int(reset), "scan_stale": int(scan_age > SCAN_TIMEOUT),
                   "why_prev_scan": why_prev, "shift_eff": S.shift_to(m, est, ref, u)}
            rows.append(row)
            prev = row
        res.update(summarise(rows, s0))
        res["tf_not_bracketed"] = tf_mo.outside
        if rows_dir:
            write_rows(Path(rows_dir) / f"{run.name}_{leg.replace(' ', '')}.csv", rows)
        out.append(res)
    return out


def mm(v):
    return round(v * 1000, 1)


def summarise(rows, s0):
    res = {"cycles": len(rows)}
    for part in ("pre", "stub"):
        rs = [r for r in rows if r["part"] == part]
        seen = [r for r in rs if r["seen"]]
        lost = [r for r in rs if not r["seen"]]
        why = {k: 0 for k in REASONS}
        for r in lost:
            for k in (r["off_why"].split("+") if r["off_why"] else ["(offline valid)"]):
                why[k] = why.get(k, 0) + 1
        res[part] = {"n": len(rs), "seen": len(seen), "rejected": len(lost),
                     "rejected_why": {k: v for k, v in why.items() if v},
                     "rejected_same_why_with_previous_scan": sum(
                         (r["off_why"] or "(valid)") == r["why_prev_scan"] for r in lost),
                     "rejected_while_rotating_in_place": sum(r["rot"] == 1 for r in lost),
                     "rejected_scan_stale": sum(r["scan_stale"] for r in lost),
                     "resets": [{"t": r["t"], "x": round(r["x"], 3), "y": round(r["y"], 3),
                                 "yaw_deg": round(r["yaw_deg"], 1), "why": r["off_why"] or "side change",
                                 "shift_before_mm": mm(rows[rows.index(r) - 1]["shift"]),
                                 "d_true_mm": mm(r["d_true"]), "d_est_mm": mm(r["d_est"])}
                                for r in rs if r["reset"]]}
    # 다시 계산한 값이 기록과 맞는지: 판정 일치 수, 같은 scan을 찾은 주기에서 e 차
    same = [r for r in rows if r["scan_same"] and r["wall_side"] == r["side"]]
    res["offline_check"] = {
        "verdict_agrees": sum((r["seen"] == 1) == bool(r["off_valid"] or r["other_valid"]) for r in rows),
        "of": len(rows), "seen_with_same_scan": len(same), "seen": sum(r["seen"] for r in rows),
        "e_diff_p90_mm": mm(float(np.percentile([abs(r["off_e"] - r["e"]) for r in same], 90))) if same else None,
        "e_diff_max_mm": mm(max((abs(r["off_e"] - r["e"]) for r in same), default=0.0)),
        "e_diff_mean_mm": mm(statistics.fmean(abs(r["off_e"] - r["e"]) for r in same)) if same else None}
    stub = [r for r in rows if r["part"] == "stub"]
    if stub:
        seen = [r for r in stub if r["seen"]]
        first, last = stub[0], stub[-1]
        on = next((r for r in stub if r["shift"] != 0.0), None)
        ideal = [max(-MAX_CORR, min(MAX_CORR, r["e"])) if abs(r["e"]) >= DEADBAND else 0.0 for r in seen]
        # 토막 앞의 마지막 초기화와 그 뒤 첫 성공
        before = [r for r in rows if r["t"] <= first["t"]]
        k = max((i for i, r in enumerate(before) if r["reset"]), default=None)
        restart = next((r for r in before[k:] if r["seen"]), None) if k is not None else None
        res["stub_corr"] = {
            "e_mm": [mm(seen[0]["e"]), mm(statistics.fmean(r["e"] for r in seen)), mm(seen[-1]["e"])] if seen else None,
            "filtered_mm": [mm(first["filt"]), mm(statistics.fmean(r["filt"] for r in stub)), mm(last["filt"])],
            "shift_mm": [mm(first["shift"]), mm(statistics.fmean(r["shift"] for r in stub)), mm(last["shift"])],
            "shift_if_no_filter_mean_mm": mm(statistics.fmean(ideal)) if ideal else None,
            "shift_zero_cycles": sum(r["shift"] == 0.0 for r in stub),
            "shift_on_after_stub_start_s": round(on["t"] - s0, 2) if on else None,
            "last_reset_before_stub_s": round(s0 - before[k]["t"], 2) if k is not None else None,
            "filter_age_at_stub_start_s": round(s0 - restart["t"], 2) if restart else None,
            "d_true_mm": [mm(first["d_true"]), mm(statistics.fmean(r["d_true"] for r in stub)), mm(last["d_true"])],
            "d_est_mm": [mm(first["d_est"]), mm(statistics.fmean(r["d_est"] for r in stub)), mm(last["d_est"])],
            "d_est_newest_amcl_mm": [mm(first["d_est_new"]), mm(statistics.fmean(r["d_est_new"] for r in stub)),
                                     mm(last["d_est_new"])],
            "track_err_mean_mm": mm(statistics.fmean(r["d_est"] - r["shift_eff"] for r in stub)),
            "shift_eff_mean_mm": mm(statistics.fmean(r["shift_eff"] for r in stub)),
            "uncorrected_mean_mm": mm(statistics.fmean(r["e"] - r["shift"] for r in seen)) if seen else None,
            "est_yaw_err_mean_deg": round(statistics.fmean(r["est_dyaw_deg"] for r in stub), 2),
            "v_mean": round(statistics.fmean(r["v"] for r in stub), 3),
            "w_mean": round(statistics.fmean(r["w"] for r in stub), 3)}
    # 돌기 시작: 토막 앞에서 끊기지 않고 이어진 |w| >= 0.45(제자리 회전 아님) 구간의 첫 주기
    k = next((i for i, r in enumerate(rows) if r["part"] == "stub"), len(rows))
    j = k
    while j > 0 and rows[j - 1]["rot"] != 1 and abs(rows[j - 1]["w"]) >= TURN_W:
        j -= 1
    if j < k:
        ts, arc = rows[j], rows[j:k]
        c, sn = math.cos(math.radians(ts["yaw_deg"])), math.sin(math.radians(ts["yaw_deg"]))
        along = lambda dx, dy: c * dx + sn * dy  # noqa: E731
        across = lambda dx, dy: sn * dx - c * dy  # noqa: E731
        inner = min(arc, key=lambda r: r["d_true"])
        res["turn_start"] = {
            "t": ts["t"], "x": round(ts["x"], 3), "y": round(ts["y"], 3), "yaw_deg": round(ts["yaw_deg"], 1),
            "est_along_mm": mm(along(ts["est_dx"], ts["est_dy"])), "est_across_mm": mm(across(ts["est_dx"], ts["est_dy"])),
            "newest_amcl_along_mm": mm(along(ts["new_dx"], ts["new_dy"])),
            "newest_amcl_across_mm": mm(across(ts["new_dx"], ts["new_dy"])),
            "shift_mm": mm(ts["shift"]), "d_true_mm": mm(ts["d_true"]), "d_est_mm": mm(ts["d_est"]),
            "most_inside_d_true_mm": mm(inner["d_true"]), "most_inside_yaw_deg": round(inner["yaw_deg"], 1),
            "turn_s": round(rows[k]["t"] - ts["t"], 2) if k < len(rows) else None}
    pre = [r for r in rows if r["part"] == "pre"]
    if pre:
        res["pre_corr"] = {
            "shift_max_mm": mm(max(r["shift"] for r in pre)), "shift_min_mm": mm(min(r["shift"] for r in pre)),
            "e_max_mm": mm(max(r["e"] for r in pre)), "e_min_mm": mm(min(r["e"] for r in pre)),
            "d_true_max_mm": mm(max(r["d_true"] for r in pre)), "d_est_max_mm": mm(max(r["d_est"] for r in pre)),
            "rotating_in_place_cycles": sum(r["rot"] == 1 for r in pre)}
    return res


def write_rows(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = ["t", "part", "x", "y", "yaw_deg", "seen", "side", "e", "filt", "shift", "wall_side", "off_valid",
            "off_why", "off_e", "off_pts", "off_window", "off_rms", "off_adiff", "scan_age", "rot", "v", "w",
            "d_true", "d_est", "d_est_new", "est_dx", "est_dy", "est_dyaw_deg", "new_dx", "new_dy", "reset"]
    scale = {"e", "filt", "shift", "off_e", "off_rms", "d_true", "d_est", "d_est_new", "est_dx", "est_dy", "new_dx",
             "new_dy"}
    with path.open("w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        wr.writerow([k + ("_mm" if k in scale else "") for k in keys])
        for r in rows:
            wr.writerow([(round(r[k] * 1000, 1) if k in scale else round(r[k], 3) if isinstance(r[k], float) else r[k])
                         for k in keys])


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--rows", default="")
    ap.add_argument("runs", nargs="+")
    args = ap.parse_args()
    for p in args.runs:
        for line in check(Path(p), args.rows or None):
            print(json.dumps(line, ensure_ascii=False))
