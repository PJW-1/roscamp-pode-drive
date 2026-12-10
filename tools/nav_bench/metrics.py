import math
import statistics
import sys
from bisect import bisect_left
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import movers as mv  # noqa: E402
import shim_metrics as sm  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
NAV2 = ROOT / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
ARENA = ROOT / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_map_v7.yaml"
WALL = 0.05


# ---- 몸과 경기장 ----
def footprint(path=NAV2):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    return [tuple(p) for p in yaml.safe_load(
        data["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])]


def arena_rects(path=ARENA):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    x0, y0, x1, y1 = data["bounds"]
    walls = [(x0 - WALL, y0 - WALL, x1 + WALL, y0), (x0 - WALL, y1, x1 + WALL, y1 + WALL),
             (x0 - WALL, y0, x0, y1), (x1, y0, x1 + WALL, y1)]
    shelves = [tuple(s) for s in data.get("sim_shelves", data["shelves"])]
    return [mv.rect(*r) for r in walls + shelves]


# ---- 지표 ----
def sign_changes(values, deadband):
    last, count = 0, 0
    for v in values:
        if abs(v) < deadband:
            continue
        s = 1 if v > 0 else -1
        if last and s != last:
            count += 1
        last = s
    return count


def blocked_events(truth, window_s, move_m):
    count, i = 0, 0
    while i < len(truth):
        j = i
        while j < len(truth) and truth[j][0] - truth[i][0] < window_s:
            j += 1
        if j >= len(truth):
            break
        if max(math.dist(truth[i][1:3], p[1:3]) for p in truth[i:j + 1]) < move_m:
            count += 1
            i = j
        else:
            i += 1
    return count


def path_length(truth):
    return sum(math.dist(a[1:3], b[1:3]) for a, b in zip(truth, truth[1:], strict=False))


def body_clearance(truth, body, statics, movers, mover_track):
    times = [m[0] for m in mover_track]
    out = []
    for t, x, y, yaw in truth:
        shape = mv.to_world(body, x, y, yaw)
        d = min((mv.poly_dist(shape, r) for r in statics), default=math.inf)
        if movers and mover_track:
            k = min(bisect_left(times, t), len(times) - 1)
            for m, pose in zip(movers, mover_track[k][1:], strict=False):
                d = min(d, mv.poly_dist(shape, mv.mover_shape(m, tuple(pose))))
        out.append((t, d))
    return out


def events_below(series, limit):
    count, below = 0, False
    for _, d in series:
        if d <= limit and not below:
            count += 1
        below = d <= limit
    return count


def within(rows, t0, t1):
    return [r for r in rows if t0 <= r[0] <= t1]


# ---- 경로 추종 오차, 명령 w의 미분, 주기 놓침 ----
def seg_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    n = ax * ax + ay * ay
    k = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / n))
    return math.hypot(p[0] - a[0] - k * ax, p[1] - a[1] - k * ay)


def path_error(truth, plans):
    """참값 위치와 그때의 최신 전역 계획 사이 옆 거리 -> (평균, p95, 최대). 없으면 None."""
    times = [p[0] for p in plans]
    out = []
    for t, x, y, _ in truth:
        k = bisect_left(times, t + 1e-9) - 1
        if k < 0:
            continue
        pts = plans[k][1]
        if len(pts) == 1:
            out.append(math.dist((x, y), pts[0]))
        elif pts:
            out.append(min(seg_dist((x, y), a, b) for a, b in zip(pts, pts[1:], strict=False)))
    if not out:
        return None, None, None
    s = sorted(out)
    return statistics.fmean(out), s[math.ceil(0.95 * len(s)) - 1], s[-1]


def w_rates(cmd, period, gap=1.5):
    """cmd [(t, v, w)] -> (각가속도 RMS, 각저크 RMS). 간격이 gap * period를 넘으면 끊는다."""
    segments, cur = [], []
    for c in cmd:
        if cur and c[0] - cur[-1][0] > gap * period:
            segments.append(cur)
            cur = []
        cur.append(c)
    if cur:
        segments.append(cur)
    acc_sq, jerk_sq = [], []
    for seg in segments:
        acc = [(b[2] - a[2]) / period for a, b in zip(seg, seg[1:], strict=False)]
        acc_sq += [a * a for a in acc]
        jerk_sq += [((y - x) / period) ** 2 for x, y in zip(acc, acc[1:], strict=False)]

    def rms(sq):
        return math.sqrt(statistics.fmean(sq)) if sq else None
    return rms(acc_sq), rms(jerk_sq)


MISSED = "Control loop missed its desired rate"


def missed_loop_times(lines):
    """launch 로그 줄에서 주기 놓침 경고의 벽시계 시각(초) 목록."""
    out = []
    for line in lines:
        if MISSED not in line:
            continue
        for part in line.split("[")[1:]:
            stamp = part.split("]", 1)[0]
            try:
                out.append(float(stamp))
                break
            except ValueError:
                continue
    return out


def count_between(stamps, t0, t1):
    return sum(t0 <= s <= t1 for s in stamps)


# ---- 공정성, 통로 띠, 시간 나누기 ----
def run_order(repeat, controllers):
    n = len(controllers)
    base = [0]
    for i in range(1, n):
        base.append((i + 1) // 2 if i % 2 else n - i // 2)
    order = [controllers[(b + repeat) % n] for b in base]
    return order[::-1] if (repeat // n) % 2 else order


def start_error(pose, start):
    dist = math.hypot(pose[0] - start["x"], pose[1] - start["y"])
    dyaw = (pose[2] - math.radians(start["yaw_deg"]) + math.pi) % (2 * math.pi) - math.pi
    return dist, abs(math.degrees(dyaw))


def pose_off(pose, start, tol_m, tol_deg):
    dist, ddeg = start_error(pose, start)
    return dist > tol_m or ddeg > tol_deg


def in_band(points, band):
    if not points:
        return None
    low, high = band
    return all(low <= p[1] <= high for p in points)


def time_split(cmd, t0, t1, turn_wz):
    first = next((c[0] for c in cmd if abs(c[1]) > 1e-3 or abs(c[2]) > 1e-3), t1)
    out = {"wait_s": first - t0, "turn_s": 0.0, "stop_s": 0.0, "drive_s": 0.0}
    dist = 0.0
    for a, b in zip(cmd, cmd[1:], strict=False):
        if a[0] < first:
            continue
        dt = b[0] - a[0]
        if abs(a[1]) >= 0.005:
            out["drive_s"] += dt
            dist += a[1] * dt
        elif abs(a[2]) >= turn_wz:
            out["turn_s"] += dt
        else:
            out["stop_s"] += dt
    if cmd and cmd[-1][0] >= first and t1 > cmd[-1][0]:
        last, dt = cmd[-1], t1 - cmd[-1][0]
        if abs(last[1]) >= 0.005:
            out["drive_s"] += dt
            dist += last[1] * dt
        elif abs(last[2]) >= turn_wz:
            out["turn_s"] += dt
        else:
            out["stop_s"] += dt
    out["drive_vx"] = dist / out["drive_s"] if out["drive_s"] > 0 else None
    return out


def leg_metrics(rec, cfg, body, statics, missed=None):
    movers = [cfg["movers"][n] for n in rec.get("movers_names", [])]
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = within(rec["truth"], t0, t1)
    cmd = within(rec["cmd"], t0, t1)
    wz = [c[2] for c in cmd]
    dts = sorted(b[0] - a[0] for a, b in zip(cmd, cmd[1:], strict=False))
    clear = body_clearance(truth, body, statics, movers, rec["movers"])
    scans = [s[1] for s in within(rec["scan_min"], t0, t1) if s[1] is not None]
    goal = rec.get("goal") or cfg["goal"]
    start = rec.get("start_cfg") or cfg["start"]
    end_err = math.dist(truth[-1][1:3], (goal["x"], goal["y"])) if truth else None
    end_yaw = None if not truth else (
        (truth[-1][3] - math.radians(goal["yaw_deg"]) + math.pi) % (2 * math.pi) - math.pi)
    stalls, stall_s = sm.stall_far(truth, (goal["x"], goal["y"]), cfg["blocked_window_s"],
                                   cfg["blocked_move_m"])
    ok = rec["status"] == "SUCCEEDED" and end_err is not None and end_err <= cfg["arrive_m"]
    plan_pts = [pt for _, pts in within(rec.get("plans", []), t0, t1) for pt in pts]
    plan_ok = in_band(plan_pts, cfg["corridor_band"])
    truth_ok = in_band([p[1:3] for p in truth], cfg["corridor_band"])
    err = start_error(rec["start_pose"], start) if rec.get("start_pose") else (None, None)
    perr = path_error(truth, within(rec.get("plans", []), t0, t1))
    acc, jerk = w_rates(cmd, cfg.get("cmd_period_s", 0.05))
    walls = rec.get("wall_t0"), rec.get("wall_t1")
    return {
        "scenario": rec["scenario"], "leg": rec.get("leg", ""), "controller": rec["controller"],
        "repeat": rec["repeat"], "chained": rec.get("chained", False),
        "plan_in_band": plan_ok, "truth_in_band": truth_ok,
        "in_corridor": bool(plan_ok) and bool(truth_ok),
        "start_err_m": err[0], "start_err_deg": err[1], "replaced": rec.get("replaced", False),
        "start_ok": rec.get("start_ok"),
        **time_split(cmd, t0, t1, cfg["turn_wz"]),
        "status": rec["status"], "ok": ok, "end_err_m": end_err, "end_yaw_err_rad": end_yaw,
        "stall_far": stalls, "stall_far_s": stall_s,
        "retried": rec.get("retried", False), "pose_errors": rec.get("pose_errors", 0),
        "time_s": rec["t_end"] - rec["t_start"],
        "path_m": path_length(truth),
        "lidar_min_m": min(scans) if scans else None,
        "body_min_m": min(d for _, d in clear) if clear else None,
        "collisions": events_below(clear, cfg["collision_m"]),
        "blocked": blocked_events(truth, cfg["blocked_window_s"], cfg["blocked_move_m"]),
        "doridori": sign_changes(wz, cfg["doridori_deadband"]),
        "cpu_pct": None if not rec.get("cpu_s") or not rec.get("wall_s") else
        100.0 * rec["cpu_s"] / rec["wall_s"],
        "cmd_dt_p95_ms": 1000 * dts[int(0.95 * (len(dts) - 1))] if dts else None,
        "path_err_mean_m": perr[0], "path_err_p95_m": perr[1], "path_err_max_m": perr[2],
        "w_acc_rms": acc, "w_jerk_rms": jerk,
        "missed_loops": None if missed is None or None in walls else
        count_between(missed, *walls),
        "rtf": (t1 - t0) / rec["wall_s"] if rec.get("wall_s") else None,
        **sm.leg_shim(rec, (goal["x"], goal["y"]), t0, t1),
    }


def summary(values):
    vals = [v for v in values if v is not None]
    if not vals:
        return None, None
    return statistics.fmean(vals), (statistics.stdev(vals) if len(vals) > 1 else 0.0)


def welch(a, b):
    a = [v for v in a if v is not None]
    b = [v for v in b if v is not None]
    if len(a) < 2 or len(b) < 2:
        return None, None, None
    diff = statistics.fmean(a) - statistics.fmean(b)
    se = math.sqrt(statistics.variance(a) / len(a) + statistics.variance(b) / len(b))
    return diff, se, (diff / se if se > 0 else None)
