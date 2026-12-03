"""기준 2 원인 가르기(보고서 11.8.10 (B)). python3 stub_split.py [--leg "edge 1" --wall S] <판 폴더>...

판 폴더마다 한 줄 JSON을 낸다. 기본은 edge 2 다리의 동쪽 벽 토막이고, --leg와 --wall(E, S, N, W)로 다른
다리 · 벽을 고른다. 표본마다 그 벽 틈을 나눈다(벽 쪽이 +, mm):
  틈 = G0 - E - Y,  E = A + O + S + R
  G0 경로가 준 틈, Y yaw 몫, E 참 자세 대 경로, A AMCL 오차, O odom 흐름, S FollowWall 보정, R 제어 나머지.
S는 applied_shift x 경로 끝 감쇠 무게 x 잰 벽 법선의 벽 쪽 성분이다(S_raw는 감쇠 전 applied_shift).
기준 경로 점은 참 몸 중심에서 가장 가까운 점 하나를 쓰고, 모든 몫을 벽 쪽 성분으로 낸다.
시간은 header 시각(시뮬 시간)으로 맞춘다. "그때 쓰이던 AMCL 갱신"만 bag 기록 시각 차례로 고른다.
"""
import json
import math
import statistics
import sys
from pathlib import Path

import numpy as np

W = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(W / "results/2026-12-01/cleaner_fix_gz"))
sys.path.insert(0, str(W / "results/2026-12-01/cleaner_fix_gz2"))
sys.path.insert(0, str(W / "pode/pode_fsm"))
import analyze as A  # noqa: E402
import cause as C  # noqa: E402
from pode_fsm.geometry import rounded  # noqa: E402

HALF = 0.056        # 몸 반폭
TURN_R = 0.10       # pode_fsm turn_radius_m
FW_AGE = 0.2        # FollowWall 상태를 쓰는 최대 나이(s)
TAPER = 0.20        # FollowWall shift_taper_length
LOW = 0.02
# 벽 이름: (벽 쪽 단위 벡터, 그 방향으로 잰 벽 좌표)
WALLS = {"E": ((1.0, 0.0), A.X1), "W": ((-1.0, 0.0), -A.X0), "N": ((0.0, 1.0), A.Y1), "S": ((0.0, -1.0), -A.Y0)}


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Track:
    """header 시각으로 끼워 읽는 자세 열(x, y, yaw)."""

    def __init__(self, rows):
        rows = sorted(rows)
        self.t = np.array([r[0] for r in rows])
        self.x = np.array([r[1] for r in rows])
        self.y = np.array([r[2] for r in rows])
        self.yaw = np.unwrap(np.array([r[3] for r in rows]))

    def at(self, t):
        return (float(np.interp(t, self.t, self.x)), float(np.interp(t, self.t, self.y)),
                float(np.interp(t, self.t, self.yaw)))


def compose(a, b):
    """자세 a 뒤에 b를 잇는다(둘 다 x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def ext_to(yaw, u):
    """참 yaw에서 몸 발자국이 u 쪽으로 나온 길이."""
    c, s = math.cos(yaw), math.sin(yaw)
    return max((c * px - s * py) * u[0] + (s * px + c * py) * u[1] for px, py in A.FOOTPRINT)


def nearest(poly, p):
    """꺾은선에서 p에 가장 가까운 점과 그 점부터 끝까지 남은 길이."""
    best, s0 = None, 0.0
    total = sum(math.dist(a, b) for a, b in zip(poly, poly[1:]))
    for a, b in zip(poly, poly[1:]):
        L = math.dist(a, b)
        u = 0.0 if L < 1e-9 else max(0.0, min(1.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / L ** 2))
        q = (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))
        d = math.dist(p, q)
        if best is None or d < best[0]:
            best = (d, q, total - (s0 + u * L))
        s0 += L
    return best[1], best[2]


def shift_to(m, est, ref, to):
    """FollowWall이 몸 자리의 경로를 옮긴 양의 to 쪽 성분: applied_shift x 끝 감쇠 무게 x 벽 법선(to 쪽)."""
    if m.applied_shift == 0.0:
        return 0.0
    ex, ey = m.line_end.x - m.line_start.x, m.line_end.y - m.line_start.y
    L2 = ex * ex + ey * ey
    if L2 < 1e-12:
        return 0.0
    u = -(m.line_start.x * ex + m.line_start.y * ey) / L2
    fx, fy = m.line_start.x + u * ex, m.line_start.y + u * ey   # 몸 중심에서 직선에 내린 수선의 발
    n = math.hypot(fx, fy)
    if n < 1e-9:
        return 0.0
    c, s = math.cos(est[2]), math.sin(est[2])
    toward = ((c * fx - s * fy) * to[0] + (s * fx + c * fy) * to[1]) / n
    _, left = nearest(ref, (est[0], est[1]))
    return m.applied_shift * min(1.0, left / TAPER) * toward


def tf_map_odom(bag):
    """bag의 tf에서 map -> odom 변환 열(기록 시각, x, y, yaw). 없으면 빈 목록."""
    out = []
    for topic in ("/pode3/tf", "/tf"):
        for t, m in bag.get(topic, []):
            for tr in m.transforms:
                if tr.header.frame_id.strip("/").endswith("map") and tr.child_frame_id.strip("/").endswith("odom"):
                    q = tr.transform.rotation
                    out.append((t, tr.transform.translation.x, tr.transform.translation.y, A.yaw_of(q)))
        if out:
            break
    return out


def split(run: Path, leg: str = "edge 2", side: str = "E") -> dict:
    u, wall_at = WALLS[side]
    proj = lambda p: p[0] * u[0] + p[1] * u[1]  # noqa: E731
    rec = C.records(run)
    topics = ["/central/events", "/pode3/FollowWall/state", "/pode3/sim/truth", "/pode3/amcl_pose",
              "/pode3/odom", "/pode3/tf", "/tf"]
    bag = A.read_bag(run / "bag", topics)
    truth_raw = bag["/pode3/sim/truth"]
    res = {"run": run.name, "leg": leg, "wall": side, "truth_n": len(truth_raw)}
    if not truth_raw or not bag["/pode3/odom"] or not bag["/pode3/amcl_pose"]:
        res["error"] = "truth, odom or amcl_pose missing"
        return res
    # 기록 시각 -> 시뮬 시각: 실시간 비가 1이 아니라 차가 판 안에서 벌어지므로 참 자세 표본으로 보간한다
    rec_t = np.array([t for t, _ in truth_raw])
    sim_t = np.array([stamp(m) for _, m in truth_raw])
    to_sim = lambda t: float(np.interp(t, rec_t, sim_t))  # noqa: E731
    pose = lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, A.yaw_of(m.pose.pose.orientation))  # noqa: E731
    truth = Track([(stamp(m), *pose(m)) for _, m in truth_raw])
    odom = Track([(stamp(m), *pose(m)) for _, m in bag["/pode3/odom"]])
    amcl = [(t, stamp(m), pose(m)) for t, m in bag["/pode3/amcl_pose"]]   # 기록 시각, header 시각, 자세
    amcl_rec = np.array([a[0] for a in amcl])
    fw = [(stamp(m), m) for _, m in bag["/pode3/FollowWall/state"]]
    fw_t = np.array([a[0] for a in fw])
    tf_mo = tf_map_odom(bag)
    tf_t = np.array([a[0] for a in tf_mo])

    # 다리 구간(시뮬 시간)과 edge 2 경로
    clean = [(to_sim(t), m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    legs = []
    for i, (t, m) in enumerate(clean):
        if m.code != "CLEAN_SENT":
            continue
        end = next((t2 for t2, m2 in clean[i + 1:] if m2.code in A.LEG_ENDS), t + 600)
        legs.append((m.detail.split(" ")[0], " ".join(m.detail.split(" ")[:2]), t, end))
    edge_legs = [lg for lg in legs if lg[0] == "edge"]
    paths = C.edge_paths(rec)
    rows, tf_diff = [], []
    for i, (_, name, a, b) in enumerate(edge_legs):
        if name != leg or i >= len(paths):
            continue
        target, path = paths[i]
        ref = rounded(path, TURN_R)
        for t_rec, m in truth_raw:
            ts = stamp(m)
            if not a <= ts <= b:
                continue
            x, y, yaw = pose(m)
            gap, wall = A.wall_gap(x, y, yaw)
            along = yaw if wall in ("S", "N") else yaw - math.pi / 2
            if not (A.centre_wall(x, y) < 0.12 and abs(math.sin(along)) < math.sin(math.radians(15))):
                continue
            if wall != side:
                continue
            k = int(np.searchsorted(amcl_rec, t_rec, side="right")) - 1
            if k < 0:
                continue
            _, tk, pa = amcl[k]
            t_mo = compose(pa, inverse(odom.at(tk)))
            est = compose(t_mo, odom.at(ts))
            tr_k = truth.at(tk)
            q, _ = nearest(ref, (x, y))
            ext = ext_to(yaw, u)
            g0 = wall_at - proj(q) - HALF
            e = proj((x, y)) - proj(q)
            a_ = proj(tr_k) - proj(pa)
            o_ = (proj((x, y)) - proj(est)) - a_
            j = int(np.searchsorted(fw_t, ts, side="right")) - 1
            fresh = j >= 0 and ts - fw_t[j] < FW_AGE
            s_ = shift_to(fw[j][1], est, ref, u) if fresh else 0.0
            s_raw = fw[j][1].applied_shift if fresh else 0.0
            seen = bool(fw[j][1].wall_seen) if fresh else None
            r_ = (proj(est) - proj(q)) - s_
            y_ = ext - HALF
            gap_e = wall_at - proj((x, y)) - ext
            rows.append({"t": round(ts, 2), "x": round(x, 4), "y": round(y, 4), "yaw_deg": round(math.degrees(yaw), 1),
                         "gap": gap_e, "gap_analyze": gap, "G0": g0, "E": e, "A": a_, "O": o_, "S": s_, "R": r_,
                         "Y": y_, "S_raw": s_raw, "amcl_age": ts - tk, "wall_seen": seen,
                         "yaw_true_minus_est_deg": math.degrees(math.remainder(yaw - est[2], 2 * math.pi)),
                         "target": target})
            if len(tf_mo):
                n = int(np.searchsorted(tf_t, t_rec, side="right")) - 1
                if n >= 0:
                    tf_diff.append((abs(tf_mo[n][1] - t_mo[0]), abs(tf_mo[n][2] - t_mo[1]),
                                    abs(math.remainder(tf_mo[n][3] - t_mo[2], 2 * math.pi))))
    res["n"] = len(rows)
    if not rows:
        return res
    mm = lambda v: round(v * 1000, 1)  # noqa: E731
    keys = ("gap", "G0", "E", "A", "O", "S", "R", "Y", "S_raw")
    low = min(rows, key=lambda r: r["gap"])
    res.update({
        "x_range": [min(r["x"] for r in rows), max(r["x"] for r in rows)],
        "y_range": [min(r["y"] for r in rows), max(r["y"] for r in rows)],
        "t_range": [rows[0]["t"], rows[-1]["t"]],
        "n_lt_20mm": sum(r["gap"] < LOW for r in rows),
        "gap_min_mm": mm(low["gap"]),
        "mean_mm": {k: mm(statistics.fmean(r[k] for r in rows)) for k in keys},
        "at_min_mm": {k: mm(low[k]) for k in keys},
        "at_min": {k: low[k] for k in ("t", "x", "y", "yaw_deg", "wall_seen")},
        "at_low_n": sum(r["gap"] < LOW for r in rows),
        "low_mean_mm": ({k: mm(statistics.fmean(r[k] for r in rows if r["gap"] < LOW)) for k in keys}
                        if any(r["gap"] < LOW for r in rows) else None),
        "at_min_amcl_age_s": round(low["amcl_age"], 2),
        "at_min_yaw_true_minus_est_deg": round(low["yaw_true_minus_est_deg"], 2),
        "max_abs_mm": {k: mm(max(abs(r[k]) for r in rows)) for k in ("E", "A", "O", "S", "R", "Y")},
        "identity_err_max_mm": mm(max(abs(r["gap"] - (r["G0"] - r["A"] - r["O"] - r["S"] - r["R"] - r["Y"])) for r in rows)),
        "gap_vs_analyze_max_mm": mm(max(abs(r["gap"] - r["gap_analyze"]) for r in rows)),
        "amcl_age_s": [round(min(r["amcl_age"] for r in rows), 2), round(max(r["amcl_age"] for r in rows), 2)],
        "amcl_updates_in_stub": len({round(r["t"] - r["amcl_age"], 3) for r in rows}),
        "wall_seen_n": sum(bool(r["wall_seen"]) for r in rows),
        "samples": [{k: (mm(r[k]) if k in keys else r[k]) for k in ("t", "x", "y", "yaw_deg", *keys)} for r in rows],
    })
    if tf_diff:
        res["tf_map_odom_vs_built_max"] = {"x_mm": mm(max(d[0] for d in tf_diff)), "y_mm": mm(max(d[1] for d in tf_diff)),
                                           "yaw_deg": round(math.degrees(max(d[2] for d in tf_diff)), 3),
                                           "n": len(tf_diff)}
    else:
        res["tf_map_odom_vs_built_max"] = None
    return res


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--leg", default="edge 2")
    ap.add_argument("--wall", default="E", choices=sorted(WALLS))
    ap.add_argument("runs", nargs="+")
    args = ap.parse_args()
    for p in args.runs:
        print(json.dumps(split(Path(p), args.leg, args.wall), ensure_ascii=False))
