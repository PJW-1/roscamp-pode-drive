"""기준 3 재현 표본 뽑기. python3 extract.py <out_dir> <묶음이름=판폴더>...

cause.py의 c3와 같은 표본(줄 다리, 참 자세 몸 중심–바깥 벽 > 0.2 m, applied_shift ≠ 0)과,
고칠 방법 후보가 가장자리 보정을 얼마나 막을지 보려고 가장자리 다리의 applied_shift ≠ 0 표본을 뽑는다.
표본마다 자세 셋(ctrl, amcl, truth)을 repro 입력(samples.csv)으로, 기록 값을 meta.csv로 쓴다.
- ctrl: 표본 시각 바로 앞 /pode3/amcl_pose에, 그 시각부터 표본 시각까지 참 자세가 움직인 양을 더한 것
  (플러그인이 쓰는 TF 자세 map→odom→base의 근사, header 시각 기준)
- amcl: 표본 bag 시각 바로 앞 /pode3/amcl_pose 그대로(cause.py와 같은 고르기)
- truth: cause.py와 같은 참 자세
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cleaner_fix_gz2"))
import cause as C  # noqa: E402
A = C.A

LIDAR_X = -0.017  # base_footprint → rplidar_link x(pinky.urdf.xacro rplidar_mount -0.017, base_link 0), yaw pi


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def compose(a, b):
    """a ⊕ b (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], 2 * math.pi))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def truth_at(ts, tx, ty, tyaw, t):
    k = int(np.searchsorted(ts, t))
    k = min(max(k, 1), len(ts) - 1)
    t0, t1 = ts[k - 1], ts[k]
    w = 0.0 if t1 <= t0 else min(max((t - t0) / (t1 - t0), 0.0), 1.0)
    dyaw = math.remainder(tyaw[k] - tyaw[k - 1], 2 * math.pi)
    return (tx[k - 1] + w * (tx[k] - tx[k - 1]), ty[k - 1] + w * (ty[k] - ty[k - 1]), tyaw[k - 1] + w * dyaw)


def pose_of(m):
    p = m.pose.pose
    return (p.position.x, p.position.y, A.yaw_of(p.orientation))


def run_one(batch, run: Path, sw, mw):
    topics = ["/central/events", "/pode3/FollowWall/state", "/pode3/sim/truth", "/pode3/amcl_pose"]
    bag = A.read_bag(run / "bag", topics)
    fw = bag["/pode3/FollowWall/state"]
    if not fw:
        return {"batch": batch, "run": run.name, "fw": 0}
    tmsg = bag["/pode3/sim/truth"]
    truth = [(t, m.pose.pose.position.x, m.pose.pose.position.y, A.yaw_of(m.pose.pose.orientation)) for t, m in tmsg]
    tt = np.array([a[0] for a in truth])
    # header 시각의 참 자세(움직인 양 계산용)
    hs = np.array([stamp(m.header) for _, m in tmsg])
    order = np.argsort(hs)
    hs = hs[order]
    hx = np.array([truth[i][1] for i in order])
    hy = np.array([truth[i][2] for i in order])
    hyaw = np.unwrap(np.array([truth[i][3] for i in order]))
    amcl = bag["/pode3/amcl_pose"]
    at = np.array([t for t, _ in amcl])
    ah = np.array([stamp(m.header) for _, m in amcl])
    # cause.main과 같은 다리
    clean = [(t, m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    legs = []
    for i, (t, m) in enumerate(clean):
        if m.code != "CLEAN_SENT":
            continue
        end = next((t2 for t2, m2 in clean[i + 1:] if m2.code in A.LEG_ENDS), t + 600)
        legs.append((m.detail.split(" ")[0], " ".join(m.detail.split(" ")[:2]), t, end))
    ref = C.c3(legs, truth, fw, amcl)
    n_line = 0
    count = {"line": 0, "edge": 0}
    for kind, name, a, b in legs:
        for t, m in A.within(fw, a, b):
            k = int(np.searchsorted(tt, t)) - 1
            if k < 0:
                continue
            _, x, y, yaw = truth[k]
            if kind == "line":
                if A.centre_wall(x, y) <= 0.2:
                    continue
                n_line += 1
            elif kind != "edge":
                continue
            if abs(m.applied_shift) <= 1e-6:
                continue
            idx = count[kind]
            count[kind] += 1
            ts = stamp(m.header)
            j = int(np.searchsorted(at, t)) - 1
            amcl_raw = pose_of(amcl[j][1]) if j >= 0 else None
            # ctrl: 표본 header 시각 바로 앞 AMCL(header 시각)
            jh = int(np.searchsorted(ah, ts, side="right")) - 1
            ctrl = None
            if jh >= 0:
                ta = ah[jh]
                pa = pose_of(amcl[jh][1])
                move = compose(inverse(truth_at(hs, hx, hy, hyaw, ta)), truth_at(hs, hx, hy, hyaw, ts))
                ctrl = compose(pa, move)
            key = f"{batch}|{run.name}|{kind}|{idx}"
            mw.writerow({"key": key, "batch": batch, "run": run.name, "kind": kind, "leg": name,
                         "t": round(t - truth[0][0], 3), "header_t": round(ts, 3),
                         "amcl_age": None if jh < 0 else round(ts - ah[jh], 3),
                         "truth_x": x, "truth_y": y, "truth_yaw": yaw, "centre_wall": A.centre_wall(x, y),
                         "side": m.side, "rec_exp": m.expected_dist, "rec_meas": m.measured_dist,
                         "rec_err": m.error, "rec_angle": m.angle_diff, "shift": m.applied_shift,
                         "fit_points": m.fit_points, "ls_x": m.line_start.x, "ls_y": m.line_start.y,
                         "le_x": m.line_end.x, "le_y": m.line_end.y})
            for var, p in (("ctrl", ctrl), ("amcl", amcl_raw), ("truth", (x, y, yaw))):
                if p is None:
                    continue
                sw.writerow([f"{key}|{var}", p[0], p[1], p[2], m.side, m.line_start.x, m.line_start.y,
                             m.line_end.x, m.line_end.y, LIDAR_X])
    return {"batch": batch, "run": run.name, "fw": len(fw), "line_far": n_line, "line_nz": count["line"],
            "edge_nz": count["edge"], "cause_c3_samples": ref["samples"], "cause_c3_nonzero": ref["nonzero"]}


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    meta_cols = ["key", "batch", "run", "kind", "leg", "t", "header_t", "amcl_age", "truth_x", "truth_y",
                 "truth_yaw", "centre_wall", "side", "rec_exp", "rec_meas", "rec_err", "rec_angle", "shift",
                 "fit_points", "ls_x", "ls_y", "le_x", "le_y"]
    with open(out / "samples.csv", "w", newline="") as sf, open(out / "meta.csv", "w", newline="") as mf:
        sw = csv.writer(sf)
        sw.writerow(["key", "x", "y", "yaw", "side", "ls_x", "ls_y", "le_x", "le_y", "lidar_x"])
        mw = csv.DictWriter(mf, meta_cols)
        mw.writeheader()
        for arg in sys.argv[2:]:
            batch, path = arg.split("=", 1)
            print(run_one(batch, Path(path), sw, mw), flush=True)


if __name__ == "__main__":
    main()
