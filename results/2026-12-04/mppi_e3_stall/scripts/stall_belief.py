"""멈춘 동안 로봇이 믿은 자세(map→odom ∘ odom)와 참값(sim/truth)을 bag에서 견준다(기록용).
  (ROS 환경) python3 stall_belief.py --table <stall_table json> --root <원자료 sim> --cells S_oe3 G_oe3
- 멈춤 창 = stall_table의 still_start_s ~ + still_s(구간 시작 시각 기준, 시뮬 시각).
- 믿은 자세로 목표까지 거리 · 몸 기준 목표 방향 · 목표 틀 옆 오프셋을 다시 잰다(MPPI critic이 보는 값).
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def read(bag, windows):
    """windows [(t0, t1)] 안의 map→odom, odom, truth, plan 끝 방향."""
    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id="mcap"), ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(StorageFilter(topics=["/pode1/tf", "/pode1/odom", "/pode1/sim/truth", "/pode1/plan"]))
    lo, hi = min(w[0] for w in windows) - 2.0, max(w[1] for w in windows) + 1.0
    mo, od, tr, pl = [], [], [], []
    while r.has_next():
        tp, data, _ = r.read_next()
        m = deserialize_message(data, get_message(types[tp]))
        if tp == "/pode1/tf":
            for t in m.transforms:
                st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
                if lo <= st <= hi and t.header.frame_id.endswith("map") and t.child_frame_id.endswith("odom"):
                    mo.append((st, t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation)))
            continue
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not lo <= st <= hi:
            continue
        if tp == "/pode1/plan":
            p = m.poses
            pl.append((st, p[-1].pose.position.x, p[-1].pose.position.y, yaw(p[-1].pose.orientation),
                       sum(1 for q in p[:-1] if abs(yaw(q.pose.orientation)) > 1e-6), len(p)))
        else:
            q = m.pose.pose
            (od if tp == "/pode1/odom" else tr).append((st, q.position.x, q.position.y, yaw(q.orientation)))
    return mo, od, tr, pl


def at(seq, t):
    ts = [s[0] for s in seq]
    k = max(0, bisect.bisect_right(ts, t) - 1)
    return seq[k]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--table", required=True)
    ap.add_argument("--root", required=True)
    ap.add_argument("--cells", nargs="+", required=True)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    rows = [r for r in json.loads(Path(a.table).read_text()) if r["stall"] and r["cell"] in a.cells]
    out = []
    for cell in a.cells:
        rs = [r for r in rows if r["cell"] == cell]
        if not rs:
            continue
        wins = [(r["t_start"] + r["still_start_s"], r["t_start"] + r["still_start_s"] + r["still_s"]) for r in rs]
        scen = rs[0]["scenario"]
        mo, od, tr, pl = read(str(Path(a.root) / cell / scen / "bag"), wins)
        for r, (t0, t1) in zip(rs, wins):
            gx, gy, gth = r["goal_xyyaw"]
            samp = []
            t = t0
            while t <= t1:
                m, o, q = at(mo, t), at(od, t), at(tr, t)
                c, s = math.cos(m[3]), math.sin(m[3])
                bx, by, bth = m[1] + c * o[1] - s * o[2], m[2] + s * o[1] + c * o[2], wrap(m[3] + o[3])
                samp.append((bx, by, bth, q[1], q[2], q[3]))
                t += 0.5
            n = len(samp)
            bx, by = sum(s[0] for s in samp) / n, sum(s[1] for s in samp) / n
            bth = math.atan2(sum(math.sin(s[2]) for s in samp), sum(math.cos(s[2]) for s in samp))
            err = [math.hypot(s[0] - s[3], s[1] - s[4]) for s in samp]
            plans = [p for p in pl if t0 <= p[0] <= t1]
            row = {"cell": cell, "controller": r["controller"], "leg": r["leg"], "repeat": r["repeat"],
                   "belief_xyyaw": [round(bx, 4), round(by, 4), round(bth, 4)],
                   "belief_goal_m": round(math.hypot(gx - bx, gy - by), 3),
                   "belief_bearing_body": round(wrap(math.atan2(gy - by, gx - bx) - bth), 3),
                   "belief_yaw_err": round(wrap(bth - gth), 3),
                   "belief_lat_m": round(-math.sin(gth) * (bx - gx) + math.cos(gth) * (by - gy), 3),
                   "belief_along_m": round(math.cos(gth) * (gx - bx) + math.sin(gth) * (gy - by), 3),
                   "truth_goal_m": r["goal_m"], "belief_minus_truth_m_mean": round(sum(err) / n, 3),
                   "plans_in_window": len(plans),
                   "plan_end_xy_set": sorted({(round(p[1], 3), round(p[2], 3), round(p[3], 3)) for p in plans}),
                   "plan_mid_yaw_nonzero": sum(p[4] for p in plans), "plan_len_set": sorted({p[5] for p in plans})}
            out.append(row)
            print(json.dumps(row, ensure_ascii=False))
    if a.out:
        Path(a.out).write_text(json.dumps(out, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
