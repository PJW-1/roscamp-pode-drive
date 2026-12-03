"""구간을 출발 · 가운데(전진 · 재개입 · 멈춤) · 끝 들어가기로 나눠 controller · 방향별로 견준다(판정 밖 기록).
  source /opt/ros/jazzy/setup.bash
  python3 phase_split.py --bag <bag 폴더> --legs <real_legs.py가 낸 legs.csv> [--ns /pode2] --out-dir <폴더>
- 구간 창: legs.csv의 t0 ~ t1(goal을 받은 때 ~ 끝 상태, bag 수신 시각).
- 출발: t0 ~ 시작 자리에서 DEP_M 이상 벗어난 첫 때. 그 안에서 제자리 회전(|w| ≥ W_ROT) · 가만히(둘 다 아래)를 나눈다.
- 끝 들어가기: 출발 뒤 goal까지 거리가 END_M 이하가 된 첫 때 ~ t1. 그 안에서도 회전 · 가만히 · 움직임을 나눈다.
- 가운데: 출발 끝 ~ 끝 들어가기 시작. 표본마다 |v| < V_STOP이고 |w| ≥ W_ROT면 재개입(제자리 회전),
  |v| < V_STOP이고 |w| < W_ROT면 멈춤, 그 밖은 전진.
- 자세는 tf map→odom ∘ odom(bagio.Poses), 속도는 odom twist. 문턱은 결과를 보기 전에 정했다.
"""
import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "2026-12-02" / "mppi_pi4_real" / "analysis"))

DEP_M = 0.03
END_M = 0.10
V_STOP = 0.03
W_ROT = 0.2
COLS = ["idx", "controller", "leg", "total_s", "dep_s", "dep_rot_s", "dep_idle_s", "dep_dyaw",
        "mid_s", "mid_fwd_s", "mid_rot_s", "mid_stop_s", "mid_len_m", "mid_fwd_v",
        "end_s", "end_rot_s", "end_idle_s", "end_move_s", "end_dyaw"]


def split(t, v, w, d_start, d_goal, yaw):
    """표본 열(시각 오름차순)을 세 토막으로 나눠 시간을 낸다. 표본 사이 시간은 앞 표본의 분류에 넣는다."""
    n = len(t)
    i_dep = next((i for i in range(n) if d_start[i] >= DEP_M), n - 1)
    i_end = next((i for i in range(i_dep, n) if d_goal[i] <= END_M), n - 1)
    out = dict.fromkeys(COLS[3:], 0.0)
    out["total_s"] = t[-1] - t[0]
    out["dep_s"] = t[i_dep] - t[0]
    out["mid_s"] = t[i_end] - t[i_dep]
    out["end_s"] = t[-1] - t[i_end]
    out["dep_dyaw"] = abs(yaw[i_dep] - yaw[0])
    out["end_dyaw"] = abs(yaw[-1] - yaw[i_end])
    length = 0.0
    for i in range(n - 1):
        dt = t[i + 1] - t[i]
        slow, turn = abs(v[i]) < V_STOP, abs(w[i]) >= W_ROT
        if i < i_dep:
            out["dep_rot_s" if turn else "dep_idle_s"] += dt if (turn or slow) else 0.0
        elif i < i_end:
            key = "mid_rot_s" if slow and turn else "mid_stop_s" if slow else "mid_fwd_s"
            out[key] += dt
            if key == "mid_fwd_s":
                length += abs(v[i]) * dt
        else:
            out["end_rot_s" if slow and turn else "end_idle_s" if slow else "end_move_s"] += dt
    out["mid_len_m"] = length
    out["mid_fwd_v"] = length / out["mid_fwd_s"] if out["mid_fwd_s"] > 0 else 0.0
    return out


def summarize(rows):
    """controller · 방향별 평균. rows는 split 결과에 controller · leg를 붙인 dict 목록."""
    out = []
    for key in sorted({(r["controller"], r["leg"]) for r in rows}):
        part = [r for r in rows if (r["controller"], r["leg"]) == key]
        line = {"controller": key[0], "leg": key[1], "n": len(part)}
        for col in COLS[3:]:
            line[col] = statistics.mean(r[col] for r in part)
        out.append(line)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--legs", required=True)
    ap.add_argument("--ns", default="/pode2")
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    import bagio
    import numpy as np
    bag = bagio.read_path(Path(a.bag), {f"{a.ns}/odom", f"{a.ns}/tf"})
    poses = bagio.Poses(bag, ns=a.ns)
    rows = []
    for leg in csv.DictReader(open(a.legs)):
        if leg.get("counted", "1") != "1" or not leg.get("t0"):
            continue
        t0, t1 = float(leg["t0"]), float(leg["t1"])
        gx, gy = float(leg["goal_x"]), float(leg["goal_y"])
        ts = [float(x) for x in poses.ot[(poses.ot >= t0) & (poses.ot <= t1)]]
        if len(ts) < 3:
            continue
        v = [float(np.interp(x, poses.ot, poses.ov)) for x in ts]
        w = [float(np.interp(x, poses.ot, poses.ow)) for x in ts]
        mp = [poses.map_pose(x) for x in ts]
        op = [poses.odom_pose(x) for x in ts]
        d_start = [math.hypot(p[0] - op[0][0], p[1] - op[0][1]) for p in op]
        d_goal = [math.hypot(p[0] - gx, p[1] - gy) for p in mp]
        row = split(ts, v, w, d_start, d_goal, [p[2] for p in op])
        rows.append({"idx": leg["idx"], "controller": leg["controller"], "leg": leg["leg"], **row})
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "phases.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=COLS, lineterminator="\n")
        wr.writeheader()
        wr.writerows({k: (f"{x:.3f}" if isinstance(x, float) else x) for k, x in r.items()} for r in rows)
    summary = summarize(rows)
    with open(out / "phases_mean.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=["controller", "leg", "n"] + COLS[3:], lineterminator="\n")
        wr.writeheader()
        wr.writerows({k: (f"{x:.3f}" if isinstance(x, float) else x) for k, x in r.items()} for r in summary)
    for r in summary:
        print(r["controller"], r["leg"], "n", r["n"], " ".join(f"{k}={r[k]:.2f}" for k in COLS[3:]))


if __name__ == "__main__":
    main()
