"""G 실물 판 구간 나누기: 판 bag의 navigate_to_pose goal 상태로 구간 창을 찾고 구간 기록(legs_<TAG>.csv)의
controller를 붙여 controller별 값과 창 csv를 낸다(docs/mppi_delay_comp_real_plan_2026-12-03.md 3절).
  source /opt/ros/jazzy/setup.bash
  python3 real_legs.py --bag <bag 폴더> --legs <legs_TAG.csv> [--ns /pode2] [--log <launch 로그>] --out-dir <폴더>
- 구간 창: goal이 처음 ACCEPTED · EXECUTING으로 보인 bag 시각 ~ 처음 끝 상태(SUCCEEDED · CANCELED · ABORTED)로 보인 시각.
  goal 순서와 구간 기록 줄 순서가 같다고 본다. 수가 다르면 멈춘다.
- 고른 controller 확인: 창 안 <controller>/compute_ms 수. 고른 MPPI만 0보다 크고, RPP면 둘 다 0이어야 한다.
- 제자리 회전: 12-02 motion.py와 같은 0.5 s odom 칸 분류(창 시작부터)의 rotate 칸 시간.
- 재개입 · 10 s 넘는 멈춤: tools/nav_bench/shim_metrics.py의 leg_shim · stall_far(시뮬 판정과 같은 정의).
  자세는 tf map→odom ∘ odom(bagio.Poses). MPPI가 아닌 구간의 재개입은 None이다(시뮬과 같다).
- 주기 놓침: launch 로그의 "Control loop missed its desired rate" 줄을 그 줄 시각(로봇 시계)으로 창에 넣어 센다.
- 시각은 모두 bag 수신 시각(로봇 시계)이다. A↔B 시간은 12-02처럼 구간 기록의 CLI 시간(cli_s)이다.
"""
import argparse
import csv
import json
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ANALYSIS = HERE.parents[2] / "2026-12-02" / "mppi_pi4_real" / "analysis"
NAV_BENCH = HERE.parents[3] / "tools" / "nav_bench"
sys.path.insert(0, str(ANALYSIS))
sys.path.insert(0, str(NAV_BENCH))
import shim_metrics as sm  # noqa: E402

MPPI_CTLS = ("FollowPathMPPI", "FollowPathMPPI_G")
STARTED, ENDED = (1, 2), (4, 5, 6)
CELL = 0.5
STALL_WINDOW_S, STALL_MOVE_M, STALL_S = 10.0, 0.05, 10.0  # nav_bench scenarios.yaml · b6_analyze와 같다
MISSED = re.compile(r"\[(\d+\.\d+)\].*Control loop missed its desired rate")


# ---- 구간 창 ----
def goal_windows(msgs):
    """[(bag 시각, GoalStatusArray)] -> [(t0, t1, 끝 상태)] 시작 순서. 끝이 없으면 (t0, None, None)."""
    seen = {}
    for t, arr in msgs:
        for s in arr.status_list:
            key = bytes(s.goal_info.goal_id.uuid)
            if s.status in STARTED and key not in seen:
                seen[key] = [t, None, None]
            elif s.status in ENDED:
                rec = seen.setdefault(key, [t, None, None])
                if rec[1] is None:
                    rec[1], rec[2] = t, s.status
    return sorted(tuple(v) for v in seen.values())


def attach(rows, windows):
    if len(rows) != len(windows):
        raise ValueError(f"{len(rows)} legs in the legs file but {len(windows)} goals in the bag")
    return [{**r, "t0": w[0], "t1": w[1], "goal_status": w[2]} for r, w in zip(rows, windows)]


def selection_ok(ctl, counts):
    return all((counts.get(c, 0) > 0) == (c == ctl) for c in MPPI_CTLS)


def missed_counts(log_text, windows):
    ts = [float(m.group(1)) for m in MISSED.finditer(log_text)]
    return [sum(a <= t <= b for t in ts) for a, b in windows]


def rotate_seconds(odom, t0, t1):
    """odom [(t, v, w)]. 12-02 motion.py와 같은 칸 분류에서 rotate 칸 시간."""
    cells = {}
    for t, v, w in odom:
        if t0 <= t <= t1:
            cells.setdefault(int((t - t0) / CELL), []).append((v, w))
    rot = 0
    for k in range(int((t1 - t0) / CELL) + 1):
        vals = cells.get(k)
        if not vals:
            continue
        v = sum(a for a, _ in vals) / len(vals)
        w = sum(abs(b) for _, b in vals) / len(vals)
        rot += v <= 0.03 and w > 0.15
    return rot * CELL


def _mean(vals):
    vals = [v for v in vals if v is not None]
    return statistics.fmean(vals) if vals else None


def summary(legs):
    out = {}
    for r in legs:
        if r["counted"] != "1":
            continue
        out.setdefault(r["controller"], []).append(r)
    res = {}
    for ctl, rows in out.items():
        cli = [float(r["cli_s"]) for r in rows]
        res[ctl] = {
            "n": len(rows), "succeeded": sum(r["status"] == "SUCCEEDED" for r in rows),
            "cli_s_mean": _mean(cli), "cli_s_sd": statistics.stdev(cli) if len(cli) > 1 else None,
            "rot_odom_s_sum": sum(r["rot_odom_s"] for r in rows),
            "rot_odom_s_mean": _mean([r["rot_odom_s"] for r in rows]),
            "mid_reint_cmd_s_mean": _mean([r["mid_reint_cmd_s"] for r in rows]),
            "stall_over_10s": sum((r["stall_far_s"] or 0) > STALL_S for r in rows),
            "missed": sum(r["missed"] for r in rows),
            "selection_bad": sum(not r["selection_ok"] for r in rows)}
    return res


# ---- bag에서 구간 값 ----
def leg_values(leg, bag, poses, ns):
    t0, t1 = leg["t0"], leg["t1"]
    counts = {c: sum(t0 <= t <= t1 for t, _ in bag[f"{ns}/{c}/compute_ms"]) for c in MPPI_CTLS}
    odom = [(t, m.twist.twist.linear.x, m.twist.twist.angular.z) for t, m in bag[f"{ns}/odom"]]
    truth = [(t, *poses.map_pose(t)) for t, _, _ in odom if t0 <= t <= t1]
    goal = (float(leg["goal_x"]), float(leg["goal_y"]))
    rec = {"controller": leg["controller"],
           "compute": [(t, c) for c in MPPI_CTLS for t, _ in bag[f"{ns}/{c}/compute_ms"]],
           "truth": truth,
           "cmd": [(t, m.linear.x, m.angular.z) for t, m in bag[f"{ns}/cmd_vel"]],
           "kept": [(t, [(p.pose.position.x, p.pose.position.y) for p in m.poses])
                    for t, m in bag[f"{ns}/plan_kept"] if m.poses]}
    shim = sm.leg_shim(rec, goal, t0, t1)
    _, stall_s = sm.stall_far(truth, goal, STALL_WINDOW_S, STALL_MOVE_M)
    return {"compute_n_l1": counts[MPPI_CTLS[0]], "compute_n_g": counts[MPPI_CTLS[1]],
            "selection_ok": selection_ok(leg["controller"], counts),
            "rot_odom_s": rotate_seconds(odom, t0, t1),
            "mid_reint_cmd_s": shim["mid_reint_cmd_s"], "mid_reint_n": shim["mid_reint_n"],
            "stall_far_s": stall_s}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--legs", required=True, type=Path)
    ap.add_argument("--ns", default="/pode2")
    ap.add_argument("--log", type=Path)
    ap.add_argument("--out-dir", required=True, type=Path)
    a = ap.parse_args(argv)
    from bagio import Poses, read_path

    ns = a.ns.rstrip("/")
    want = {f"{ns}/navigate_to_pose/_action/status", f"{ns}/odom", f"{ns}/cmd_vel", f"{ns}/plan_kept",
            f"{ns}/tf", *(f"{ns}/{c}/compute_ms" for c in MPPI_CTLS)}
    bag = read_path(a.bag, want)
    rows = list(csv.DictReader(a.legs.open(encoding="utf-8")))
    legs = attach(rows, goal_windows(bag[f"{ns}/navigate_to_pose/_action/status"]))
    if any(leg["t1"] is None for leg in legs):
        raise SystemExit("a goal in the bag has no end status (bag stopped early?)")
    poses = Poses(bag, ns)
    for leg in legs:
        leg.update(leg_values(leg, bag, poses, ns))
    text = a.log.read_text(encoding="utf-8", errors="replace") if a.log else ""
    for leg, n in zip(legs, missed_counts(text, [(x["t0"], x["t1"]) for x in legs])):
        leg["missed"] = n
    a.out_dir.mkdir(parents=True, exist_ok=True)
    keys = list(legs[0])
    with (a.out_dir / "legs.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(legs)
    for ctl in sorted({x["controller"] for x in legs if x["counted"] == "1"}):
        with (a.out_dir / f"windows_{ctl}.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t0", "t1"])
            w.writerows((x["t0"], x["t1"]) for x in legs if x["counted"] == "1" and x["controller"] == ctl)
    res = summary(legs)
    (a.out_dir / "summary.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    json.dump(res, sys.stdout, ensure_ascii=False, indent=1)
    print()
    bad = [x["idx"] for x in legs if not x["selection_ok"]]
    if bad:
        print(f"고른 controller와 계산 기록이 맞지 않는 구간: {bad}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
