"""G(MPPI)가 넘겨받은 직후의 compute_ms를 넘김마다 정리하고 지나침 · 재개입과 짝짓는다. 실물 · 시뮬 bag 공용.
  source /opt/ros/jazzy/setup.bash
  python3 first_call.py --bag <bag 폴더> --tag <이름> --out-dir <폴더> [--ns /pode2] [--ctl FollowPathMPPI_G]
      [--log <launch 로그>] [--pose tf|amcl]
정의
- 넘겨받음(takeover): <ctl>/compute_ms 호출 간격이 0.15 s(shim_metrics.GAP_S)를 넘은 뒤의 첫 호출. bag의 첫 호출도 넣는다.
- 종류: start = 그 goal 구간 창(navigate_to_pose 상태) 안의 첫 넘겨받음, mid = 그 밖(구간 중간의 재개입 뒤).
- 넘김(handoff): handoff_classify.py와 같다(rot 조각 뒤 첫 v != 0 명령 시각 t_h). 넘겨받음과는 t_h - 0.15 s ~ t_h + 0.05 s 안의
  가장 가까운 첫 호출로 짝짓는다.
- 지나침 크기 · 꼴 · |odom w| · |명령 w| · 다음 재개입까지 시간: handoff_classify.analyze의 값 그대로.
- 재개입 s/구간: shim_metrics.leg_shim의 mid_reint_cmd_s. goal 좌표는 그 구간 창의 마지막 plan_kept 끝점으로 둔다.
- 시각은 모두 bag 수신 시각(초)이다.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ANALYSIS = HERE.parents[1] / "2026-12-02" / "mppi_pi4_real" / "analysis"
NAV_BENCH = HERE.parents[2] / "tools" / "nav_bench"
sys.path.insert(0, str(ANALYSIS))
sys.path.insert(0, str(NAV_BENCH))

GAP_S = 0.15
FIRST_S = 1.0
PAIR_BEFORE, PAIR_AFTER = 0.15, 0.05
N_PROFILE = 20
STARTED, ENDED = (1, 2), (4, 5, 6)
LOG_T = re.compile(r"\[(\d+\.\d+)\]")


def takeovers(ct: list[float]) -> list[int]:
    """호출 시각 목록에서 넘겨받음의 첫 호출 인덱스."""
    return [i for i in range(len(ct)) if i == 0 or ct[i] - ct[i - 1] > GAP_S]


def bursts(ct: list[float]) -> list[tuple[int, int]]:
    """넘겨받음마다 (첫 인덱스, 끝 인덱스 + 1)."""
    s = takeovers(ct)
    return list(zip(s, s[1:] + [len(ct)]))


def burst_values(ct, cv, i0, i1) -> dict:
    t0 = ct[i0]
    first = [(ct[i] - t0, cv[i], i - i0 + 1) for i in range(i0, i1) if ct[i] - t0 <= FIRST_S]
    rest = [cv[i] for i in range(i0, i1) if ct[i] - t0 > FIRST_S]
    tm, vm, km = max(first, key=lambda x: x[1])
    return {"n_calls": i1 - i0, "c1": cv[i0], "max_1s": vm, "max_1s_call": km, "max_1s_t": tm,
            "med_after_1s": statistics.median(rest) if rest else None,
            "max_after_1s": max(rest) if rest else None}


def kinds(t_first: list[float], windows: list[tuple]) -> list[tuple[str, int | None]]:
    """넘겨받음마다 (start|mid|outside, 구간 번호). 창은 (t0, t1) 시작 순서."""
    out, seen = [], set()
    for t in t_first:
        k = next((q for q, (a, b) in enumerate(windows) if a <= t <= (b if b is not None else float("inf"))), None)
        if k is None:
            out.append(("outside", None))
        elif k in seen:
            out.append(("mid", k))
        else:
            seen.add(k)
            out.append(("start", k))
    return out


def pair(t_first: list[float], t_h: float) -> int | None:
    """넘김 시각 t_h와 짝인 넘겨받음 인덱스(없으면 None)."""
    cand = [(abs(t - t_h), i) for i, t in enumerate(t_first) if t_h - PAIR_BEFORE <= t <= t_h + PAIR_AFTER]
    return min(cand)[1] if cand else None


def profile(ct, cv, bs) -> list[dict]:
    """넘겨받음 뒤 호출 순번(1 ~ N_PROFILE)마다 모은 값."""
    out = []
    for k in range(N_PROFILE):
        vals = [cv[i0 + k] for i0, i1 in bs if i0 + k < i1]
        if vals:
            s = sorted(vals)
            out.append({"call": k + 1, "n": len(s), "p50": statistics.median(s), "max": s[-1],
                        "over25": sum(v > 25 for v in s), "over40": sum(v > 40 for v in s)})
    return out


def split_rates(ct, cv, bs) -> dict:
    """첫 1 s 안 호출과 그 뒤 호출의 수 · 25 ms 초과 · 40 ms 초과."""
    a, b = [], []
    for i0, i1 in bs:
        for i in range(i0, i1):
            (a if ct[i] - ct[i0] <= FIRST_S else b).append(cv[i])

    def one(v):
        if not v:
            return {"n": 0}
        s = sorted(v)
        return {"n": len(s), "p50": statistics.median(s), "p95": s[max(0, -(-95 * len(s) // 100) - 1)], "max": s[-1],
                "over25": sum(x > 25 for x in s), "over40": sum(x > 40 for x in s)}
    return {"first_1s": one(a), "after_1s": one(b)}


def goal_windows(msgs) -> list[tuple]:
    seen = {}
    for t, arr in msgs:
        for s in arr.status_list:
            key = bytes(s.goal_info.goal_id.uuid)
            if s.status in STARTED and key not in seen:
                seen[key] = [t, None]
            elif s.status in ENDED:
                rec = seen.setdefault(key, [t, None])
                if rec[1] is None:
                    rec[1] = t
    return sorted(tuple(v) for v in seen.values())


def log_lines(text: str, t0: float, before: float, after: float) -> list[str]:
    out = []
    for ln in text.splitlines():
        m = LOG_T.search(ln)
        if m and t0 - before <= float(m.group(1)) <= t0 + after:
            out.append(ln)
    return out


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--out-dir", required=True, type=Path)
    ap.add_argument("--ns", default="/pode2")
    ap.add_argument("--ctl", default="FollowPathMPPI_G")
    ap.add_argument("--log", type=Path)
    ap.add_argument("--pose", choices=["tf", "amcl"], default="tf")
    a = ap.parse_args(argv)
    import handoff_classify as hc
    import shim_metrics as sm
    from bagio import Poses, read_path, topics_of

    ns = a.ns.rstrip("/")
    T = {k: f"{ns}/{v}" for k, v in {
        "c": f"{a.ctl}/compute_ms", "cmd": "cmd_vel", "odom": "odom", "kept": "plan_kept", "plan": "plan",
        "tf": "tf", "amcl": "amcl_pose", "st": "navigate_to_pose/_action/status"}.items()}
    have = topics_of(a.bag)
    want = {t for t in T.values() if t in have}
    bag = read_path(a.bag, want)
    comp = bag.get(T["c"], [])
    if not comp:
        raise SystemExit(f"오류: {a.bag}에 {T['c']} 메시지가 없다")
    ct, cv = [t for t, _ in comp], [float(m.data) for _, m in comp]
    bs = bursts(ct)
    t_first = [ct[i0] for i0, _ in bs]
    windows = goal_windows(bag.get(T["st"], []))
    kd = kinds(t_first, windows)
    cmd = []
    for t, m in bag[T["cmd"]]:
        tw = m.twist if hasattr(m, "twist") else m
        cmd.append((t, tw.linear.x, tw.angular.z))
    ct_cmd = [c[0] for c in cmd]
    plan_t = [t for t, _ in bag.get(T["plan"], [])]
    log_text = a.log.read_text(errors="replace") if a.log else ""

    # 넘김(handoff_classify 그대로)
    rows_h, summ_h = hc.analyze(a.bag, ns, T["cmd"], a.pose, T["tf"], T["kept"], None)
    by_take = {}
    for r in rows_h:
        k = pair(t_first, r["t_bag"])
        if k is not None:
            by_take.setdefault(k, r)

    out_rows = []
    for k, (i0, i1) in enumerate(bs):
        t0 = ct[i0]
        v = burst_values(ct, cv, i0, i1)
        q = bisect.bisect_left(ct_cmd, t0) - 1
        prev = cmd[q] if q >= 0 and t0 - cmd[q][0] <= GAP_S else None
        p = bisect.bisect_right(plan_t, t0) - 1
        h = by_take.get(k)
        row = {"tag": a.tag, "n": k + 1, "t_bag": t0, "t_rel": t0 - ct[0], "kind": kd[k][0],
               "leg": None if kd[k][1] is None else kd[k][1] + 1,
               "after_rot": int(prev is not None and hc.is_rot(prev[1], prev[2])),
               "since_plan_s": None if p < 0 else t0 - plan_t[p], **v,
               "calls_1_10": " ".join(f"{x:.1f}" for x in cv[i0:min(i1, i0 + 10)]),
               "handoff": int(h is not None)}
        for key in ("class", "w_odom_h", "w_cmd_h", "rot_dur", "overshoot_size", "e0", "t_next_rot"):
            row[key] = None if h is None else h[key]
        row["overshoot_deg"] = None if h is None else h["overshoot_size"] * 57.29577951308232
        row["log_near"] = len(log_lines(log_text, t0, 1.0, 1.0)) if log_text else None
        out_rows.append(row)

    # 구간마다 재개입(shim_metrics.leg_shim)
    legs = []
    if windows and T["tf"] in have:
        P = Poses(bag, ns=ns, tf_topic=T["tf"], source=a.pose)
        odom_t = [t for t, _ in bag[T["odom"]]]
        kept = [(t, [(p.pose.position.x, p.pose.position.y) for p in m.poses]) for t, m in bag[T["kept"]] if m.poses]
        for q, (w0, w1) in enumerate(windows):
            w1 = w1 if w1 is not None else ct_cmd[-1]
            inwin = [k for k in kept if w0 <= k[0] <= w1]
            if not inwin:
                continue
            goal = inwin[-1][1][-1]
            truth = [(t, *P.map_pose(t)) for t in odom_t if w0 <= t <= w1]
            rec = {"controller": a.ctl, "compute": [(t, a.ctl) for t in ct], "truth": truth, "cmd": cmd, "kept": kept}
            s = sm.leg_shim(rec, goal, w0, w1)
            mine = [r for r in out_rows if r["leg"] == q + 1]
            legs.append({"tag": a.tag, "leg": q + 1, "t0": w0, "t1": w1, "dur_s": w1 - w0,
                         "n_calls": sum(w0 <= t <= w1 for t in ct), "n_takeover": len(mine),
                         "max_1s_start": next((r["max_1s"] for r in mine if r["kind"] == "start"), None),
                         "mid_reint_cmd_s": s["mid_reint_cmd_s"], "mid_reint_n": s["mid_reint_n"],
                         "first_rot_s": s["first_rot_s"], "goal_rot_s": s["goal_rot_s"]})

    a.out_dir.mkdir(parents=True, exist_ok=True)

    def dump(name, rows):
        if not rows:
            return
        with open(a.out_dir / name, "w", newline="") as f:
            w = csv.writer(f)
            cols = list(rows[0].keys())
            w.writerow(cols)
            for r in rows:
                w.writerow([hc.fmt(r[c]) for c in cols])
    dump(f"takeover_{a.tag}.csv", out_rows)
    dump(f"legs_{a.tag}.csv", legs)
    summ = {"tag": a.tag, "ctl": a.ctl, "n_calls": len(ct), "n_takeover": len(bs), "n_goal_windows": len(windows),
            "kind_count": {k: sum(r["kind"] == k for r in out_rows) for k in ("start", "mid", "outside")},
            "n_handoff": summ_h["n"], "n_handoff_paired": len(by_take), "handoff_class_count": summ_h["class_count"],
            "split": split_rates(ct, cv, bs), "profile": profile(ct, cv, bs)}
    (a.out_dir / f"summary_{a.tag}.json").write_text(json.dumps(summ, ensure_ascii=False, indent=1), encoding="utf-8")
    if log_text:
        with open(a.out_dir / f"log_{a.tag}.txt", "w", encoding="utf-8") as f:
            for r in out_rows:
                f.write(f"## 넘겨받음 {r['n']} ({r['kind']}) t={r['t_bag']:.3f} c1={r['c1']:.1f} max_1s={r['max_1s']:.1f}\n")
                for ln in log_lines(log_text, r["t_bag"], 1.0, 1.0):
                    f.write("  " + ln[:260] + "\n")
    json.dump({k: summ[k] for k in ("tag", "n_calls", "n_takeover", "kind_count", "n_handoff", "n_handoff_paired")},
              sys.stdout, ensure_ascii=False)
    print()


if __name__ == "__main__":
    main()
