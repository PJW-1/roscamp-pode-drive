"""정착 v3 칸 기록 분석(새 판 없음). 계획 3번 (a) 10 s 멈춤과 정착의 관계, (b) 주기 놓침이 어디서 나는지.
  python3 v3_records.py [--root ~/gz_runs/mppi_settle_v3_2026-12-04/sim] [--out <이 폴더>]
- 구간 기록(legs/*.json): 명령 · 참값 · 경로(sim 시간), wall_t0 · wall_t1(벽시계).
- launch 로그: controller_server 경고 줄(벽시계). 놓친 주기는 구간의 벽시계 → sim 시간 비례로 옮긴다(구간 평균 실시간 비).
- 명령 가르기: settle_metrics.settle_labels(mppi / rot / settle / zero / other).
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "scripts"))
import settle_metrics as stm  # noqa: E402

MPPI = ("FollowPathMPPI_G", "FollowPathMPPI_G_settle")
SHORT = {"FollowPathMPPI_G": "G", "FollowPathMPPI_G_settle": "G_settle_v3", "FollowPathGoal": "RPP"}
CELLS = (("ST_oe3", "oe3"), ("ST_e3box", "e3_box"))
START_VX = 0.05     # 출발로 보는 선속도 명령(m/s)
FAR_M = 0.25        # 넘김 출발 지연은 goal에서 이보다 먼 넘김만 센다
SLOW_START_S = 2.0  # 출발 지연이 이보다 길면 느린 출발
AFTER_S = 0.5       # 넘김 뒤 이 시간 안을 "넘김 직후"로 본다
BEHIND_ARC_M = 0.15  # 경로 앞쪽 이 길이 안의 점을 본다
BEHIND_M = 0.025     # 그 점이 로봇 진행 방향으로 이만큼 넘게 뒤에 있으면 "뒤에서 시작하는 경로"(격자 0.025 m 하나)
MAP_FRAC = 0.10     # 벽시계 → sim 변환 오차: 구간 시작부터 지난 시간의 이 비율(구간 안 실시간 비가 평균 ±10 % 안이라고 봄)
MAP_MIN_S = 0.10    # 오차 창의 최소 반폭(s)
MISSED = re.compile(r"\[WARN\] \[(\d+\.\d+)\] \[pode1\.controller_server\]: Control loop missed.*"
                    r"Current loop rate is ([\d.]+) Hz")
ABORT = re.compile(r"\[ERROR\] \[(\d+\.\d+)\] \[pode1\.controller_server\]: Failed to make progress")
KEEPOUT = re.compile(r"\[(\d+\.\d+)\] \[pode1\.global_costmap\.global_costmap\]: KeepoutFilter: New filter mask")


def load_legs(cell_dir: Path):
    legs = []
    for f in sorted((cell_dir / "legs").glob("*.json")):
        d = json.loads(f.read_text())
        d["_file"] = f.name
        legs.append(d)
    legs.sort(key=lambda d: d["t_start"])
    return legs


def log_lines(cell_dir: Path):
    out = []
    for p in sorted(cell_dir.glob("*/launch_*.out")):
        out += p.read_text(errors="replace").splitlines()
    return out


def wall_to_sim(leg, tw):
    a = (tw - leg["wall_t0"]) / (leg["wall_t1"] - leg["wall_t0"])
    return leg["t_start"] + a * (leg["t_end"] - leg["t_start"])


def leg_of(legs, tw):
    for leg in legs:
        if leg["wall_t0"] <= tw <= leg["wall_t1"]:
            return leg
    return None


def cmds(leg):
    t0, t1 = leg["t_start"], leg["t_end"]
    cmd = [c for c in leg.get("cmd", []) if t0 <= c[0] <= t1]
    ct = sorted(c[0] for c in leg.get("compute", []) if c[1] == leg["controller"] and t0 <= c[0] <= t1)
    return cmd, (stm.settle_labels(cmd, ct) if cmd and ct else ["?"] * len(cmd))


def phase_at(cmd, labels, ts, t_rel):
    """놓친 주기의 단계: 경고 시각(sim으로 옮긴 값) 직전 마지막 명령(그 주기가 낸 명령)의 갈래.
    변환 오차 창 [ts − e, ts + e](e = max(MAP_MIN_S, MAP_FRAC · t_rel))에서 실제 경고 시각이 어디든 그 직전 명령의
    갈래가 같을 때만 robust: 창 왼쪽 끝 직전 명령부터 창 오른쪽 끝까지의 갈래가 하나."""
    if not cmd:
        return "?", False
    times = [c[0] for c in cmd]
    k = max(bisect.bisect_right(times, ts) - 1, 0)
    e = max(MAP_MIN_S, MAP_FRAC * t_rel)
    a = max(bisect.bisect_right(times, ts - e) - 1, 0)
    b = bisect.bisect_right(times, ts + e)
    win = set(labels[a:b]) | {labels[k]}
    return labels[k], len(win) == 1


def handoffs(cmd, labels):
    """넘김 = rot · settle 다음 첫 mppi 명령. (넘김 인덱스, 그 앞 조각 첫 인덱스, 정착 있었나)."""
    out = []
    for i in range(1, len(cmd)):
        if labels[i] == "mppi" and labels[i - 1] in ("rot", "settle") and cmd[i][0] - cmd[i - 1][0] < stm.GAP_S:
            j = i - 1
            while j > 0 and labels[j - 1] in ("rot", "settle"):
                j -= 1
            out.append((i, j, any(labels[k] == "settle" for k in range(j, i))))
    return out


def leg_stalled(leg):
    """settle_metrics와 같은 판정용 멈춤(blocked 또는 stall_far > 10 s)을 참값으로 다시 센다."""
    import shim_metrics as sm  # noqa: PLC0415
    tr = [p for p in leg["truth"] if leg["t_start"] <= p[0] <= leg["t_end"]]
    n, longest = sm.stall_far(tr, (leg["goal"]["x"], leg["goal"]["y"]), 10.0, 0.05)
    return n > 0


def pose_at(leg, t):
    tr = leg["truth"]
    k = bisect.bisect_left([p[0] for p in tr], t)
    return tr[min(k, len(tr) - 1)]


def goal_dist(leg, t):
    p = pose_at(leg, t)
    return math.hypot(p[1] - leg["goal"]["x"], p[2] - leg["goal"]["y"])


# ---- (a) ----
def behind_m(pts, pose):
    """경로 첫 BEHIND_ARC_M 안의 점을 로봇 진행 방향에 투영한 값의 최솟값(m). 음수면 로봇 뒤쪽."""
    if not pts:
        return None
    c, s_ = math.cos(pose[3]), math.sin(pose[3])
    acc, best = 0.0, math.inf
    for k, q in enumerate(pts):
        if k:
            acc += math.dist(pts[k - 1], q)
        if acc > BEHIND_ARC_M:
            break
        best = min(best, (q[0] - pose[1]) * c + (q[1] - pose[2]) * s_)
    return best


def leg_back_plans(leg, t_from):
    """t_from 뒤에 받은 경로 가운데 로봇 뒤쪽에서 시작하는 경로를 들고 있던 시간(s)과 경로 수."""
    plans = [p for p in leg.get("kept", []) if leg["t_start"] <= p[0] <= leg["t_end"]]
    s, n = 0.0, 0
    for k, (t, pts) in enumerate(plans):
        if t < t_from:
            continue
        b = behind_m(pts, pose_at(leg, t))
        if b is not None and b < -BEHIND_M:
            s += (plans[k + 1][0] if k + 1 < len(plans) else leg["t_end"]) - t
            n += 1
    return s, n


def part_a(root: Path):
    res = {"start_delay": {}, "back_plan": {}, "stall_leg": None}
    for cell, _ in CELLS:
        legs = load_legs(root / cell)
        lines = log_lines(root / cell)
        aborts = [float(m.group(1)) for ln in lines if (m := ABORT.search(ln))]
        for ctl in MPPI:
            delays, slow, bp_rows = [], [], []
            split = {True: [0, 0], False: [0, 0]}  # 정착 여부 → [넘김 수, 느린 출발 수]
            for leg in (x for x in legs if x["controller"] == ctl):
                cmd, labels = cmds(leg)
                for i, j, settled in handoffs(cmd, labels):
                    th = cmd[i][0]
                    if goal_dist(leg, th) <= FAR_M:
                        continue
                    k = next((k for k in range(i, len(cmd)) if cmd[k][1] >= START_VX), None)
                    d = (cmd[k][0] if k is not None else leg["t_end"]) - th
                    delays.append(d)
                    split[settled][0] += 1
                    split[settled][1] += d > SLOW_START_S
                    if d > SLOW_START_S:
                        slow.append({"leg": leg["leg"], "repeat": leg["repeat"], "t_rel": round(th - leg["t_start"], 2),
                                     "delay_s": round(d, 2), "settled": settled,
                                     "goal_m": round(goal_dist(leg, th), 3)})
                hos = handoffs(cmd, labels)
                hs, hn = leg_back_plans(leg, cmd[hos[0][0]][0]) if hos else (0.0, 0)
                ab = sum(leg["wall_t0"] <= a <= leg["wall_t1"] for a in aborts)
                bp_rows.append({"leg": leg["leg"], "repeat": leg["repeat"], "back_plan_s": round(hs, 2),
                                  "back_plans": hn, "aborts": ab, "stall": bool(leg_stalled(leg))})
            q = sorted(delays)
            res["start_delay"][f"{cell}/{SHORT[ctl]}"] = {
                "n": len(q), "median_s": round(statistics.median(q), 2) if q else None,
                "p90_s": round(q[int(0.9 * (len(q) - 1))], 2) if q else None,
                "slow_n": len(slow), "settled_n_slow": split[True], "unsettled_n_slow": split[False], "slow": slow}
            res["back_plan"][f"{cell}/{SHORT[ctl]}"] = {
                "legs_with_back_plan": sum(r["back_plan_s"] > 0 for r in bp_rows),
                "legs_with_back_plan_and_abort": sum(r["back_plan_s"] > 0 and r["aborts"] > 0 for r in bp_rows),
                "legs_with_abort": sum(r["aborts"] > 0 for r in bp_rows),
                "rows": [r for r in bp_rows if r["back_plan_s"] > 0 or r["aborts"] > 0]}
    # 22 s 멈춤 구간
    root_c = root / "ST_oe3"
    leg = next(x for x in load_legs(root_c) if x["controller"] == "FollowPathMPPI_G_settle"
               and x["leg"] == "to_oout" and x["repeat"] == 2)
    lines = log_lines(root_c)
    cmd, labels = cmds(leg)
    t0 = leg["t_start"]
    ev = []
    for ln in lines:
        for kind, rx in (("progress 실패", ABORT), ("KeepoutFilter 새 마스크", KEEPOUT)):
            m = rx.search(ln)
            if m and leg["wall_t0"] <= float(m.group(1)) <= leg["wall_t1"]:
                ev.append({"kind": kind, "t_rel_sim": round(wall_to_sim(leg, float(m.group(1))) - t0, 2)})
    runs = stm.settle_runs(cmd, labels)
    plans, prev = [], None
    for t, pts in leg.get("kept", []):
        key = [(round(x, 3), round(y, 3)) for x, y in pts]
        if key != prev:
            b = behind_m(pts, pose_at(leg, t))
            plans.append({"t_rel": round(t - t0, 2), "n": len(pts), "first": key[:3],
                          "behind_m": None if b is None else round(b, 3)})
        prev = key
    seg = {}
    end = cmd[runs[0][1]][0] - t0 + 0.05 if runs else 0.0
    for name, a, b in (("정착 전 회전", 0.0, 3.6), ("정착 직후 1 s", end, end + 1.0), ("첫 멈춤", 5.0, 10.0),
                       ("reset 뒤 멈춤", 10.5, 20.0), ("둘째 reset 뒤", 21.0, 25.0)):
        cs = [c for c in cmd if a <= c[0] - t0 < b]
        p0, p1 = pose_at(leg, t0 + a), pose_at(leg, t0 + b)
        seg[name] = {"t": [round(a, 2), round(b, 2)], "n": len(cs),
                     "vx_mean": round(statistics.fmean(c[1] for c in cs), 3) if cs else None,
                     "vx_max": round(max(c[1] for c in cs), 3) if cs else None,
                     "w_abs_mean": round(statistics.fmean(abs(c[2]) for c in cs), 3) if cs else None,
                     "move_m": round(math.dist(p0[1:3], p1[1:3]), 3)}
    res["stall_leg"] = {
        "start": [round(v, 3) for v in leg["start_pose"]], "goal": leg["goal"],
        "settles": [{"t_rel": round(cmd[i][0] - t0, 2), "len_s": round(cmd[j][0] - cmd[i][0] + 0.05, 2),
                     "pose_before": [round(v, 3) for v in pose_at(leg, cmd[i][0])[1:]],
                     "pose_after": [round(v, 3) for v in pose_at(leg, cmd[j][0] + 0.05)[1:]]} for i, j in runs],
        "events": ev, "plans": plans, "segments": seg}
    return res


# ---- (b) ----
def part_b(root: Path):
    rows, base, expo = [], {}, {}
    for cell, _ in CELLS:
        legs = load_legs(root / cell)
        for ln in log_lines(root / cell):
            m = MISSED.search(ln)
            if not m:
                continue
            tw, rate = float(m.group(1)), float(m.group(2))
            leg = leg_of(legs, tw)
            if leg is None:
                rows.append({"cell": cell, "ctl": None, "cyc_sim_ms": round(1000 / rate, 1)})
                continue
            ts = wall_to_sim(leg, tw)
            cmd, labels = cmds(leg)
            ho = handoffs(cmd, labels) if leg["controller"] in MPPI else []
            lab, robust = phase_at(cmd, labels, ts, ts - leg["t_start"])
            prev_h = [cmd[i][0] for i, _, _ in ho if cmd[i][0] <= ts]
            comp = [c[2] for c in leg.get("compute", []) if c[1] == leg["controller"] and abs(c[0] - ts) <= 0.15]
            cyc = 1000 / rate
            rows.append({
                "cell": cell, "ctl": SHORT.get(leg["controller"], leg["controller"]), "leg": leg["leg"],
                "repeat": leg["repeat"], "t_rel_sim": round(ts - leg["t_start"], 2), "cyc_sim_ms": round(cyc, 1),
                "label": lab, "label_robust": robust,
                "first_handoff_s": round(cmd[ho[0][0]][0] - leg["t_start"], 2) if ho else None, "since_handoff_s": round(ts - prev_h[-1], 2) if prev_h else None,
                "compute_max_ms": round(max(comp), 2) if comp else None,
                # sim 주기 − 벽시계 compute: 그 주기의 실시간 비가 1 이하이고 ±0.15 s 안 compute에 그 주기 것이
                # 들어 있을 때만 TimingShim 바깥 시간의 하한
                "cyc_minus_compute_ms": round(cyc - max(comp), 1) if comp else None})
        # 바탕: MPPI 구간 시간 가운데 넘김 직후 · 구간 첫 1 s · 회전 중 비율
        for ctl in MPPI:
            tot = after = first = rot = settle = rot_robust = 0.0
            for leg in (x for x in legs if x["controller"] == ctl):
                cmd, labels = cmds(leg)
                dur = leg["t_end"] - leg["t_start"]
                tot += dur
                first += min(1.0, dur)
                hs = [cmd[i][0] for i, _, _ in handoffs(cmd, labels)]
                after += sum(min(AFTER_S, leg["t_end"] - h) for h in hs)
                rot += sum(0.05 for x in labels if x == "rot")
                settle += sum(0.05 for x in labels if x == "settle")
                rot_robust += sum(0.05 for c, x in zip(cmd, labels, strict=True) if x == "rot"
                                  and phase_at(cmd, labels, c[0], c[0] - leg["t_start"]) == ("rot", True))
            expo[f"{cell}/{SHORT[ctl]}"] = {"rot": rot, "rot_robust": rot_robust}
            base[f"{cell}/{SHORT[ctl]}"] = {"leg_s": round(tot, 1), "after_handoff_frac": round(after / tot, 3),
                                            "first_1s_frac": round(first / tot, 3),
                                            "rot_frac": round(rot / tot, 3), "settle_frac": round(settle / tot, 3),
                                            "rot_s": round(rot, 1), "rot_robust_s": round(rot_robust, 1)}
    # 회전 구간 놓침: 노출 시간이 같다면 G_settle_v3 쪽이 이만큼 이상 많을 한쪽 이항 확률.
    # all = 회전으로 갈린 사건 · 회전 명령 시간, robust = 갈래 분명한 회전 사건 · 그렇게 갈릴 회전 명령 시간
    rot_test = {}
    for cell, _ in CELLS:
        out = {}
        for name, only_robust, key in (("all", False, "rot"), ("robust", True, "rot_robust")):
            xs, xg = expo[f"{cell}/G_settle_v3"][key], expo[f"{cell}/G"][key]
            q = xs / (xs + xg)
            sel = [e for e in rows if e["cell"] == cell and e.get("label") == "rot"
                   and (e.get("label_robust") or not only_robust)]
            ns = sum(e["ctl"] == "G_settle_v3" for e in sel)
            ng = sum(e["ctl"] == "G" for e in sel)
            n = ns + ng
            pv = sum(math.comb(n, k) * q ** k * (1 - q) ** (n - k) for k in range(ns, n + 1)) if n else None
            out[name] = {"G_settle_v3": ns, "G": ng, "exposure_s": {"G_settle_v3": round(xs, 1), "G": round(xg, 1)},
                         "p_one_sided": None if pv is None else round(pv, 3)}
        rot_test[cell] = out
    return {"events": rows, "baseline": base, "rot_test": rot_test}


def missed_by_phase(root: Path):
    """root 아래 모든 칸(legs/ 있는 폴더)의 놓친 주기를 controller · 단계(rot = RotationShim 회전, settle, mppi, 기타)별로
    센다(robust = phase_at의 오차 창 안에서 갈래가 하나). 회전 노출 시간 rot_s(명령 하나 0.05 s)도 낸다.
    RotationShim 없는 controller(compute 기록 없음)는 'no_shim'."""
    out = {}
    for cell_dir in sorted(d.parent for d in root.glob("*/legs")):
        legs = load_legs(cell_dir)
        ev = [(float(m.group(1)), float(m.group(2))) for ln in log_lines(cell_dir) if (m := MISSED.search(ln))]
        acc = {}
        for leg in legs:
            ctl = leg["controller"]
            a = acc.setdefault(ctl, {"legs": 0, "leg_s": 0.0, "rot_s": 0.0, "events": {}, "robust": {}})
            a["legs"] += 1
            a["leg_s"] += leg["t_end"] - leg["t_start"]
            cmd, labels = cmds(leg)
            a["rot_s"] += sum(0.05 for x in labels if x == "rot")
        for tw, _ in ev:
            leg = leg_of(legs, tw)
            robust = False
            if leg is None:
                key, ctl = "구간 밖", "-"
            else:
                ctl = leg["controller"]
                cmd, labels = cmds(leg)
                if not leg.get("compute"):
                    key = "no_shim"
                else:
                    ts = wall_to_sim(leg, tw)
                    key, robust = phase_at(cmd, labels, ts, ts - leg["t_start"])
            a = acc.setdefault(ctl, {"legs": 0, "leg_s": 0.0, "rot_s": 0.0, "events": {}, "robust": {}})
            a["events"][key] = a["events"].get(key, 0) + 1
            if robust:
                a["robust"][key] = a["robust"].get(key, 0) + 1
        out[cell_dir.name] = {c: {**v, "leg_s": round(v["leg_s"], 1), "rot_s": round(v["rot_s"], 1)}
                              for c, v in acc.items()}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path.home() / "gz_runs" / "mppi_settle_v3_2026-12-04" / "sim")
    ap.add_argument("--out", type=Path, default=HERE)
    ap.add_argument("--extra-root", type=Path, action="append", default=[],
                    help="같은 꼴의 다른 칸 원자료(sim 폴더). 놓친 주기 단계별 수만 센다")
    a = ap.parse_args(argv)
    res = {"a": part_a(a.root), "b": part_b(a.root),
           "b_phase": {str(r): missed_by_phase(r) for r in [a.root, *a.extra_root]}}
    (a.out / "v3_records.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
