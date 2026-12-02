"""RotationShim → MPPI 넘김마다 꼴(붙음 / 지나침 / 느림 / 엉뚱한 방향 / 출렁임 / 기타)을 붙인다. 실물 · 시뮬 bag 공용.
  source /opt/ros/jazzy/setup.bash
  python3 handoff_classify.py --bag <bag 폴더> --ns /pode2 --out handoffs.csv [--summary summary.json]
      [--windows <csv: t0,t1 열, bag 시각 초>] [--cmd-topic <이름>] [--pose tf|amcl] [--tf-topic <이름>] [--path-topic <이름>]
정의는 results/2026-12-03/mppi_a4/real/README.md 1절(사용자가 정함)과 1.1절(구현 세부), 판정 규칙은 2절.
- 넘김: v == 0, w != 0 명령(RotationShim 회전)이 0.15 s 안 간격으로 이어진 rot 조각이 끝나고 v != 0 명령이 처음 나온 시각.
- e: 그때 최신 경로의 첫 점에서 0.15 m 이상 떨어진 첫 점을 몸 틀로 옮긴 atan2(rotshim_timeline.shim_angle). 왼쪽 +.
- 시각은 모두 bag 수신 시각(초).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import statistics
import sys
from pathlib import Path

GRID_DT = 0.05
WINDOW = 1.5
GRID_N = int(round(WINDOW / GRID_DT)) + 1
ATTACH_T = 1.0
K_ATTACH = int(round(ATTACH_T / GRID_DT))
TH = 0.25
WRONG_T = 0.2
WOBBLE_N = 3
JOIN = 0.15
EPS = 1e-9
CLASSES = ["attach", "overshoot", "slow", "wrong_way", "wobble", "other"]
# closed_loop RotationShim이 한 주기에 측정 w에 더하는 양: max_angular_accel 2.0 × 0.05 s
C_DESIGN = 0.1
UNSURE = "판정 못 함"


def sign(x: float) -> int:
    return 1 if x > 0 else (-1 if x < 0 else 0)


def is_rot(v: float, w: float) -> bool:
    return v == 0.0 and w != 0.0


def rot_pieces(cmd: list) -> list[tuple[int, int]]:
    """cmd [(t, v, w)]에서 rot 명령이 0.15 s 안 간격으로 이어진 조각 (첫, 끝) 인덱스. rotshim_timeline A3과 같은 잇기."""
    out = []
    i = 0
    while i < len(cmd):
        if not is_rot(cmd[i][1], cmd[i][2]):
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and is_rot(cmd[j + 1][1], cmd[j + 1][2]) and cmd[j + 1][0] - cmd[j][0] < JOIN:
            j += 1
        out.append((i, j))
        i = j + 1
    return out


def find_handoffs(cmd: list) -> list[dict]:
    pieces = rot_pieces(cmd)
    starts = [i for i, _ in pieces]
    out = []
    for p, (i, j) in enumerate(pieces):
        k = next((q for q in range(j + 1, len(cmd)) if cmd[q][1] != 0.0), None)
        if k is None or (p + 1 < len(pieces) and pieces[p + 1][0] < k):
            continue
        i_pre = next((q for q in range(i - 1, -1, -1) if cmd[q][1] != 0.0), None)
        lo = -1 if i_pre is None else i_pre
        i_rot0 = next(s for s in starts if s > lo)
        nxt = bisect.bisect_right(starts, k)
        out.append({"i_h": k, "t_h": cmd[k][0], "i_rot0": i_rot0, "t_rot0": cmd[i_rot0][0], "i_rot_last": j,
                    "i_pre": i_pre, "t_next_rot": cmd[starts[nxt]][0] if nxt < len(starts) else None})
    return out


def sign_changes(vals) -> int:
    s = [sign(v) for v in vals if sign(v) != 0]
    return sum(1 for a, b in zip(s, s[1:]) if a != b)


def ref_sign(e: list[float]) -> int:
    """기준 부호는 e(0)의 부호. e(0) = 0이면 0(지나침 · 느림 조건이 성립하지 않음)."""
    return sign(e[0])


def cond_attach(e: list[float]) -> bool:
    head = e[:K_ATTACH + 1]
    return any(abs(x) < TH for x in head) and sign_changes(head) == 0


def cond_overshoot(e: list[float]) -> bool:
    s0 = ref_sign(e)
    return any(sign(x) == -s0 and abs(x) > TH for x in e) if s0 else False


def overshoot_size(e: list[float]) -> float:
    s0 = ref_sign(e)
    return max((abs(x) for x in e if s0 and sign(x) == -s0), default=0.0)


def cond_slow(e: list[float]) -> bool:
    x = e[K_ATTACH]
    return sign(x) == ref_sign(e) != 0 and abs(x) > TH


def cond_wrong_way(c: list) -> bool:
    """c: [(넘김 기준 상대 시각, 명령 w, 그 시각 e)]. 넘김부터 w · e < 0이 이어진 시간 ≥ 0.2 s."""
    t_break = next((t for t, w, e in c if not (w * e < 0)), WINDOW)
    return t_break >= WRONG_T - EPS


def cond_wobble(c: list) -> bool:
    return sign_changes([w for _, w, _ in c]) >= WOBBLE_N


def conds(e: list[float], c: list) -> dict[str, bool]:
    return {"attach": cond_attach(e), "overshoot": cond_overshoot(e), "slow": cond_slow(e),
            "wrong_way": cond_wrong_way(c), "wobble": cond_wobble(c)}


def classify(e: list[float], c: list) -> str:
    f = conds(e, c)
    return next((k for k in CLASSES[:-1] if f[k]), "other")


# ---------- 판정 규칙(README 2절) ----------

def _ranks(xs):
    order = sorted(range(len(xs)), key=lambda i: xs[i])
    r = [0.0] * len(xs)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and xs[order[j + 1]] == xs[order[i]]:
            j += 1
        for q in range(i, j + 1):
            r[order[q]] = (i + j) / 2.0
        i = j + 1
    return r


def spearman(x, y) -> float:
    rx, ry = _ranks(list(x)), _ranks(list(y))
    mx, my = statistics.fmean(rx), statistics.fmean(ry)
    sxy = sum((a - mx) * (b - my) for a, b in zip(rx, ry))
    sxx = sum((a - mx) ** 2 for a in rx)
    syy = sum((b - my) ** 2 for b in ry)
    return sxy / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else float("nan")


def verdict_a(sizes, w_abs) -> tuple[str, str]:
    if len(sizes) < 5:
        return UNSURE, "추정"
    rho = spearman(sizes, w_abs)
    if math.isnan(rho):
        return UNSURE, "추정"
    return ("지지" if rho >= 0.5 else "약함" if rho >= 0.2 else "배제"), "추정"


def b_stats(first, pre) -> tuple[float, float, float]:
    d = statistics.median(abs(a - b) for a, b in zip(first, pre))
    base = statistics.median(abs(first[i] - pre[j]) for i in range(len(first)) for j in range(len(pre)) if i != j)
    s = sum(1 for a, b in zip(first, pre) if sign(a) == sign(b) != 0) / len(first)
    return d, base, s


def verdict_b(first, pre) -> tuple[str, str]:
    if len(first) < 5:
        return UNSURE, "추정"
    d, base, s = b_stats(first, pre)
    if d <= 0.5 * base and s >= 0.7:
        return "지지", "추정"
    if d >= 0.8 * base or s <= 0.55:
        return "배제", "추정"
    return "약함", "추정"


def verdict_c(cmd_w, odom_w) -> tuple[str, str]:
    n = len(cmd_w)
    if n < 5:
        return UNSURE, "추정"
    m = statistics.median(abs(a - b) for a, b in zip(cmd_w, odom_w))
    v = "지지" if m >= 0.2 else ("배제" if m <= C_DESIGN else "약함")
    return v, ("확인" if n >= 10 and v != "약함" else "추정")


def verdict_d(n: int, n_slow: int, n_slow_band: int) -> tuple[str, str]:
    if n < 5:
        return UNSURE, "추정"
    r = n_slow / n
    q = n_slow_band / n_slow if n_slow else 0.0
    if r >= 0.3 and q >= 0.7:
        return "지지", "추정"
    if r < 0.1:
        return "배제", "추정"
    return "약함", "추정"


def verdict_e(n: int, n_wobble: int) -> tuple[str, str]:
    if n < 5:
        return UNSURE, "추정"
    r = n_wobble / n
    return ("지지" if r >= 0.3 else "배제" if r < 0.1 else "약함"), "추정"


# ---------- bag ----------

def load_windows(path: str) -> list[tuple[float, float]]:
    with open(path, newline="") as f:
        return [(float(r["t0"]), float(r["t1"])) for r in csv.DictReader(f)]


def analyze(bag_path: Path, ns: str, cmd_topic: str, pose: str, tf_topic: str, path_topic: str,
            windows: list | None) -> tuple[list[dict], dict]:
    import numpy as np

    from bagio import Poses, path_xy, read_path, topics_of
    from rotshim_timeline import shim_angle

    odom_topic = f"{ns}/odom"
    need = [cmd_topic, odom_topic, path_topic] + ([tf_topic] if pose == "tf" else [f"{ns}/amcl_pose"])
    have = topics_of(bag_path)
    missing = [t for t in need if t not in have]
    if missing:
        raise SystemExit(f"오류: bag {bag_path}에 토픽 {missing}가 없다(--pose {pose}). 있는 토픽: {sorted(have)}")
    bag = read_path(bag_path, set(need))
    P = Poses(bag, ns=ns, tf_topic=tf_topic, source=pose)
    cmd = []
    for t, m in bag[cmd_topic]:
        tw = m.twist if hasattr(m, "twist") else m
        cmd.append((t, tw.linear.x, tw.angular.z))
    if not cmd:
        raise SystemExit(f"오류: {cmd_topic} 메시지가 없다")
    kept = bag[path_topic]
    if not kept:
        raise SystemExit(f"오류: {path_topic} 메시지가 없다")
    kt = [t for t, _ in kept]
    paths: dict[int, np.ndarray] = {}

    def e_at(t: float) -> float:
        q = bisect.bisect_right(kt, t) - 1
        if q < 0:
            return float("nan")
        if q not in paths:
            paths[q] = path_xy(kept[q][1])
        if len(paths[q]) < 2:
            return float("nan")
        return shim_angle(paths[q], P.map_pose(t))

    T0 = cmd[0][0]
    t_last = min(cmd[-1][0], float(P.ot[-1]))
    hs = find_handoffs(cmd)
    rows = []
    skipped = {"window_short": 0, "no_path": 0, "outside_windows": 0}
    for h in hs:
        th = h["t_h"]
        if windows is not None and not any(a <= th <= b for a, b in windows):
            skipped["outside_windows"] += 1
            continue
        if th + WINDOW > t_last:
            skipped["window_short"] += 1
            continue
        e = [e_at(th + k * GRID_DT) for k in range(GRID_N)]
        c = [(t - th, w, e_at(t)) for t, v, w in cmd if th <= t <= th + WINDOW + EPS]
        if any(math.isnan(x) for x in e) or any(math.isnan(x[2]) for x in c):
            skipped["no_path"] += 1
            continue
        f = conds(e, c)
        cls = next((k for k in CLASSES[:-1] if f[k]), "other")
        i0, ih = h["i_rot0"], h["i_h"]
        osel = (P.ot >= h["t_rot0"]) & (P.ot <= th)
        tn = None if h["t_next_rot"] is None else h["t_next_rot"] - th
        # 지나침이 실제 회전인지 경로 바뀜 때문인지 가르는 참고값: 반대쪽 0.25를 처음 넘은 시각까지 odom yaw 변화,
        # 창 안 경로 도착 순간 e가 경로만 바뀌어 튄 크기
        s0 = ref_sign(e)
        k_os = next((k for k, x in enumerate(e) if s0 and sign(x) == -s0 and abs(x) > TH), None)
        t_os = None if k_os is None else k_os * GRID_DT
        turn_os = None if k_os is None else P.odom_pose(th + t_os)[2] - P.odom_pose(th)[2]
        jumps = [abs(e_at(ta + 1e-6) - e_at(ta - 1e-6)) for ta in kt if th < ta <= th + WINDOW]
        rows.append({
            "n": len(rows) + 1, "t_bag": th, "t_rel": th - T0, "class": cls,
            "w_odom_h": float(np.interp(th, P.ot, P.ow)), "w_cmd_h": cmd[h["i_rot_last"]][2],
            "rot_dur": th - h["t_rot0"],
            "rot_wmax_cmd": max(abs(cmd[q][2]) for q in range(i0, ih) if is_rot(cmd[q][1], cmd[q][2])),
            "rot_wmax_odom": float(np.abs(P.ow[osel]).max()) if osel.any() else float("nan"),
            "w_first": cmd[ih][2],
            "w_pre": None if h["i_pre"] is None else cmd[h["i_pre"]][2],
            "pre_age": None if h["i_pre"] is None else h["t_rot0"] - cmd[h["i_pre"]][0],
            "e0": e[0], "e10": e[K_ATTACH], "t_next_rot": tn,
            "next_rot_in_window": tn is not None and tn <= WINDOW,
            "overshoot_size": overshoot_size(e), "e_sign_changes": sign_changes(e),
            "w_sign_changes": sign_changes([w for _, w, _ in c]),
            "t_os": t_os, "turn_os": turn_os, "plan_jump_max": max(jumps, default=0.0),
            **{f"c_{k}": int(v) for k, v in f.items()},
        })
    return rows, summarize(rows, len(hs), skipped)


def summarize(rows: list[dict], n_found: int, skipped: dict) -> dict:
    n = len(rows)
    cnt = {k: sum(1 for r in rows if r["class"] == k) for k in CLASSES}
    cond = {k: sum(r[f"c_{k}"] for r in rows) for k in CLASSES[:-1]}
    ov = [r for r in rows if r["class"] == "overshoot"]
    sizes, wab = [r["overshoot_size"] for r in ov], [abs(r["w_odom_h"]) for r in ov]
    bb = [r for r in rows if r["w_pre"] is not None]
    first, pre = [r["w_first"] for r in bb], [r["w_pre"] for r in bb]
    slow = [r for r in rows if r["c_slow"]]
    band = sum(1 for r in slow if abs(r["e10"]) < 1.0)
    med = lambda xs: statistics.median(xs) if xs else None  # noqa: E731
    sig = {
        "a": {"n_overshoot": len(ov), "spearman": spearman(sizes, wab) if len(ov) >= 2 else None,
              "overshoot_size_p50": med(sizes), "w_odom_abs_p50_overshoot": med(wab),
              "w_odom_abs_p50_all": med([abs(r["w_odom_h"]) for r in rows]),
              "w_odom_abs_p50_by_class": {k: med([abs(r["w_odom_h"]) for r in rows if r["class"] == k])
                                          for k in CLASSES},
              "n_overshoot_turned_past": sum(1 for r in ov if sign(r["turn_os"]) == sign(r["e0"])
                                             and abs(r["turn_os"]) >= abs(r["e0"]))},
        "b": dict(zip(["d_p50", "base_p50", "sign_same"], b_stats(first, pre))) if len(bb) >= 2 else {},
        "c": {"m_p50": med([abs(r["w_cmd_h"] - r["w_odom_h"]) for r in rows]),
              "w_cmd_abs_p50": med([abs(r["w_cmd_h"]) for r in rows]),
              "w_odom_abs_p50": med([abs(r["w_odom_h"]) for r in rows]),
              "rot_dur_p50": med([r["rot_dur"] for r in rows])},
        "d": {"n_slow_cond": len(slow), "r_d": len(slow) / n if n else None, "n_slow_band": band,
              "q": band / len(slow) if slow else None},
        "e": {"n_wobble_cond": cond["wobble"], "r_e": cond["wobble"] / n if n else None},
    }
    sig["b"]["n"] = len(bb)
    ver = {
        "a": verdict_a(sizes, wab), "b": verdict_b(first, pre),
        "c": verdict_c([r["w_cmd_h"] for r in rows], [r["w_odom_h"] for r in rows]),
        "d": verdict_d(n, len(slow), band), "e": verdict_e(n, cond["wobble"]),
    }
    return {"n_found": n_found, "n": n, "skipped": skipped, "class_count": cnt,
            "class_ratio": {k: (v / n if n else None) for k, v in cnt.items()}, "cond_count": cond,
            "next_rot_in_window": sum(1 for r in rows if r["next_rot_in_window"]),
            "signals": sig, "verdicts": {k: list(v) for k, v in ver.items()}}


def fmt(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return f"{v:.4f}"
    return v


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--ns", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--summary")
    ap.add_argument("--windows")
    ap.add_argument("--cmd-topic")
    ap.add_argument("--pose", choices=["tf", "amcl"], default="tf")
    ap.add_argument("--tf-topic")
    ap.add_argument("--path-topic")
    a = ap.parse_args(argv)
    ns = a.ns.rstrip("/")
    rows, summ = analyze(a.bag, ns, a.cmd_topic or f"{ns}/cmd_vel", a.pose, a.tf_topic or f"{ns}/tf",
                         a.path_topic or f"{ns}/plan_kept", load_windows(a.windows) if a.windows else None)
    with open(a.out, "w", newline="") as f:
        cols = list(rows[0].keys()) if rows else ["n"]
        w = csv.writer(f)
        w.writerow(cols)
        for r in rows:
            w.writerow([fmt(r[k]) for k in cols])
    if a.summary:
        Path(a.summary).write_text(json.dumps(summ, ensure_ascii=False, indent=1), encoding="utf-8")
    json.dump({k: summ[k] for k in ("n_found", "n", "skipped", "class_count", "verdicts")}, sys.stdout, ensure_ascii=False)
    print()


if __name__ == "__main__":
    main()
