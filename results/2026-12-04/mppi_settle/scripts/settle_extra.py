"""넘김 정착 v3 칸의 숫자(판정 밖, docs/mppi_settle_v3_criteria_2026-12-04.md 9절). 칸 폴더는 바꾸지 않는다.
  python3 settle_extra.py --root <원자료>/sim --out <저장소>/results/2026-12-04/mppi_settle/sim_v3
- 시간 초과 비율: G_settle 정착 요약 줄의 timeouts / settles.
- 실제 감속: 정착 토막(settle_metrics.settle_runs)마다 칸 bag /pode1/odom의 |w|로
  (|w|(토막 첫 정착 명령) − |w|(토막 다음 첫 명령)) / 시간. |w|(t)는 t 바로 앞 표본(bag 수신 시각).
  토막 길이 < 0.1 s이거나 창 안 odom 표본 < 2면 뺀다. 요약 줄로 낸 예측 w 변화율도 함께.
- 10 s 멈춤 위치: 멈춘 구간마다 goal 밖 멈춤 창 가운데 시각의 참값과 goal까지 거리. to_e3 구간이고 0.30 m 안이면 E-3 목표 앞.
ROS 환경(rosbag2_py)은 bag을 읽을 때만 필요하다.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import settle_analyze as sa  # noqa: E402
import settle_metrics as stm  # noqa: E402

MIN_RUN_S = 0.1
E3_NEAR_M = 0.30
ODOM = "/pode1/odom"


def w_before(ts, ws, t):
    """t 바로 앞(같은 시각 포함) 표본의 |w|. 없으면 None."""
    k = bisect.bisect_right(ts, t) - 1
    return abs(ws[k]) if k >= 0 else None


def run_decels(cmd, labels, ts, ws):
    """정착 토막마다 실제 감속. ([감속], 뺀 토막 수)."""
    out, skipped = [], 0
    for i, j in stm.settle_runs(cmd, labels):
        t0 = cmd[i][0]
        t1 = cmd[j + 1][0] if j + 1 < len(cmd) else cmd[j][0] + stm.CMD_PERIOD_S
        a, b = bisect.bisect_left(ts, t0), bisect.bisect_right(ts, t1)
        w0, w1 = w_before(ts, ws, t0), w_before(ts, ws, t1)
        if t1 - t0 < MIN_RUN_S or b - a < 2 or w0 is None or w1 is None:
            skipped += 1
            continue
        out.append((w0 - w1) / (t1 - t0))
    return out, skipped


def stall_window(truth, goal_xy, window_s, move_m, far_m):
    """shim_metrics.stall_far와 같은 규칙으로 가장 긴 goal 밖 멈춤 창 (시작, 끝). 없으면 None."""
    best, i = None, 0
    while i < len(truth):
        j = i
        while j < len(truth) and truth[j][0] - truth[i][0] < window_s:
            j += 1
        if j >= len(truth):
            break
        seg = truth[i:j + 1]
        still = max(math.dist(truth[i][1:3], p[1:3]) for p in seg) < move_m
        far = min(math.dist(p[1:3], goal_xy) for p in seg) > far_m
        if still and far:
            k = j
            while k + 1 < len(truth) and math.dist(truth[i][1:3], truth[k + 1][1:3]) < move_m:
                k += 1
            if best is None or truth[k][0] - truth[i][0] > best[1] - best[0]:
                best = (truth[i][0], truth[k][0])
            i = k + 1
        else:
            i += 1
    return best


def blocked_window(truth, window_s, move_m):
    """metrics.blocked_events와 같은 규칙으로 첫 BLOCKED 창 (시작, 끝). 없으면 None."""
    i = 0
    while i < len(truth):
        j = i
        while j < len(truth) and truth[j][0] - truth[i][0] < window_s:
            j += 1
        if j >= len(truth):
            break
        if max(math.dist(truth[i][1:3], p[1:3]) for p in truth[i:j + 1]) < move_m:
            return truth[i][0], truth[j][0]
        i += 1
    return None


def pose_at(truth, t):
    k = max(0, bisect.bisect_right([p[0] for p in truth], t) - 1)
    return truth[k][1], truth[k][2]


def stall_place(rec, row, cfg):
    """멈춘 구간의 자리 dict. 멈춤이 아니면 None."""
    if not sa.stalled(row):
        return None
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = sorted((p for p in rec["truth"] if t0 <= p[0] <= t1), key=lambda p: p[0])
    g = (rec["goal"]["x"], rec["goal"]["y"])
    win, how = None, "stall"
    if truth:
        win = stall_window(truth, g, cfg["blocked_window_s"], cfg["blocked_move_m"], sa.mt.sm.XY_TOL)
        if win is None:
            win, how = blocked_window(truth, cfg["blocked_window_s"], cfg["blocked_move_m"]), "blocked"
    if win is None:
        return {"controller": rec["controller"], "leg": row["leg"], "trial": rec.get("repeat"), "x": None,
                "y": None, "goal_m": None, "e3_front": None, "how": None, "stall_s": row.get("stall_far_s"),
                "blocked": row.get("blocked")}
    x, y = pose_at(truth, (win[0] + win[1]) / 2)
    d = math.dist((x, y), g)
    return {"controller": rec["controller"], "leg": row["leg"], "trial": rec.get("repeat"), "x": round(x, 3),
            "y": round(y, 3), "goal_m": round(d, 3), "e3_front": row["leg"] == "to_e3" and d <= E3_NEAR_M,
            "how": how, "stall_s": row.get("stall_far_s"), "blocked": row.get("blocked")}


def odom_series(bag: Path):
    from bagio import read_path
    msgs = read_path(bag, {ODOM}).get(ODOM, [])
    return [t for t, _ in msgs], [m.twist.twist.angular.z for _, m in msgs]


def stats(v):
    return {"n": len(v), "mean": statistics.fmean(v) if v else None,
            "median": statistics.median(v) if v else None}


def cell_extra(root: Path, cell: str):
    scen, rows, info, used = sa.cell_rows(root, cell)
    cfg = sa.mt_cfg(scen)
    series, decels, skipped, places = {}, [], 0, []
    for (rec, src), row in zip(used, rows):
        p = stall_place(rec, row, cfg)
        if p is not None:
            places.append({**p, "source": src})
        if rec["controller"] != sa.GS:
            continue
        t0, t1 = rec["t_start"], rec["t_end"]
        cmd = [c for c in rec.get("cmd", []) if t0 <= c[0] <= t1]
        comp = sorted(c[0] for c in rec.get("compute", []) if c[1] == rec["controller"] and t0 <= c[0] <= t1)
        if not cmd or not comp:
            continue
        if src not in series:
            series[src] = odom_series(root / src / scen / "bag")
        d, s = run_decels(cmd, stm.settle_labels(cmd, comp), *series[src])
        decels += d
        skipped += s
    summ = sa.settle_summary(root, cell, scen)
    line = {}
    for src, s in summ.items():
        if not s:
            line[src] = None
            continue
        rate = ((s["w_start_abs_mean"] - s["w_end_abs_mean"]) / s["wait_s_mean"]
                if s.get("wait_s_mean") else None)
        line[src] = {"timeouts": s["timeouts"], "settles": s["settles"],
                     "timeout_frac": s["timeouts"] / s["settles"] if s["settles"] else None,
                     "pred_rate": rate}
    return {"decel": stats(decels), "decel_skipped": skipped, "line": line, "stalls": places}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--cells", nargs="*", default=["ST_oe3", "ST_e3box"])
    a = ap.parse_args(argv)
    sys.path.insert(0, str(sa.REPO / "results" / "2026-12-02" / "mppi_pi4_real" / "analysis"))
    root, out = Path(a.root), Path(a.out)
    res = {c: cell_extra(root, c) for c in a.cells if (root / c).is_dir()}
    out.mkdir(parents=True, exist_ok=True)
    (out / "extra.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
