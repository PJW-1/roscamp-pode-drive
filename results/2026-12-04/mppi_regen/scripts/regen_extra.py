"""regen 칸 판정 밖 숫자(결과 README 6절). 칸 폴더는 바꾸지 않는다.
- 멈춤 창 명령: summary.json의 10 s 멈춤마다 그 창(settle_extra와 같은 규칙) 안 명령을 mppi / rot / settle / zero로 센다.
- 판 짝 견주기: 같은 칸 짝(A1·A2, B1·B2)에서 (controller, 판, 방향)이 같은 구간의 시간 차이 평균을,
  같은 (controller, 방향) 안에서 판 번호를 섞은 짝의 평균과 견준다(섞기 2000번, 씨앗 1).
  python3 regen_extra.py --root ~/gz_runs/mppi_regen_2026-12-04/sim --sim results/2026-12-04/mppi_regen/sim
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import random
import statistics as st
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "mppi_settle" / "scripts"))
import settle_extra as sx  # noqa: E402
import settle_metrics as smx  # noqa: E402

WINDOW_S, MOVE_M = 10.0, 0.05
CTL = {"G": "FollowPathMPPI_G", "G_settle_v3": "FollowPathMPPI_G_settle",
       "G_regen": "FollowPathMPPI_G_regen", "G_settle_v3_regen": "FollowPathMPPI_G_settle_regen"}


def leg_file(root: Path, s: dict) -> Path:
    scen = "oe3" if "_oe3_" in s["cell"] else "e3_box"
    return root / s["cell"] / "legs" / f"{scen}_{s['leg']}_{CTL[s['controller']]}_{s['repeat']}.json"


def window_cmds(rec: dict, how: str):
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = sorted((p for p in rec["truth"] if t0 <= p[0] <= t1), key=lambda p: p[0])
    g = (rec["goal"]["x"], rec["goal"]["y"])
    if how == "stall":
        win = sx.stall_window(truth, g, WINDOW_S, MOVE_M, sx.sa.mt.sm.XY_TOL)
    else:
        win = sx.blocked_window(truth, WINDOW_S, MOVE_M)
    if win is None:
        return None
    # settle_metrics.leg_settle과 같게: 이 controller · 이 구간의 compute 시각만, 정렬해서
    compute_t = sorted(c[0] for c in rec["compute"] if c[1] == rec["controller"] and t0 <= c[0] <= t1)
    cmd = sorted((c for c in rec["cmd"] if t0 <= c[0] <= t1), key=lambda c: c[0])
    # compute 시각이 없으면 leg_settle처럼 분류를 모름으로 둔다
    labels = smx.settle_labels(cmd, compute_t) if compute_t else [None] * len(cmd)
    inw = [(c, lab) for c, lab in zip(cmd, labels) if win[0] <= c[0] <= win[1]]
    runs = []
    for _, lab in inw:
        if not runs or runs[-1][0] != lab:
            runs.append([lab, 0])
        runs[-1][1] += 1
    if not compute_t:
        runs = None
    at = lambda t: min(truth, key=lambda p: abs(p[0] - t))  # noqa: E731
    return {"window_s": [round(win[0] - t0, 2), round(win[1] - t0, 2)], "n": len(inw),
            "kinds": dict(collections.Counter(lab for _, lab in inw)) if compute_t else None, "runs": runs,
            "vx_absmax": round(max((abs(c[1]) for c, _ in inw), default=0.0), 3),
            "w_absmean": round(st.mean(abs(c[2]) for c, _ in inw), 3) if inw else None,
            # 창 시작 · 가운데 · 끝의 참값
            "goal_m_sme": [round(math.dist(at(t)[1:3], g), 3) for t in (win[0], sum(win) / 2, win[1])],
            "yaw_sme": [round(at(t)[3], 2) for t in (win[0], sum(win) / 2, win[1])], "status": rec["status"]}


def pair_test(rows, a: str, b: str, n_shuffle=2000, seed=1):
    def times(src):
        return {(r["controller"], int(r["cell_repeat"]), r["leg"]): float(r["time_s"]) for r in rows if r["source"] == src}
    ta, tb = times(a), times(b)
    ks = sorted(set(ta) & set(tb))
    obs = st.mean(abs(ta[k] - tb[k]) for k in ks)
    groups = collections.defaultdict(list)
    for k in ks:
        groups[(k[0], k[2])].append(k)
    rnd, sh = random.Random(seed), []
    for _ in range(n_shuffle):
        diff = []
        for g in groups.values():
            perm = g[:]
            rnd.shuffle(perm)
            diff += [abs(ta[k] - tb[k2]) for k, k2 in zip(g, perm)]
        sh.append(st.mean(diff))
    return {"pair": f"{a}-{b}", "n": len(ks), "mean_abs_dt": round(obs, 3), "shuffled": round(st.mean(sh), 3),
            "p": round(sum(1 for v in sh if v <= obs) / len(sh), 4)}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--sim", type=Path, required=True)
    a = ap.parse_args(argv)
    summ = json.loads((a.sim / "summary.json").read_text(encoding="utf-8"))
    out = {"stall_windows": [], "pairs": []}
    for s in summ["stalls"]:
        w = window_cmds(json.loads(leg_file(a.root, s).read_text(encoding="utf-8")), s["how"])
        out["stall_windows"].append({**{k: s[k] for k in ("cell", "controller", "repeat", "leg", "goal_m", "how")}, "win": w})
    rows = list(csv.DictReader((a.sim / "legs_seen.csv").open(encoding="utf-8")))
    for scen in ("oe3", "e3box"):
        for g in ("A", "B"):
            out["pairs"].append(pair_test(rows, f"RG_{scen}_{g}1", f"RG_{scen}_{g}2"))
    (a.sim / "extra.json").write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    for s in out["stall_windows"]:
        print(s)
    for p in out["pairs"]:
        print(p)


if __name__ == "__main__":
    main()
