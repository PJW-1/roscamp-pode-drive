#!/usr/bin/env python3
"""재생 기록(asks.jsonl, grid_*.npz)을 README 1절 기준으로 판정한다.

사용: judge.py <재생 결과 폴더> <나올 폴더> [그림에 넣을 "판:번호" ...]
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "pode/pode_plan_keep"))
from pode_plan_keep.route import first_look  # noqa: E402

BASE, CANDS = "base", ("base2", "c3_025", "c5_025", "c3_030", "c5_030")
NAMES = {"base": "지금 (15, 0.15)", "base2": "지금 한 번 더(잡음)", "c3_025": "(3, 0.25)",
         "c5_025": "(5, 0.25)", "c3_030": "(3, 0.30)", "c5_030": "(5, 0.30)"}
RADIUS = {"c3_025": 0.25, "c5_025": 0.25, "c3_030": 0.30, "c5_030": 0.30}
STEP_M, END_M, TOL_M, RATIO = 0.01, 0.10, 0.01, 1.20


def resampled(path):
    """1 cm 간격 점과 길이."""
    p = np.asarray(path, float)
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    at = np.arange(0.0, s[-1] + 1e-9, STEP_M)
    return np.c_[np.interp(at, s, p[:, 0]), np.interp(at, s, p[:, 1])], at, s[-1]


def load_grid(file):
    z = np.load(file)
    h, w = z["size"]
    lethal = np.unpackbits(z["lethal"])[:h * w].reshape(h, w).astype(bool)
    return lethal, float(z["res"]), z["origin"]


def clearances(path, grid):
    """길 점마다 가장 가까운 치명 칸까지 거리(양 끝 0.10 m 뺌), 길 길이."""
    lethal, res, origin = grid
    far = distance_transform_edt(~lethal) * res
    points, at, total = resampled(path)
    inner = points[(at >= END_M) & (at <= total - END_M)]
    if not len(inner):
        return np.array([]), total
    ij = (inner - origin) / res - 0.5
    return map_coordinates(far, [ij[:, 1], ij[:, 0]], order=1, mode="nearest"), total


def load(folder):
    rows = []
    for run in sorted(Path(folder).iterdir()):
        if not (run / "asks.jsonl").is_file():
            continue
        for line in open(run / "asks.jsonl"):
            d = json.loads(line)
            d["run"], d["grid"] = run.name, run / f"grid_{d['n']:03d}.npz"
            rows.append(d)
    return rows


def compare(rows, cand):
    """지금과 후보가 모두 길을 낸 요청만 짝지어 본다."""
    b_all, c_all, d_min, d_med, ratio, worse = [], [], [], [], [], []
    for d in rows:
        if d["status"][BASE] != "ok" or d["status"][cand] != "ok":
            continue
        b, bl = d["clear"][BASE]
        c, cl = d["clear"][cand]
        if not len(b) or not len(c):
            continue
        b_all.append(b)
        c_all.append(c)
        d_min.append(c.min() - b.min())
        d_med.append(np.median(c) - np.median(b))
        ratio.append(cl / bl)
        if d_min[-1] < -TOL_M:
            worse.append(f"{d['run']}:{d['n']}")
    b, c = np.concatenate(b_all), np.concatenate(c_all)
    return dict(n=len(ratio), base_med=np.median(b), med=np.median(c), base_min=b.min(),
                min=c.min(), min_diff=np.median(d_min), worse=worse,
                med_up=sum(x > 0 for x in d_med), ratio=np.median(ratio), ratio_max=max(ratio),
                base_p10=np.percentile(b, 10), p10=np.percentile(c, 10))


def fails(rows, v):
    return sum(d["status"][v].startswith("fail") and d["status"][v] != "fail207" for d in rows)


def odd(rows, v):
    return sum(d["status"][v] in ("fail207", "no_answer") for d in rows)


def switches(rows, v):
    """이어진 요청의 길이 실물 키퍼 기준으로 다른 길인 수(바로 앞 길을 지켰다고 본 어림)."""
    n, last, run = 0, None, None
    for d in rows:
        if d["first"] or d["run"] != run:
            last, run = None, d["run"]
        if d["status"][v] != "ok":
            last = None
            continue
        path = [tuple(p) for p in d["path"][v]]
        if last is not None:
            n += first_look(last, d["goal"], path, d["goal"])[0] in ("other", "off")
        last = path
    return n


def verdict(goal, every, v):
    g = goal[v]
    fb, fc = every["fails"][BASE], every["fails"][v]
    one = g["med"] > g["base_med"] and g["min"] >= g["base_min"] - TOL_M and g["min_diff"] >= -TOL_M
    return one, g["ratio"] <= RATIO, fc <= fb + 2 * math.sqrt(fb + fc)


def main():
    rows = load(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for d in rows:
        grid = load_grid(d["grid"])
        d["clear"] = {v: clearances(d["path"][v], grid) for v in NAMES if d["status"][v] == "ok"}
    firsts = [d for d in rows if d["first"]]
    goal = {v: compare(firsts, v) for v in CANDS}
    again = {v: compare(rows, v) for v in CANDS}
    every = {"fails": {v: fails(rows, v) for v in NAMES}}
    lines = [f"요청 {len(rows)}개, 그 가운데 goal 요청 {len(firsts)}개\n"]
    for title, table in (("goal 요청(판정)", goal), ("다시 짜기까지 모두(참고)", again)):
        lines += [f"### {title}\n",
                  "| 후보 | 요청 | 거리 중앙값 | 아래 10 % | 최소값 | 요청별 최소값 차이의 중앙값 | "
                  "최소값이 1 cm 넘게 준 요청 | 길이 비율 중앙값(최대) |", "|---|---|---|---|---|---|---|---|"]
        g = table["base2"]
        lines.append(f"| {NAMES[BASE]} | {g['n']} | {g['base_med'] * 100:.1f} cm | "
                     f"{g['base_p10'] * 100:.1f} | {g['base_min'] * 100:.1f} | - | - | - |")
        for v in CANDS:
            g = table[v]
            lines.append(f"| {NAMES[v]} | {g['n']} | {g['med'] * 100:.1f} cm | {g['p10'] * 100:.1f} | "
                         f"{g['min'] * 100:.1f} | {g['min_diff'] * 100:+.1f} cm | {len(g['worse'])} | "
                         f"{g['ratio']:.3f} ({g['ratio_max']:.2f}) |")
        lines.append("")
    lines += ["### 길 못 만듦 · 길 바뀜(모든 요청)\n",
              "| 후보 | 못 만듦 | 시간 초과 · 답 없음 | 키퍼가 다른 길로 볼 요청 | 합격 1 거리 | 합격 2 길이 | 합격 3 못 만듦 |",
              "|---|---|---|---|---|---|---|"]
    passed = []
    for v in NAMES:
        marks = ("-",) * 3
        if v in RADIUS:
            got = verdict(goal, every, v)
            marks = tuple("합격" if x else "불합격" for x in got)
            if all(got):
                passed.append(v)
        lines.append(f"| {NAMES[v]} | {every['fails'][v]} | {odd(rows, v)} | {switches(rows, v)} | "
                     + " | ".join(marks) + " |")
    if passed:
        best = max(goal[v]["med"] for v in passed)
        near = [v for v in passed if goal[v]["med"] >= best - TOL_M]
        small = min(RADIUS[v] for v in near)
        pick = max((v for v in near if RADIUS[v] == small), key=lambda v: goal[v]["med"])
        lines.append(f"\n고른 후보: {NAMES[pick]} (합격 {', '.join(NAMES[v] for v in passed)})")
    else:
        lines.append("\n합격한 후보가 없다")
    for v in CANDS:
        lines.append(f"\n최소값이 1 cm 넘게 준 goal 요청 {NAMES[v]}: {' '.join(goal[v]['worse']) or '없음'}")
    (out / "judge.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    with open(out / "asks.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "n", "t", "late_s", "kind", "first", "x", "y", "goal_x", "goal_y"]
                   + [f"{k}_{v}" for v in NAMES for k in ("status", "len_m", "med_m", "min_m")])
        for d in rows:
            cells = []
            for v in NAMES:
                c, total = d["clear"].get(v, (np.array([]), math.nan))
                cells += [d["status"][v], f"{total:.3f}", *(
                    (f"{np.median(c):.4f}", f"{c.min():.4f}") if len(c) else ("", ""))]
            w.writerow([d["run"], d["n"], d["t"], d["late_s"], d["kind"], int(d["first"]),
                        *d["pose"][:2], *d["goal"], *cells])
    if len(sys.argv) > 3:
        draw(rows, sys.argv[3:], out)


def draw(rows, picks, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["NanumGothic", "Noto Sans CJK KR", "DejaVu Sans"]
    color = {"base": "black", "c3_025": "tab:blue", "c5_025": "tab:cyan", "c3_030": "tab:red",
             "c5_030": "tab:orange"}
    by = {f"{d['run']}:{d['n']}": d for d in rows}
    cols = 2
    fig, axes = plt.subplots(-(-len(picks) // cols), cols, figsize=(13, 3.6 * -(-len(picks) // cols)),
                             squeeze=False)
    for ax, key in zip(axes.flat, picks):
        d = by[key]
        lethal, res, origin = load_grid(d["grid"])
        h, w = lethal.shape
        ax.imshow(lethal, origin="lower", cmap="Greys", vmax=1.6,
                  extent=(origin[0], origin[0] + w * res, origin[1], origin[1] + h * res))
        for v, c in color.items():
            if d["status"][v] == "ok":
                p = np.array(d["path"][v])
                ax.plot(p[:, 0], p[:, 1], color=c, lw=1.6, label=NAMES[v])
        ax.plot(*d["pose"][:2], "go", ms=6)
        ax.plot(*d["goal"], "m*", ms=9)
        ax.set(title=key, xlim=(-0.05, 2.03), ylim=(-0.05, 1.03))
    for ax in axes.flat[len(picks):]:
        ax.axis("off")
    axes.flat[0].legend(fontsize=7, loc="upper left")
    fig.tight_layout()
    fig.savefig(out / "paths.png", dpi=80)


if __name__ == "__main__":
    main()
