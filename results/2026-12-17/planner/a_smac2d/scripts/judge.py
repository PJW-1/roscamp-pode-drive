#!/usr/bin/env python3
"""재생에서 나온 길을 NavFn과 견준다(기준 ../../README.md). 사용: judge.py <판 폴더들의 부모> [tables.md]

scan이 빠진 판(dropped scan logs > 0)은 판정에서 빼고, 다섯 판을 모두 넣은 표를 참고로 덧붙인다.

거리 = 길의 모든 점에서 막힌 칸(비용 100, 1 cm 정사각형)까지의 최소 거리. 금지 구역 마스크만으로 막힌 칸은 뺀다.
표본 단위 = 달림(한 판에서 목표가 같고 3 s 안에 이어진 요청 묶음). 1초마다 잰 길은 서로 비슷하므로 달림 평균으로 센다.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[5]
MAPS = REPO / "tools/real_pode/maps"
NAMES = ("smac2", "smac4", "smac8")
RUNS = ("s8", "na3", "na4", "na5", "na6")
LENGTH_MAX = 1.20
GAP_S = 3.0
END_M = 0.10


def read_map(yaml_path):
    """True = 막힌 칸. 0행이 가장 남쪽."""
    import yaml
    from PIL import Image
    meta = yaml.safe_load(yaml_path.read_text())
    img = np.array(Image.open(yaml_path.parent / meta["image"]).convert("L"), dtype=float)
    return np.flipud((255 - img) / 255 > meta["occupied_thresh"]), meta


def distance(xy, cells, half):
    """길 점마다 가장 가까운 막힌 칸(정사각형)까지 거리."""
    dx = np.maximum(np.abs(xy[:, None, 0] - cells[None, :, 0]) - half, 0.0)
    dy = np.maximum(np.abs(xy[:, None, 1] - cells[None, :, 1]) - half, 0.0)
    return np.hypot(dx, dy).min(axis=1)


def length(xy):
    return float(np.hypot(*np.diff(xy, axis=0).T).sum()) if len(xy) > 1 else 0.0


def middle(xy):
    """양 끝 END_M 안을 뺀 점(참고 열)."""
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]) if len(xy) > 1 else np.zeros(1)
    return xy[(s >= END_M) & (s <= s[-1] - END_M)]


def legs(rows):
    """이어진 요청 묶음 번호."""
    out, n, last = [], -1, None
    for r in rows:
        now = (float(r["t"]), float(r["goal_x"]), float(r["goal_y"]))
        if last is None or now[0] - last[0] > GAP_S or math.dist(now[1:], last[1:]) > 0.05:
            n += 1
        out.append(n)
        last = now
    return out


def not_less(diffs):
    """평균 차이가 표준오차 2배 안으로만 줄었는지: (맞나, 평균, 표준오차)."""
    d = np.array(diffs)
    se = float(d.std(ddof=1) / math.sqrt(len(d))) if len(d) > 1 else 0.0
    return float(d.mean()) >= -2 * se, float(d.mean()), se


def not_more(new, old):
    """횟수가 2√합 안으로만 늘었는지."""
    return new <= old + 2 * math.sqrt(new + old)


def measure(folder):
    rows = list(csv.DictReader(open(folder / "replay_events.csv")))
    data = np.load(folder / "paths.npz")
    res, ox, oy = data["geometry"]
    shelf, _ = read_map(MAPS / "arena_v7_a1.yaml")
    mask, meta = read_map(MAPS / "arena_v7_keepout.yaml")
    for r, leg in zip(rows, legs(rows)):
        r["leg"] = f"{folder.name}-{leg}"
        grid = data[f"{r['i']}_grid"] == 100
        if grid.shape != shelf.shape:
            raise SystemExit(f"grid {grid.shape} is not the 1 cm map {shelf.shape}")
        j, i = np.nonzero(grid)
        cells = np.stack([ox + (i + .5) * res, oy + (j + .5) * res], axis=1)
        mi = np.floor((cells[:, 0] - meta["origin"][0]) / meta["resolution"]).astype(int)
        mj = np.floor((cells[:, 1] - meta["origin"][1]) / meta["resolution"]).astype(int)
        inside = (mi >= 0) & (mi < mask.shape[1]) & (mj >= 0) & (mj < mask.shape[0])
        kept = np.zeros(len(cells), bool)
        kept[inside] = mask[mj[inside], mi[inside]]
        cells = cells[~kept | shelf[j, i]]
        for name in ("GridBased", *NAMES):
            if int(r[f"code_{name}"]) == 0:
                xy = data[f"{r['i']}_{name}"].astype(float)
                d = distance(xy, cells, res / 2)
                inner = middle(xy)
                r[f"d_{name}"], r[f"len_{name}"] = float(d.min()), length(xy)
                r[f"mid_{name}"] = float(distance(inner, cells, res / 2).min()) if len(inner) else None
    return rows


def compare(rows, name):
    """(합격, 표 칸들) NavFn과 둘 다 길이 나온 요청만 거리 · 길이를 견준다."""
    both = [r for r in rows if f"d_{name}" in r and "d_GridBased" in r]
    by_leg = {}
    for r in both:
        by_leg.setdefault(r["leg"], []).append(r)
    diff = [np.mean([r[f"d_{name}"] - r["d_GridBased"] for r in g]) for g in by_leg.values()]
    ok_d, mean, se = not_less(diff)
    mid = [r[f"mid_{name}"] - r["mid_GridBased"] for r in both if r[f"mid_{name}"] is not None and r["mid_GridBased"] is not None]
    fails = [sum(int(r[f"code_{n}"]) != 0 for r in rows) for n in (name, "GridBased")]
    ratio = sum(r[f"len_{name}"] for r in both) / sum(r["len_GridBased"] for r in both)
    worst = max(r[f"len_{name}"] / max(r["len_GridBased"], 0.05) for r in both)
    ok_f, ok_l = not_more(*fails), ratio <= LENGTH_MAX
    ms = [float(r[f"ms_{name}"]) for r in both]
    navfn_ms = [float(r["ms_GridBased"]) for r in both]
    cols = [name, f"{mean * 1e3:+.1f} ± {2 * se * 1e3:.1f} {'합격' if ok_d else '불합격'}",
            f"{fails[0]} / {fails[1]} {'합격' if ok_f else '불합격'}", f"{ratio:.3f} {'합격' if ok_l else '불합격'}",
            f"{min(r[f'd_{name}'] for r in both) * 100:.1f} / {min(r['d_GridBased'] for r in both) * 100:.1f}",
            f"{np.mean(mid) * 1e3:+.1f}", f"{worst:.2f}",
            f"{np.percentile(ms, 50):.0f} · {np.percentile(ms, 95):.0f} / {np.percentile(navfn_ms, 50):.0f} · {np.percentile(navfn_ms, 95):.0f}",
            f"{len(both)} · {len(diff)}"]
    return ok_d and ok_f and ok_l, cols


def dropped(folder):
    """판이 끝까지 돌았으면 빠진 scan 수, 아니면 멈춘다."""
    last = (folder / "run.log").read_text().strip().splitlines()[-1]
    if not last.startswith("dropped scan logs "):
        raise SystemExit(f"{folder.name}: 재생이 끝나지 않음")
    return int(last.split()[3])


def table(rows):
    lines = ["| 계획기 | 최소 거리 차 평균 ± 2×표준오차 mm (NavFn보다) | 길 없음 (Smac / NavFn) | 길이 합 비 | 가장 좁은 길 cm (Smac / NavFn) "
             "| 양 끝 10 cm 뺀 거리 차 mm | 길이 비 최대 | 계획 ms p50 · p95 (Smac / NavFn) | 요청 · 달림 | 판정 |",
             "|" + "---|" * 10]
    for name in NAMES:
        ok, cols = compare(rows, name)
        lines.append("| " + " | ".join(cols + ["통과" if ok else "미달"]) + " |")
    return lines


def main():
    root = Path(sys.argv[1])
    lost = {n: dropped(root / n) for n in RUNS}
    rows = {n: measure(root / n) for n in RUNS}
    lines = ["빠진 scan: " + ", ".join(f"{n} {k}" for n, k in lost.items()), "", "판정(빠진 scan이 없는 판만)", "",
             *table([r for n in RUNS if lost[n] == 0 for r in rows[n]])]
    if any(lost.values()):
        lines += ["", "참고(다섯 판 모두)", "", *table([r for n in RUNS for r in rows[n]])]
    text = "\n".join(lines) + "\n"
    print(text)
    if len(sys.argv) > 2:
        Path(sys.argv[2]).write_text(text)


if __name__ == "__main__":
    main()
