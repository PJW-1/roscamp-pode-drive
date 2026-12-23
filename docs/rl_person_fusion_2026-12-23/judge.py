"""대응표 규칙의 Isaac 판정 (../rl_person_fusion_2026-12-23.md 2.3절). Isaac 없이 돈다.
    python docs/rl_person_fusion_2026-12-23/judge.py <ROOT/runs> <out.md> [seed ...]
"""

from __future__ import annotations

import json
import os
import sys

import numpy as np

ARMS = ("none", "stop3", "table", "movers")
CELLS = ("carry_xcross", "clean_xcross", "carry_demo1b")
MAX_PERSON, MAX_LATE, SLACK = 0.10, 0.10, 0.005


def load(root, cell, arm, seed):
    d = os.path.join(root, f"{cell}_{arm}_s{seed}")
    z = np.load(os.path.join(d, "episodes.npz"), allow_pickle=False)
    k = np.argsort(z["env"], kind="stable")
    keys, kinds = [str(x) for x in z["keys"]], [str(x) for x in z["hit_kinds"]]
    code, hit = z["code"][k], z["hit_kind"][k]
    coll = code == keys.index("collision")

    def by(*names):
        return (coll & np.isin(hit, [kinds.index(n) for n in names])).astype(float)

    react = z["person_react"][k][:, 0]
    out = {"person": by("mover"), "wall": by("wall_shelf", "box"), "robot": by("robot"),
           "success": (code == keys.index("success")).astype(float), "timeout": (code == keys.index("timeout")).astype(float),
           "oob": (code == keys.index("oob")).astype(float),
           "len": z["length_s"][k], "react": react, "scene": z["env_scene_hash"][z["env"][k]]}
    use = z["person_table_use"]
    out["help"] = use[k][:, -1] if use.size else np.full(len(k), np.nan)
    return out


def mean(x):
    m = float(np.mean(x))
    return m, float(np.std(x) / np.sqrt(len(x)))


def diff(a, b, key):
    """a - b 와 표준오차. 장면이 같으면 짝지어 본다."""
    if len(a[key]) == len(b[key]) and (a["scene"] == b["scene"]).all():
        return mean(a[key] - b[key])
    (ma, sa), (mb, sb) = mean(a[key]), mean(b[key])
    return ma - mb, float(np.hypot(sa, sb))


def verdict(data, seeds):
    """{로봇: [(조건, seed, 값, 한도, 채움)]}."""
    out = {}
    for robot, cells in (("carry", ("carry_xcross", "carry_demo1b")), ("clean", ("clean_xcross",))):
        rows, x = [], cells[0]
        for s in seeds:
            t, stop, none = (data[x, a, s] for a in ("table", "stop3", "none"))
            d, se = diff(t, stop, "person")
            rows.append((f"1 {x} 사람 충돌 table - stop3 < -2 SE", s, d, -2 * se, d < -2 * se))
            m, se = mean(t["person"])
            rows.append((f"2 {x} 사람 충돌 + 2 SE <= 10 %", s, m + 2 * se, MAX_PERSON, m + 2 * se <= MAX_PERSON))
            m, _ = mean(t["timeout"])
            rows.append((f"3 {x} 시간 초과 <= 10 %", s, m, MAX_LATE, m <= MAX_LATE))
            for c in cells:
                d, se = diff(data[c, "table", s], data[c, "none", s], "wall")
                lim = max(2 * se, SLACK)
                rows.append((f"4 {c} 벽 · 상자 충돌 table - none <= max(2 SE, 0.5 %p)", s, d, lim, d <= lim))
            if len(cells) > 1:
                d, se = diff(data[cells[1], "table", s], data[cells[1], "stop3", s], "person")
                lim = max(2 * se, SLACK)
                rows.append((f"5 {cells[1]} 사람 충돌 table - stop3 <= max(2 SE, 0.5 %p)", s, d, lim, d <= lim))
        out[robot] = rows
    return out


def table(data, seeds):
    lines = ["| 장면 | 방식 | seed | 사람 충돌 | 도착 | 시간 초과 | 벽 · 상자 | 로봇끼리 | 걸린 시간 | 반응까지 | 반응 안 함 | 넘김 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for c in CELLS:
        for a in ARMS:
            for s in seeds:
                if (c, a, s) not in data:
                    continue
                d = data[c, a, s]
                p, se = mean(d["person"])
                came = ~np.isnan(d["react"])
                got = np.isfinite(d["react"])
                ok = d["success"] > 0
                cells = [f"{100 * p:.1f} ± {100 * se:.1f} %", *(f"{100 * d[k].mean():.1f} %" for k in ("success", "timeout", "wall", "robot")),
                         f"{np.median(d['len'][ok]):.1f} s" if ok.any() else "-", f"{np.median(d['react'][got]):.2f} s" if got.any() else "-",
                         f"{100 * (came & ~got).sum() / max(came.sum(), 1):.0f} %",
                         "-" if np.isnan(d["help"]).all() else f"{100 * d['help'].mean():.0f} %"]
                lines.append(f"| {c} | {a} | {s} | " + " | ".join(cells) + " |")
    return lines


def main():
    root, out, *seeds = sys.argv[1:]
    seeds = [int(s) for s in seeds] or [11, 12]
    data = {(c, a, s): load(root, c, a, s) for c in CELLS for a in ARMS for s in seeds
            if os.path.isfile(os.path.join(root, f"{c}_{a}_s{s}", ".done"))}
    lines = table(data, seeds)
    need = [(c, a, s) for c in CELLS for a in ARMS[:3] for s in seeds]
    if all(k in data for k in need):
        for robot, rows in verdict(data, seeds).items():
            lines += ["", f"**{robot}: {'합격' if all(r[-1] for r in rows) else '불합격'}**", "", "| 조건 | seed | 값 | 한도 | |", "|---|---|---|---|---|"]
            lines += [f"| {n} | {s} | {100 * v:+.2f} % | {100 * lim:+.2f} % | {'채움' if good else '**못 채움**'} |" for n, s, v, lim, good in rows]
    else:
        lines += ["", f"판정 못 함: 빠진 판 {[k for k in need if k not in data]}"]
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    print(json.dumps({"runs": len(data), "out": out}))


if __name__ == "__main__":
    main()
