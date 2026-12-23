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
SEEDS = (11, 12)  # 2.3절에 못 박은 것: 이 둘이 모두 있어야 판정한다
MAX_PERSON, MAX_LATE, SLACK = 0.10, 0.10, 0.005
NUM = 2048  # 판마다 env = 에피소드 수
STAND = {"range_m": 0.65, "side_m": 0.12, "clear_s": 0.5, "wait_s": 3.0}  # stop3 (common.sh 의 ARM_stop3)


def load(root, cell, arm, seed):
    d = os.path.join(root, f"{cell}_{arm}_s{seed}")
    z = np.load(os.path.join(d, "episodes.npz"), allow_pickle=False)
    k = np.argsort(z["env"], kind="stable")
    if not np.array_equal(z["env"][k], np.arange(NUM)):
        raise ValueError(f"{d}: not one episode for each of {NUM} envs")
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
    """a - b 와 짝지은 차이의 표준오차 (같은 env 의 같은 장면끼리)."""
    if len(a[key]) != len(b[key]) or not (a["scene"] == b["scene"]).all():
        raise ValueError("the two runs do not have the same scenes")
    return mean(a[key] - b[key])


def read(root, name):
    """(소스 커밋 줄, eval.json)."""
    with open(os.path.join(root, name, ".done"), encoding="utf-8") as f:
        src = f.read().strip()
    with open(os.path.join(root, name, "eval.json"), encoding="utf-8") as f:
        return src, json.load(f)


def wrong(name, ev, arm, policy):
    """돌린 설정이 그 이름의 방식이 아니면 까닭. arm: none | stop3 | table, policy: track (경로만 따라감) | net."""
    if (ev["num_envs"], ev["episodes"]) != (NUM, NUM):
        return f"{name} 은 {NUM} 판이 아니라 env {ev['num_envs']}, 에피소드 {ev['episodes']} 이다"
    if ev["policy"] != policy:
        return f"{name} 의 주행이 {policy} 가 아니라 {ev['policy']} 다"
    stand, table = ev["person_path_stop"], ev["person_table"]
    if (stand is not None) != (arm == "stop3") or (table is not None) != (arm == "table"):
        return f"{name} 이 {arm} 의 설정이 아니다 (서기 {stand}, 표 {table and table['source']})"
    if stand and any(abs(stand[k] - v) > 1e-9 for k, v in STAND.items()):
        return f"{name} 의 서기 값이 다르다: {stand}"
    if table and table["source"] != "track":
        return f"{name} 의 표가 추적이 아니라 {table['source']} 를 썼다"
    return ""


def why_not(root):
    """판정할 수 없는 까닭. 판정할 수 있으면 빈 글."""
    need = [f"{c}_{a}_s{s}" for c in CELLS for a in ARMS[:3] for s in SEEDS]
    left = [n for n in need if not os.path.isfile(os.path.join(root, n, ".done"))]
    if left:
        return f"빠진 판 {left}"
    src = set()
    for n in need:
        commit, ev = read(root, n)
        src.add(commit)
        no = wrong(n, ev, n.split("_")[-2], "track")
        if no:
            return no
    return "" if len(src) == 1 else f"서로 다른 커밋의 판이 섞였다: {sorted(src)}"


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


def report(robot, rows):
    lines = ["", f"**{robot}: {'합격' if all(r[-1] for r in rows) else '불합격'}**", "", "| 조건 | seed | 값 | 한도 | |", "|---|---|---|---|---|"]
    return lines + [f"| {n} | {s} | {100 * v:+.2f} % | {100 * lim:+.2f} % | {'채움' if good else '**못 채움**'} |" for n, s, v, lim, good in rows]


def table(data, seeds, cells=CELLS, arms=ARMS):
    lines = ["| 장면 | 방식 | seed | 사람 충돌 | 도착 | 시간 초과 | 벽 · 상자 | 로봇끼리 | 걸린 시간 | 반응까지 | 반응 안 함 | 넘김 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for c in cells:
        for a in arms:
            for s in seeds:
                if (c, a, s) not in data:
                    continue
                d = data[c, a, s]
                p, se = mean(d["person"])
                came = ~np.isnan(d["react"])
                got = np.isfinite(d["react"])
                ok = d["success"] > 0
                row = [f"{100 * p:.1f} ± {100 * se:.1f} %", *(f"{100 * d[k].mean():.1f} %" for k in ("success", "timeout", "wall", "robot")),
                         f"{np.median(d['len'][ok]):.1f} s" if ok.any() else "-", f"{np.median(d['react'][got]):.2f} s" if got.any() else "-",
                         f"{100 * (came & ~got).sum() / max(came.sum(), 1):.0f} %",
                         "-" if np.isnan(d["help"]).all() else f"{100 * d['help'].mean():.0f} %"]
                lines.append(f"| {c} | {a} | {s} | " + " | ".join(row) + " |")
    return lines


def main():
    root, out, *seeds = sys.argv[1:]
    seeds = [int(s) for s in seeds] or list(SEEDS)
    data = {(c, a, s): load(root, c, a, s) for c in CELLS for a in ARMS for s in seeds
            if os.path.isfile(os.path.join(root, f"{c}_{a}_s{s}", ".done"))}
    lines = table(data, seeds)
    no = why_not(root)
    if not no and set(seeds) >= set(SEEDS):
        for robot, rows in verdict(data, SEEDS).items():
            lines += report(robot, rows)
    else:
        lines += ["", f"판정 못 함: {no or 'seed 를 골라 표만 냄'}"]
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    print(json.dumps({"runs": len(data), "out": out}))


if __name__ == "__main__":
    main()
