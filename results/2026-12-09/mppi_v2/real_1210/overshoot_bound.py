#!/usr/bin/env python3
"""넘김마다 판정 정의 지나침을 넘김 뒤 1.5 s 동안 몸이 실제로 돈 각도로 묶는다.

판정 정의는 경로 표본점 방향과 머리 차이로 재므로, 표본점이 가깝거나 경로가 휘면
몸이 덜 돌아도 값이 커진다. 기준 방향이 그대로라면 지나침은 그 창에서 몸이 돈
가장 큰 각도를 넘을 수 없으므로, min(판정 값, 몸 회전 최대)는 몸이 만든 지나침의 상한이다.
되돌아 돈 양은 창 안에서 머리 방향을 바꾼 양이다. 지나침의 상한도 하한도 아니다.
  source /opt/ros/jazzy/setup.bash
  python3 overshoot_bound.py --root <A3D> --run TAG OUT_DIR [--run ...] --out DIR
OUT_DIR은 stall_split.py가 그 판에 쓴 출력 폴더(stall_split.json)다.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
from pathlib import Path

import cell_summary_f285bdd0 as cs
import stall_split as ss

STEPS = int(round(cs.WINDOW / cs.GRID_DT))


def body_turn(yaws: list[float]) -> float:
    """첫 값에서 잰 머리 변화의 가장 큰 크기(rad). 이웃 격자 차이를 풀어 쌓으므로 180°를 넘어도 맞다."""
    cum, best = 0.0, 0.0
    for a, b in zip(yaws, yaws[1:]):
        cum += math.atan2(math.sin(b - a), math.cos(b - a))
        best = max(best, abs(cum))
    return best


def back_turn(yaws: list[float]) -> float:
    """되돌아 돈 양(rad) = (머리가 지난 길이 - 처음과 끝 차이) / 2. 한 방향으로만 돌면 0."""
    d = [math.atan2(math.sin(b - a), math.cos(b - a)) for a, b in zip(yaws, yaws[1:])]
    return (sum(abs(x) for x in d) - abs(sum(d))) / 2


def bounded(ov: float, turn: float) -> float:
    return min(ov, turn)


def scene_of(ctl: str) -> str:
    return "RPP" if ctl == "FollowPathGoal" else "A3g"


def run_rows(root: Path, tag: str, out_dir: Path) -> list[dict]:
    run = json.loads((out_dir / "stall_split.json").read_text(encoding="utf-8"))[0]
    T = {k: f"{ss.NS}/{k}" for k in ("odom", "tf")}
    data, _ = cs.read_bag(root / "robot" / tag, set(T.values()))
    P = cs.Poses(data[T["odom"]], data[T["tf"]])
    rows = []
    for g in run["legs"]:
        for h in g["overshoot_by"]:
            th = g["t0"] + h["t"]
            yaws = [P.map_pose(th + k * cs.GRID_DT)[2] for k in range(STEPS + 1)]
            turn = body_turn(yaws)
            rows.append({"tag": tag, "idx": g["idx"], "ctl": scene_of(g["ctl"]), "kind": g["kind"],
                         "t": h["t"], "cls": h["cls"], "ov": h["ov"], "near_ov": h["near_ov"],
                         "sample_d": h["sample_dist_at_max"], "turn": turn, "bound": bounded(h["ov"], turn),
                         "back": back_turn(yaws)})
    return rows


def mean_deg(xs: list[float]) -> str:
    return f"{math.degrees(statistics.fmean(xs)):.1f}°" if xs else "-"


def max_deg(xs: list[float]) -> str:
    return f"{math.degrees(max(xs)):.1f}°" if xs else "-"


def table(rows: list[dict]) -> list[str]:
    out = ["| 판 | controller | 장면 | 잰 수 | 판정 정의 평균 | 몸 회전으로 묶은 상한 평균 | 15° 넘은 수: 판정 → 상한 | 되돌아 돈 양 평균 · 가장 큼 |",
           "|---|---|---|---|---|---|---|---|"]
    keys = sorted({(r["tag"], r["ctl"], r["kind"]) for r in rows}, key=lambda k: (k[0], k[1], k[2] != "trip"))
    for tag, ctl, kind in keys + [("두 판 합침", c, k) for c in ("A3g", "RPP") for k in ("trip", "cart")]:
        sel = [r for r in rows if r["ctl"] == ctl and r["kind"] == kind and (tag == "두 판 합침" or r["tag"] == tag)]
        big = math.radians(15)
        out.append(f"| {tag} | {ctl} | {kind} | {len(sel)} | {mean_deg([r['ov'] for r in sel])} | "
                   f"{mean_deg([r['bound'] for r in sel])} | {sum(r['ov'] > big for r in sel)} → {sum(r['bound'] > big for r in sel)} | "
                   f"{mean_deg([r['back'] for r in sel])} · {max_deg([r['back'] for r in sel])} |")
    return out


def detail(rows: list[dict]) -> list[str]:
    out = ["| 판 | 구간 | controller | 장면 | 넘김 시각 s | 앞 회전 | 판정 정의 | 표본점까지 m | 참고 정의 | 1.5 s 몸 회전 최대 | 상한 | 되돌아 돈 양 |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        if math.degrees(r["ov"]) < 15:
            continue
        sd = f"{r['sample_d']:.3f}" if r["sample_d"] is not None else "-"
        out.append(f"| {r['tag']} | {r['idx']} | {r['ctl']} | {r['kind']} | {r['t']:.2f} | {r['cls']} | "
                   f"{math.degrees(r['ov']):.1f}° | {sd} | {math.degrees(r['near_ov']):.1f}° | "
                   f"{math.degrees(r['turn']):.1f}° | {math.degrees(r['bound']):.1f}° | {math.degrees(r['back']):.1f}° |")
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--run", nargs=2, action="append", required=True, metavar=("TAG", "OUT_DIR"))
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    rows = [r for tag, od in a.run for r in run_rows(a.root, tag, Path(od))]
    a.out.mkdir(parents=True, exist_ok=True)
    md = ["# 넘김 뒤 지나침: 판정 정의와 몸 회전 상한 (overshoot_bound.py)", "",
          "- 상한 = min(판정 정의 값, 넘김 뒤 1.5 s 동안 map 머리가 넘김 때에서 가장 멀어진 각도). 기준 방향이 그대로면 몸이 만든 지나침은 이 값을 넘지 못한다.",
          "- 판정 값이 상한보다 크면, 그 넘김에서는 기준 방향(표본점 방향이나 새 경로)이 움직였다는 뜻이다. 두 값의 차이가 기준 방향이 움직인 양과 같지는 않다.",
          "- 되돌아 돈 양 = (같은 창에서 머리가 지난 각도 합 - 처음과 끝 머리 차이) / 2. 창 안에서 머리 방향을 바꾼 양이다. 목표를 지나쳐 한 방향으로 계속 돌면 0이고, 지나침과 상관없는 방향 바꿈도 센다. 그래서 지나침의 상한도 하한도 아니다. odom 흔들림이 조금 더해진다(참고 값, 판정 아님).", ""]
    md += ["## 장면별", ""] + table(rows) + ["", "## 판정 정의 15° 이상인 넘김", ""] + detail(rows) + [""]
    (a.out / "overshoot_bound.md").write_text("\n".join(md), encoding="utf-8")
    (a.out / "overshoot_bound.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(md))


if __name__ == "__main__":
    main()
