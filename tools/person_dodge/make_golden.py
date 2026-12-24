#!/usr/bin/env python3
"""옮긴 사람 회피 규칙(pode_fsm person_pilot, numpy)이 원래 코드(torch)와 같은 답을 내는지 견주고, 원래 코드의 답을 시험이 읽을 파일로 남긴다.
원래 코드: feat/person-fusion-2026-12-23의 learning/store_arena/pilot_live.py(비교 판의 table 방식). torch가 있는 PC에서 돌린다.
    python tools/person_dodge/make_golden.py --learning <그 가지의 learning/store_arena> [--write]
원래 코드는 float32라 여기서는 float64로 바꿔 끼워 견준다. 차이가 1e-6을 넘으면 1로 끝난다."""
from __future__ import annotations

import argparse
import builtins
import json
import multiprocessing
import subprocess
import sys
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
PKG = HERE.parents[1] / "pode/pode_fsm"
GOLDEN = PKG / "test/dodge_golden.json"


class Original:
    def __init__(self, scenes, movers=False):
        import pilot_live

        pilot_live.round = lambda x, n=None: builtins.round(x) if n is None else x  # 답을 줄이지 않는다
        pilot_live.FOLLOW_M = 0.10 - 1e-9  # 점 간격의 배수에서 한 칸 앞뒤가 반올림에 달리지 않게(옮긴 쪽과 같이)
        self.p = pilot_live.LivePilot(scenes.DT, scenes.CAP, source="movers" if movers else "track", boxes=torch.tensor(scenes.BOXES), bounds=tuple(
            b + d for b, d in zip(scenes.BOUNDS, (0.1, 0.1, -0.1, -0.1), strict=True)))

    def robots(self, points):
        self.p.robots = torch.tensor([list(points) or [[1e3, 1e3]]])

    def path(self, points, new):
        self.p.path(points, new)

    def scan(self, t, odom, map_, r, a0, da, lidar):
        self.p.scan(t, odom, map_, list(r), a0, da, lidar)

    def det(self, t, odom, items):
        self.p.det(t, odom, list(items))

    def step(self, t, odom, map_):
        a = self.p.step(t, odom, map_)
        return a["v"], a["w"], a["mode"], a["help"], None if a["person"] is None else tuple(a["person"][:2])


def _setup(learning: str) -> None:
    learning = Path(learning)
    sys.path[:0] = [str(PKG), str(PKG / "test"), str(learning), str(learning.parent / "goal_reach")]
    torch.set_default_dtype(torch.float64)
    torch.float32, torch.Tensor.float = torch.float64, torch.Tensor.double
    torch.set_num_threads(1)


def compare(name: str):
    """(줄, 다른지, 줄인 답)."""
    import dodge_scenes as ds

    with torch.inference_mode():
        rows = ds.play(ds.SCENES[name], Original(ds, ds.SCENES[name].movers), ds.Ported(ds.SCENES[name].movers))
    worst, first = 0.0, None
    for i, (x, y) in enumerate(rows):
        same = x[2:4] == y[2:4] and (x[4] is None) == (y[4] is None)
        gap = max(abs(p - q) for p, q in zip((*x[:2], *(x[4] or ())), (*y[:2], *(y[4] or ())), strict=False)) if same else float("inf")
        worst = max(worst, gap)
        if gap > 1e-6 and first is None:
            first = (i, x, y)
    text = f"{name}: worst {worst:.2e} modes {sorted({x[2] for x, _ in rows})} help {any(x[3] for x, _ in rows)}"
    return text + ("" if first is None else f" FIRST {first}"), first is not None, ds.summary([x for x, _ in rows])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--learning", type=Path, required=True)
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    _setup(str(a.learning))
    import dodge_scenes as ds

    with multiprocessing.Pool(a.jobs, _setup, (str(a.learning),)) as pool:
        got = pool.map(compare, ds.SCENES, chunksize=1)
    print("\n".join(text for text, _, _ in got))
    bad = any(b for _, b, _ in got)
    if a.write and not bad:
        rev = subprocess.run(["git", "-C", str(a.learning), "rev-parse", "--short=9", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
        out = {"source": f"feat/person-fusion-2026-12-23 {rev} learning/store_arena/pilot_live.py",
               "scenes": {name: s for name, (_, _, s) in zip(ds.SCENES, got, strict=True)}}
        GOLDEN.write_text(json.dumps(out, separators=(",", ":")).replace('"scenes"', '\n"scenes"').replace('},"', '},\n"') + "\n",
                          encoding="utf-8", newline="\n")
        print("wrote", GOLDEN)
    return int(bad)


if __name__ == "__main__":
    sys.exit(main())
