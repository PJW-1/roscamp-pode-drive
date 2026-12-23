#!/usr/bin/env python3
"""C++ 이식용 같음 시험 자료(README 3.3절 후보 A · B): 실물 기록(1223_c1b · 1223_c2c만, c3은 쓰지 않음)의 짧은 구간을
판정 사본 closing_guard.ClosingGuard에 새로 넣고, 스텝마다 add_scan이 받은 그대로(origin, yaw, rays, mask)와 돌려준 hit를 쓴다.

    python3 make_variant_fixture.py <bag 폴더> <지도 yaml> <출력 json>

- 장면은 그 구간의 첫 스캔부터 새 guard로 시작한다(C++도 장면마다 새로 만들어 스텝 0부터 넣고 스텝 0부터 견준다).
  now = stamp(C++ 쪽 add_scan(rays, x, y, yaw, stamp, stamp, &mask)와 같다. hit는 now와 상관없다).
- rays: 스캔을 360 레이로 바꿀 때 돌아오지 않은 빔을 nan으로 둔다(replay_closing의 CG_DROP_NO_RETURN=1과 같은 레이).
  JSON에는 nan 대신 0.0을 쓰고 그 번호를 nan_rays에 적는다. unknown_no_return이 false인 장면은 guard가 그 nan을
  지금 C++처럼 100 m로 바꾸고(capped), true인 장면은 모름으로 둔다(keep_nan). 곧 false 장면은 C++ 지금 판정의 nan 처리를 본다
  (재생 기준 판은 nan 대신 2.0 m를 넣었다: 2.0 m · 100 m 모두 0.26 m보다 멀어 걸림에는 차이가 거의 없지만 같은 입력은 아니다).
- mask: 후보 B 가림(지도 점유 칸 0.05 m 안 끝점). mask가 없는 장면은 빈 목록이고 guard에 None을 준다.
- 문턱에 너무 가까운 스텝 검사: stop_range ± 5e-5 m, closing_mps ± 2e-4 m/s, yaw ± 1e-6 rad로 바꿔 돌려 hit가 하나라도
  달라지는 스텝이 있으면 그 장면 이름과 스텝을 margin_flips에 적는다(C++ float과 갈릴 수 있는 곳).
"""
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import replay_closing as rc  # noqa: E402
from closing_guard import ClosingGuard, ClosingParams  # noqa: E402

MASK_M = 0.05
# (이름, run, 로봇, 시작 s, 끝 s(bag 첫 메시지부터 수신 시각), unknown_no_return, 가림)
# 시각은 summary.md 7 · 12절 사건 t0(기준 정당한 멈춤 c1b pode1 207.01 · c2c pode2 287.58(사람), A의 벽 · 진열대 괜히 멈춤
# c1b pode1 210.4 · c1b pode2 479.4는 B가 가림)에서 1 s 넘게 앞부터 잡았다.
SCENES = [
    ("c1b_pode1_robot_wall_base", "1223_c1b", "pode1", 205.5, 211.6, False, False),
    ("c1b_pode1_robot_wall_A", "1223_c1b", "pode1", 205.5, 211.6, True, False),
    ("c1b_pode1_robot_wall_AB", "1223_c1b", "pode1", 205.5, 211.6, True, True),
    ("c1b_pode2_wall_B", "1223_c1b", "pode2", 478.0, 481.0, False, True),
    ("c2c_pode2_person_B", "1223_c2c", "pode2", 286.4, 293.0, False, True),
]


def collect(bags, grid, run, pode):
    rb = rc.read_robot(bags / f"{pode}_{run}", pode)
    rc.DROP_NO_RETURN = True  # 레이를 nan으로 받는다(guard의 keep_nan은 장면마다 따로)
    rows = []
    rc.replay_robot(rb, pode, grid, MASK_M,
                    record=lambda rt, st, rays, x, y, yaw, mask, hit: rows.append(
                        (rt - rb["first"], st, rays.copy(), x, y, yaw, mask)))
    return rows


def run_scene(steps, p, keep_nan, use_mask, yaw_eps=0.0):
    g = ClosingGuard(p, keep_nan=keep_nan)
    out = []
    for _, st, rays, x, y, yaw, mask in steps:
        out.append(bool(g.add_scan(rays, x, y, yaw + yaw_eps, st, st, mask if use_mask else None)))
    return out


def main():
    bags, grid, out = Path(sys.argv[1]), rc.Grid(sys.argv[2]), Path(sys.argv[3])
    cache = {}
    scenes, flips = [], []
    p0 = ClosingParams()
    for name, run, pode, t0, t1, unknown, use_mask in SCENES:
        assert run in ("1223_c1b", "1223_c2c")
        if (run, pode) not in cache:
            cache[(run, pode)] = collect(bags, grid, run, pode)
        steps = [s for s in cache[(run, pode)] if t0 <= s[0] <= t1]
        hits = run_scene(steps, p0, unknown, use_mask)
        for pp, eps in ((replace(p0, stop_range=p0.stop_range + 5e-5), 0.0),
                        (replace(p0, stop_range=p0.stop_range - 5e-5), 0.0),
                        (replace(p0, closing_mps=p0.closing_mps + 2e-4), 0.0),
                        (replace(p0, closing_mps=p0.closing_mps - 2e-4), 0.0), (p0, 1e-6), (p0, -1e-6)):
            alt = run_scene(steps, pp, unknown, use_mask, eps)
            flips += [f"{name}:{k}" for k, (a, b) in enumerate(zip(hits, alt)) if a != b]
        js = []
        for (rt, st, rays, x, y, yaw, mask), hit in zip(steps, hits):
            nan = np.flatnonzero(np.isnan(rays))
            js.append(dict(stamp=st, origin=[x, y], yaw=yaw,
                           rays=[0.0 if math.isnan(r) else float(r) for r in rays],
                           nan_rays=nan.tolist(),
                           mask=np.flatnonzero(mask).tolist() if (use_mask and mask is not None) else [],
                           hit=hit))
        par = dict(stop_range=p0.stop_range, half_width_deg=p0.half_width_deg, lookback_s=p0.lookback_s,
                   spread_deg=p0.spread_deg, closing_mps=p0.closing_mps, hold_s=p0.hold_s, min_rays=p0.min_rays,
                   unknown_no_return=unknown)
        scenes.append(dict(name=name, source=f"{run} {pode} {t0}-{t1} s", params=par, steps=js))
        print(f"{name}: {run} {pode} {t0}-{t1} s, steps {len(js)}, hits {sum(hits)}, "
              f"nan rays {sum(len(s['nan_rays']) for s in js)}, masked rays {sum(len(s['mask']) for s in js)}")
    print(f"margin flips: {sorted(set(flips)) or 'none'}")
    doc = dict(note="make_variant_fixture.py가 만듦. 장면마다 새 guard, 스텝 0부터 넣고 스텝 0부터 견준다. "
                    "rays의 0.0 가운데 nan_rays 번호는 nan으로 되돌려 넣는다. mask는 가린 레이 번호.",
               margin_flips=sorted(set(flips)), scenes=scenes)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, separators=(",", ":")) + "\n", newline="\n")


if __name__ == "__main__":
    main()
