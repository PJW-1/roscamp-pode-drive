#!/usr/bin/env python3
"""판정표. judge.py <판 묶음 폴더> [판 수] [장면 yaml]   기준은 README의 'Gazebo 확인'. 끝 코드 0 합격, 1 불합격, 3 판이 모자람
도착 = Nav2 SUCCEEDED이고 참 위치가 목표에서 arrive_m 안. 접촉 = 몸 발자국이 벽 · 진열대 · 상자에서 collision_m 안에 든 수(tools/nav_bench/metrics.py)"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3] / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

d, need = Path(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 5
cfg, body, statics = mv.load(sys.argv[3] if len(sys.argv) > 3 else HERE / "scene.yaml"), mt.footprint(), mt.arena_rects()
names = ["남쪽 벽", "북쪽 벽", "서쪽 벽", "동쪽 벽", "북쪽 진열대", "남쪽 진열대(서)", "남쪽 진열대(동)", "기둥 1", "기둥 2"]
assert len(names) == len(statics), len(statics)
rows, good = [], 0
for f in sorted(d.glob("legs/*.json")):
    rec = json.loads(f.read_text(encoding="utf-8"))
    m = mt.leg_metrics(rec, cfg, body, statics)
    things = [*zip(names, statics, strict=True), *((n.replace("box_", "상자 ")[:4], mv.mover_shape(cfg["movers"][n], mv.pose_at(cfg["movers"][n], 0.0))) for n in rec["movers_names"])]
    near = {n: (math.inf,) for n, _ in things}
    for t, x, y, yaw in mt.within(rec["truth"], rec["t_start"], rec["t_end"]):
        at = mv.to_world(body, x, y, yaw)
        for n, r in things:
            near[n] = min(near[n], (mv.poly_dist(at, r), t - rec["t_start"], x, y))
    touch = max(m["collisions"], sum(v[0] <= cfg["collision_m"] for v in near.values()))  # 상자의 자리 기록이 비어도 정한 자리로 잰다
    ok = m["ok"] and touch == 0 and m["start_ok"] and not m["retried"]  # 다시 보낸 판은 첫 시도의 기록이 없다
    good += ok
    two = ", ".join(f"{n} {100 * v[0]:.1f}" for n, v in sorted(near.items(), key=lambda q: q[1][0])[:4])
    rows.append(f"| {m['repeat'] + 1} | {m['status']}{' (다시 보냄)' if m['retried'] else ''}, 목표에서 {100 * m['end_err_m']:.1f} cm | {touch} | {m['time_s']:.1f} | {two} | "
                f"{'안' if m['in_corridor'] else '밖'} | {m['turn_s']:.1f} · {m['stop_s']:.1f} | {m['rtf']:.2f} | {'합격' if ok else '**불합격**'} |")
print("| 판 | 도착 | 접촉 | 시간 s | 가장 가까웠던 거리 cm(네 곳) | 통로 | 제자리 회전 · 멈춤 s | 실시간 비 | 판정 |\n|---|---|---|---|---|---|---|---|---|")
print("\n".join(rows))
print(f"\n{good}/{len(rows)}판 합격: " + ("판이 모자람" if len(rows) < need else "합격" if good == len(rows) else "불합격"))
sys.exit(3 if len(rows) < need else 0 if good == len(rows) else 1)
