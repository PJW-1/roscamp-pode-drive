"""Isaac 탈출 평가의 막힌 자세 표에서 Gazebo로 돌릴 자세를 뽑아 poses.json에 적는다.
사용(feat/isaac-escape의 learning/store_arena에서, Isaac 가상환경 파이썬): export_poses.py <E1 평가 폴더> <OUT.json>
표는 평가와 같은 값으로 다시 만들고 eval.json의 지문과 같은지 본다. 종류마다 보류 자세(학습에 안 쓴 자리)를 정한 난수 차례로 뽑는다."""
import dataclasses
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, ".")
run, out = Path(sys.argv[1]), sys.argv[2]
PER_KIND, SEED = 20, 1223


def old_table():
    import arena_spec as A
    import route_spec as R
    import stuck_spec as SS
    ev = json.loads((run / "eval.json").read_text(encoding="utf-8"))
    spec = dataclasses.replace(A.ARENA, **ev["arena_overrides"])
    site = A.load_site(spec)
    static = np.array([(b.x0, b.y0, b.x1, b.y1) for b in A.arena_boxes(spec, site)])
    routes = R.build_routes(spec, site, static)
    table = SS.build_table(spec, site, static, routes)
    assert SS.table_digest(table) == ev["stuck_table"], (SS.table_digest(table), ev["stuck_table"])
    return spec, site, static, routes, table, SS


spec, site, static, routes, t, SS = old_table()
z = np.load(run / "episodes.npz")
isaac = {int(r): (float(s), str(z["keys"][c])) for r, s, c in zip(z["stuck_row"], z["stuck_escape_s"], z["code"], strict=True)}
sizes = np.array(routes.obstacle_sizes)
rng = np.random.default_rng(SEED)
rows = []
for kind in SS.KINDS:
    ids = t.select([kind], held=True)
    for i in rng.permutation(ids)[:PER_KIND]:
        r, j = int(t.route[i]), int(t.prog[i])
        n = int(routes.npts[r])
        boxes = [[*map(float, c), float(s)] for c, s in zip(routes.obstacle_xy[r], sizes, strict=True) if not np.isnan(c[0])]
        esc, end = isaac[int(i)]
        rows.append({"row": int(i), "kind": kind, "pose": [*map(float, t.xy[i]), float(t.yaw[i])], "clear": float(t.clear[i]),
                     "path": routes.path[r, j:n].round(4).tolist(), "boxes": boxes,
                     "isaac": {"escape_s": None if np.isinf(esc) else round(esc, 2), "end": end}})
meta = {"table": SS.table_digest(t), "seed": SEED, "per_kind": PER_KIND, "footprint_x": list(spec.footprint_x),
        "footprint_y": list(spec.footprint_y), "graze_m": float(spec.graze_m), "escape_clear_m": float(spec.escape_clear_m),
        "static_old": static.round(4).tolist()}
Path(out).write_text(json.dumps({"meta": meta, "rows": rows}), encoding="utf-8")
print(meta["table"], {k: sum(r["kind"] == k for r in rows) for k in SS.KINDS}, "box sizes", sorted({b[2] for r in rows for b in r["boxes"]}))
