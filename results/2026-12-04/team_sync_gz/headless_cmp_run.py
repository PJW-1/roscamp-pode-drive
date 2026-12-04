"""청소 로봇 없는 기본 구성의 헤드리스 판을 돌려 사건 기록을 적는다(저장소 밖 임시 도구)."""
import hashlib, json, sys
from pathlib import Path
repo, out = Path(sys.argv[1]), Path(sys.argv[2])
for sub in ("pc/fleet_core", "sim/fake_robots"):
    sys.path.insert(0, str(repo / sub))
from fake_robots.world.world import ZoneWorld  # noqa: E402
import fleet_core  # noqa: E402
assert str(repo) in fleet_core.__file__, fleet_core.__file__
LIMIT_S, STALL_S = 900.0, 90.0
res = {}
for layout in ("v7", "d2"):
    for seed in range(1, 7):
        w = ZoneWorld(layout=layout, seed=seed, robots={"pode1": "P-2", "pode2": "P-3"})
        last, end = 0.0, None
        while w.t < LIMIT_S:
            n = len(w.events)
            w.step()
            if len(w.events) > n:
                last = w.t
            elif w.t - last > STALL_S:
                break
            if end is None and w.orders_done():
                end = w.t
        ev = [(round(t, 3), e.code, e.robot, e.detail) for t, e in w.events]
        poses = {n: (round(r.x, 4), round(r.y, 4)) for n, r in sorted(w.robots.items())}
        blob = json.dumps([ev, poses], ensure_ascii=False, sort_keys=True)
        res[f"{layout}_s{seed}"] = {"events": len(ev), "orders_end": end, "t_end": round(w.t, 2),
                                    "sha1": hashlib.sha1(blob.encode()).hexdigest()[:12],
                                    "codes": sorted({c for _, c, _, _ in ev})}
out.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
print(out, len(res))
