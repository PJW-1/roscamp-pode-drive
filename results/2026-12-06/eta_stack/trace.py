"""헤드리스 한 판의 사건을 찍는다. python trace.py ROOT COND SEED [KEY=VALUE ...] [--grep a,b]"""
import sys
from pathlib import Path

import yaml

root = Path(sys.argv[1])
for sub in ("pc/fleet_core", "sim/fake_robots", "tools"):
    sys.path.insert(0, str(root / sub))
import cleaner_defer_sweep as sweep  # noqa: E402
from fake_robots.world.world import ZoneWorld  # noqa: E402

name, seed = sys.argv[2], int(sys.argv[3])
args = sys.argv[4:]
grep = []
if "--grep" in args:
    i = args.index("--grep")
    grep = args[i + 1].split(",")
    args = args[:i] + args[i + 2:]
over = {k: yaml.safe_load(v) for k, v in (a.split("=", 1) for a in args)}
_, layout, kind, extra = next(c for c in sweep.CONDITIONS if c[0] == name)
robots = dict(sweep.TRANSPORTS)
if kind != sweep.NO_CLEANER:
    robots[sweep.CLEANER] = "P-1"
w = ZoneWorld(layout=layout, seed=seed, robots=robots, overrides={**extra, **over},
              cleaners=() if kind == sweep.NO_CLEANER else (sweep.CLEANER,))
while w.t < 900 and not w.orders_done():
    w.step()
print("end", round(w.t, 1), "violations", w.violations)
for when, e in w.events:
    line = f"{when:7.1f} {e.robot:6} {e.code:20} {e.detail}"
    if not grep or any(g in line for g in grep):
        print(line)
