#!/usr/bin/env python3
"""운반 로봇 Nav2 뒤 덮어쓰기 yaml. nav_after.py <NAV_PROGRESS_S 또는 빈 값> <MPPI_REGEN 0|1|빈 값> <NAV_PLANNER smac2d|빈 값> <출력>
results/2026-12-18/mppi_stuck/gz/nav_after.py에 계획기(NAV_PLANNER)를 더했다. 실물 make_params.py가 같은 스위치로 바꾸는
controller_server 값과 planner_server의 GridBased 블록만 꺼낸다(A3g 블록을 더한 사본 둘의 차이).
GridBased는 블록을 통째로 넣는다(시뮬은 덮기 전에 NavFn 블록을 지운다, sim.patch)."""
import os
import sys
import tempfile
from pathlib import Path

import yaml

SRC = Path(os.environ.get("SRC") or Path(__file__).resolve().parents[3])
sys.path.insert(0, str(SRC / "tools/real_pode"))
from make_params import write_params  # noqa: E402

progress, regen, planner, out = sys.argv[1], sys.argv[2], sys.argv[3], Path(sys.argv[4])
if regen not in ("", "0", "1"):
    sys.exit(f"MPPI_REGEN must be 0 or 1, got {regen!r}")
with tempfile.TemporaryDirectory() as tmp:
    def nav(**kw):
        path, _ = write_params(0.12, Path(tmp) / str(len(kw)), nav_ctl="a3g", **kw)
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    base = nav()
    new = nav(progress_s=progress or None, mppi_regen=regen == "1", planner=planner or None)
for top in set(base) | set(new):
    if top not in ("controller_server", "planner_server") and base.get(top) != new.get(top):
        sys.exit(f"unexpected change outside controller_server and planner_server: {top}")
after = {}
ctl_new, ctl_base = new["controller_server"]["ros__parameters"], base["controller_server"]["ros__parameters"]
for name, block in ctl_new.items():
    if block == ctl_base.get(name):
        continue
    if not isinstance(block, dict) or not isinstance(ctl_base.get(name), dict):
        sys.exit(f"unexpected change outside a controller_server block: {name}")
    after.setdefault("controller_server", {"ros__parameters": {}})["ros__parameters"][name] = {
        k: v for k, v in block.items() if ctl_base[name].get(k) != v}
pl_new, pl_base = new["planner_server"]["ros__parameters"], base["planner_server"]["ros__parameters"]
changed = [k for k in set(pl_new) | set(pl_base) if pl_new.get(k) != pl_base.get(k)]
if set(changed) - {"GridBased"}:
    sys.exit(f"unexpected planner_server change: {changed}")
if changed:
    after["planner_server"] = {"ros__parameters": {"GridBased": pl_new["GridBased"]}}
if not after:
    sys.exit("nothing to override: give NAV_PROGRESS_S, MPPI_REGEN=1 or NAV_PLANNER")
out.write_text(yaml.safe_dump(after, sort_keys=True))
print(yaml.safe_dump(after, sort_keys=True), end="")
