#!/usr/bin/env python3
"""운반 로봇 Nav2 뒤 덮어쓰기 yaml. nav_after.py <NAV_PROGRESS_S 또는 빈 값> <MPPI_REGEN 0|1|빈 값> <출력>
실물 make_params.py가 같은 스위치로 바꾸는 controller_server 값만 그대로 꺼낸다(A3g 블록을 더한 사본 둘의 차이).
시뮬은 이 파일을 controller 블록을 더한 뒤에 덮는다(gz.launch.py transport_nav_after, sim_mppi.patch)."""
import os
import sys
import tempfile
from pathlib import Path

import yaml

SRC = Path(os.environ.get("SRC") or Path(__file__).resolve().parents[4])
sys.path.insert(0, str(SRC / "tools/real_pode"))
from make_params import write_params  # noqa: E402

progress, regen, out = sys.argv[1], sys.argv[2], Path(sys.argv[3])
if regen not in ("", "0", "1"):
    sys.exit(f"MPPI_REGEN must be 0 or 1, got {regen!r}")
with tempfile.TemporaryDirectory() as tmp:
    def ctl(**kw):
        path, _ = write_params(0.12, Path(tmp) / str(len(kw)), nav_ctl="a3g", **kw)
        return yaml.safe_load(path.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]
    base = ctl()
    new = ctl(progress_s=progress or None, mppi_regen=regen == "1")
after = {}
for name, block in new.items():
    if block == base.get(name):
        continue
    if not isinstance(block, dict) or not isinstance(base.get(name), dict):
        sys.exit(f"unexpected change outside a controller_server block: {name}")
    after[name] = {k: v for k, v in block.items() if base[name].get(k) != v}
if not after:
    sys.exit("nothing to override: give NAV_PROGRESS_S or MPPI_REGEN=1")
out.write_text(yaml.safe_dump({"controller_server": {"ros__parameters": after}}, sort_keys=True))
print(yaml.safe_dump(after, sort_keys=True), end="")
