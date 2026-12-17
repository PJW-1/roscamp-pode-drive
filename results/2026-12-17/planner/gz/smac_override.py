#!/usr/bin/env python3
"""Smac 2D 시뮬 덮어쓰기 yaml을 만든다: smac_override.py <벌점> <출력>. 값은 tools/real_pode/make_params.py SMAC2D 그대로, 벌점만 바꾼다."""
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/real_pode"))
from make_params import SMAC2D, SMAC2D_PLUGIN  # noqa: E402

grid = {**SMAC2D, "plugin": SMAC2D_PLUGIN, "cost_travel_multiplier": float(sys.argv[1]),
        "tolerance": 0.05, "allow_unknown": True}
Path(sys.argv[2]).write_text(yaml.safe_dump({"planner_server": {"ros__parameters": {"GridBased": grid}}}))
