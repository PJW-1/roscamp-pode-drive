#!/usr/bin/env python3
"""칸의 Nav2 덮어쓰기 yaml. nav_values.py <AMCL_ALPHA> <출력> [Smac 2D 벌점]
실물 make_params.py와 같은 값: AMCL alpha1 ~ 4, 벌점을 주면 GridBased를 SMAC2D로(벌점만 바꿈)."""
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/real_pode"))
from make_params import AMCL_ALPHA_TARGETS, SMAC2D, SMAC2D_PLUGIN, checked_amcl_alpha  # noqa: E402

alpha = checked_amcl_alpha(sys.argv[1])
data = {"amcl": {"ros__parameters": {t[-1]: alpha for t in AMCL_ALPHA_TARGETS}}}
if len(sys.argv) > 3:
    data["planner_server"] = {"ros__parameters": {"GridBased": {
        **SMAC2D, "plugin": SMAC2D_PLUGIN, "cost_travel_multiplier": float(sys.argv[3]), "tolerance": 0.05, "allow_unknown": True}}}
Path(sys.argv[2]).write_text(yaml.safe_dump(data))
