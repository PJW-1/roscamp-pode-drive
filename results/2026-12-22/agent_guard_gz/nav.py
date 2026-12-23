#!/usr/bin/env python3
"""Nav2 덮어쓰기 yaml: 실물 make_params.py가 만드는 진행 검사 3.0 s · Smac 2D · AMCL alpha 0.05만 꺼낸다. nav.py <출력>"""
import os
import sys
import tempfile
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(os.environ["SRC"]) / "tools/real_pode"))
from make_params import AMCL_ALPHA_TARGETS, write_params  # noqa: E402

with tempfile.TemporaryDirectory() as tmp:
    path, _ = write_params(0.12, Path(tmp), progress_s="3.0", planner="smac2d")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
p = "ros__parameters"
Path(sys.argv[1]).write_text(yaml.safe_dump({
    "controller_server": {p: {"progress_checker": data["controller_server"][p]["progress_checker"]}},
    "planner_server": {p: {"GridBased": data["planner_server"][p]["GridBased"]}},
    "amcl": {p: {t[-1]: 0.05 for t in AMCL_ALPHA_TARGETS}}}))
