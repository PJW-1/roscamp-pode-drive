#!/usr/bin/env python3
"""Nav2 덮어쓰기 yaml. nav_values.py <AMCL_ALPHA> <출력>: 실물 make_params.py와 같은 값(AMCL alpha1 ~ 4)."""
import os
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(os.environ["SRC"]) / "tools/real_pode"))
from make_params import AMCL_ALPHA_TARGETS, checked_amcl_alpha  # noqa: E402

alpha = checked_amcl_alpha(sys.argv[1])
Path(sys.argv[2]).write_text(yaml.safe_dump({"amcl": {"ros__parameters": {t[-1]: alpha for t in AMCL_ALPHA_TARGETS}}}))
