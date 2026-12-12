"""cs_judge.py를 옛 H4 판 폴더(진짜 bag) 그대로에 돌린다. ROS와 설치본을 source한 WSL 셸에서, OLD_H4_RUN이 있을 때만.
  OLD_H4_RUN=~/gz_runs/s1212h4b/h4/3_on OLD_H4_DOMAIN=87 python3 -m pytest -q test_old_run.py
옛 판 폴더는 읽기만 한다(임시 폴더에 run1로 복사해 판정한다)."""
from __future__ import annotations

import json
import os
import shutil
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
OLD = os.environ.get("OLD_H4_RUN")
pytestmark = pytest.mark.skipif(not OLD or not Path(OLD).expanduser().is_dir(), reason="OLD_H4_RUN not given")


def test_old_h4_run_is_judged_end_to_end(tmp_path):
    import cs_judge as cj
    src = Path(OLD).expanduser()
    d = tmp_path / "run1"
    shutil.copytree(src, d, ignore=shutil.ignore_patterns("judge_one.*", "dock.*", "g4_run.json"))
    (d / "cs_meta.json").write_text(json.dumps({"domain": int(os.environ.get("OLD_H4_DOMAIN", "87"))}))
    r = cj.judge_run(d, cj.RealAnalysis())
    print(json.dumps({k: v for k, v in r.items() if k != "row"}, ensure_ascii=False, default=str))
    sp = json.loads((d / "side_pass.json").read_text())
    print("side pass candidates:", json.dumps(sp["candidates"], default=str))
    assert r["status"] == "valid" and r["undetermined"] == []
    assert set(r["items"]) == set(cj.EIGHT) and all(v in (True, False) for v in r["items"].values())
    assert set(r["dock"]) == {"D1", "D2", "D3"} and r["blocked"] in (True, False)
    assert isinstance(r["side_pass_n"], int)
    # 옛 판(g4_queue가 낸 g4_run.json)과 같은 까닭이 나와야 한다: 판정 코드를 다시 쓰지 않고 불렀다는 확인
    old = json.loads((src / "g4_run.json").read_text())
    new = json.loads((d / "g4_run.json").read_text())
    assert sorted(new["reasons"]) == sorted(old["reasons"]) and new["cleaner_o_in_s"] == old["cleaner_o_in_s"]
