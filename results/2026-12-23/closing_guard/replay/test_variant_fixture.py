"""fixtures/closing_cases_variants.json(make_variant_fixture.py가 실물 c1b · c2c 구간으로 만듦)을 판정 사본에 다시 넣으면
기록된 hit가 그대로 나오는지, 그리고 자료가 C++ 이식 시험에 필요한 경우(모름 켬 · 끔, 가림 있음 · 없음, nan 레이, 가림이
걸림을 없애는 스텝)를 담는지.

실행: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_variant_fixture.py
"""
import json
from pathlib import Path

import numpy as np

from closing_guard import ClosingGuard, ClosingParams

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "closing_cases_variants.json"


def replay(sc, use_mask=True):
    par = dict(sc["params"])
    keep_nan = par.pop("unknown_no_return")
    g = ClosingGuard(ClosingParams(**par), keep_nan=keep_nan)
    out = []
    for st in sc["steps"]:
        rays = np.array(st["rays"], dtype=np.float32)
        rays[st["nan_rays"]] = np.nan
        mask = None
        if use_mask and st["mask"]:
            mask = np.zeros(rays.size, dtype=bool)
            mask[st["mask"]] = True
        out.append(g.add_scan(rays, st["origin"][0], st["origin"][1], st["yaw"], st["stamp"], st["stamp"], mask))
    return out


def test_recorded_hits_replay_exactly():
    f = json.loads(FIXTURE.read_text())
    assert 3 <= len(f["scenes"]) <= 5 and f["margin_flips"] == []
    for sc in f["scenes"]:
        assert len(sc["steps"]) <= 300
        assert replay(sc) == [st["hit"] for st in sc["steps"]], sc["name"]


def test_fixture_covers_the_cases_the_cpp_port_needs():
    f = json.loads(FIXTURE.read_text())
    sc = f["scenes"]
    assert {s["params"]["unknown_no_return"] for s in sc} == {True, False}
    masked = [s for s in sc if any(st["mask"] for st in s["steps"])]
    assert masked and len(masked) < len(sc)
    assert all(any(st["nan_rays"] for st in s["steps"]) for s in sc)
    assert all(st["rays"][k] == 0.0 for s in sc for st in s["steps"] for k in st["nan_rays"])
    assert all(any(st["hit"] for st in s["steps"]) for s in sc if not s["name"].endswith("wall_B"))
    # 가림을 빼면 걸림이 생기는 스텝이 가린 장면마다 있다(가림이 실제로 판정을 바꾼다)
    for s in masked:
        assert sum(replay(s, use_mask=False)) > sum(st["hit"] for st in s["steps"]), s["name"]
