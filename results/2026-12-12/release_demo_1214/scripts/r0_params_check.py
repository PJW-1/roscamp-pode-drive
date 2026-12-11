#!/usr/bin/env python3
"""R0 프로필 파라미터 확인(README 0절 R0). ros2 launch 없이 진짜 fleet_core.common.params.load_params로 읽는다.

    r0_params_check.py <원본 fleet_params.yaml> <사본> [--json <파일>]   끝 코드 0 합격, 4 불합격

합격: 사본이 load_params를 지나고, 원본과 값이 다른 키가 clean_edge_every · clean_edge_corner_radius_m · clean_max_laps
안이며, clean_edge_every 1 · clean_edge_corner_radius_m 0.12 · clean_max_laps 1이고, 앞의 둘은 실제로 원본과 다르다(원본이
이미 그 값이면 프로필이 아무것도 바꾸지 않은 것). clean_max_laps 1은 fleet_params.sh가 CLEAN_MAX_LAPS가 비었을 때 쓰는
값이다(demo_1214.conf는 이 키를 주지 않는다).
동기화 없는 release(README 0.7): main의 fleet_params.yaml에는 dock_front 키가 없고 fleet_params.sh는 키가 없으면 파일을
그대로 둔다. 그래서 dock_front는 원본 · 사본 어느 줄에도, load_params 결과에도 없어야 한다.
줄 단위 비교도 한다: 줄 수가 같고, 바뀐 줄의 키가 위 셋 안이다.
"""
from __future__ import annotations

import json
import sys
from dataclasses import asdict
from pathlib import Path

WANT = {"clean_edge_every": 1, "clean_edge_corner_radius_m": 0.12, "clean_max_laps": 1}
MUST_CHANGE = ("clean_edge_every", "clean_edge_corner_radius_m")
ABSENT = "dock_front"  # 동기화 없는 release(README 0.7): 원본 · 사본 · load_params 결과 어디에도 없다


def same(got, want) -> bool:
    """bool은 bool로, 정수는 정수로, 실수는 수(0.12 == 0.12)로 견준다."""
    if isinstance(want, bool) or isinstance(got, bool):
        return got is want
    if isinstance(want, float):
        return isinstance(got, (int, float)) and got == want
    return type(got) is type(want) and got == want


def check(src: Path, copy: Path, load_params) -> dict:
    out: dict = {"item": "R0 params", "source": str(src), "copy": str(copy), "items": {}}
    try:
        a, b = asdict(load_params(src)), asdict(load_params(copy))
    except Exception as exc:  # 로더가 거절하면 불합격
        out["items"]["copy loads with load_params"] = False
        out["error"] = repr(exc)
        out["verdict"] = "FAIL"
        return out
    out["items"]["copy loads with load_params"] = True
    diff = {k: [a[k], b[k]] for k in a if a[k] != b[k]}
    out["diff"] = diff
    out["items"]["only the three keys differ"] = set(diff) <= set(WANT)
    out["items"]["values are the demo values"] = all(same(b.get(k), v) for k, v in WANT.items())
    out["items"]["clean_edge_every, corner radius actually change"] = all(k in diff for k in MUST_CHANGE)
    la = src.read_text(encoding="utf-8").splitlines()
    lb = copy.read_text(encoding="utf-8").splitlines()
    changed = [y.split(":", 1)[0] for x, y in zip(la, lb) if x != y]
    out["changed_lines"] = changed
    out["items"]["same line count, changed lines only the three keys"] = len(la) == len(lb) and set(changed) <= set(WANT)
    out["items"]["dock_front absent from source and copy"] = ABSENT not in a and ABSENT not in b and not any(
        ln.split(":", 1)[0].strip() == ABSENT for ln in la + lb)
    out["verdict"] = "PASS" if all(out["items"].values()) else "FAIL"
    return out


def main(argv: list[str]) -> int:
    from fleet_core.common.params import load_params
    import fleet_core
    r = check(Path(argv[0]), Path(argv[1]), load_params)
    r["fleet_core"] = fleet_core.__file__
    if "--json" in argv:
        Path(argv[argv.index("--json") + 1]).write_text(json.dumps(r, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(r, ensure_ascii=False))
    return 0 if r["verdict"] == "PASS" else 4


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
