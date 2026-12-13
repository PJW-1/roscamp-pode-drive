#!/usr/bin/env python3
"""R0 프로필 파라미터 확인(README 0절 R0). ros2 launch 없이 진짜 fleet_core.common.params.load_params로 읽는다.

    r0_params_check.py <원본 fleet_params.yaml> <사본> [--json <파일>]   끝 코드 0 합격, 4 불합격

합격: 사본이 load_params를 지나고, 원본과 값이 다른 키가 정확히 아래 WANT의 키 안이며, 값이 WANT와 같고, MUST_CHANGE의 셋
(dock_front · dock_exit_replan · clean_avoid)은 실제로 원본과 다르다(원본이 이미 그 값이면 프로필이 아무것도 바꾸지 않은 것).
월요일 값(사용자 12-13 23:45): dock_front false · clean_edge_every 0 · clean_edge_corner_radius_m 0 · clean_max_laps 1 ·
dock_exit_replan true · clean_avoid true. 가장자리 바퀴는 창 1 동쪽 끝 벽 고침이 판에서 합격하기 전까지 0(원호도 0)이라
원본 기본값과 같아 "실제로 바뀜"에서 뺐다(값이 0인지는 그대로 본다). 고침이 들어가면 1 · 0.12로 되돌리고 MUST_CHANGE에 다시 넣는다.
dock_exit_replan은 release `ccb6c0993`(12-13 17시)부터, clean_avoid는 release clean_avoid 합치기(12-13 밤)부터 프로필이 켠다.
clean_max_laps 1은 fleet_params.sh가 CLEAN_MAX_LAPS가 비었을 때 쓰는 값이다(demo_1214.conf는 이 키를 주지 않는다).
줄 단위 비교도 한다: 줄 수가 같고, 바뀐 줄의 키가 WANT 안이다.
"""
from __future__ import annotations

import json
import sys
from dataclasses import asdict
from pathlib import Path

WANT = {"dock_front": False, "clean_edge_every": 0, "clean_edge_corner_radius_m": 0.0, "clean_max_laps": 1,
        "dock_exit_replan": True, "clean_avoid": True}
MUST_CHANGE = ("dock_front", "dock_exit_replan", "clean_avoid")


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
    out["items"]["only the demo keys differ"] = set(diff) <= set(WANT)
    out["items"]["values are the demo values"] = all(same(b.get(k), v) for k, v in WANT.items())
    out["items"]["dock_front, dock_exit_replan, clean_avoid actually change"] = all(k in diff for k in MUST_CHANGE)
    la = src.read_text(encoding="utf-8").splitlines()
    lb = copy.read_text(encoding="utf-8").splitlines()
    changed = [y.split(":", 1)[0] for x, y in zip(la, lb) if x != y]
    out["changed_lines"] = changed
    out["items"]["same line count, changed lines only the demo keys"] = len(la) == len(lb) and set(changed) <= set(WANT)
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
