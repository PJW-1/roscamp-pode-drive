#!/usr/bin/env python3
"""clean_share H4 판의 관제 파라미터 파일을 만든다(설치본을 source한 셸에서).

    make_params.py <원본 fleet_params.yaml> <만들 파일> [--laps N]

- 설치본 fleet_core.common.params.FleetParams에 clean_share 필드가 없으면 아무것도 쓰지 않고 끝 코드 3.
- 원본 줄을 그대로 두고 `clean_share:` 줄이 있으면 값만 true로, 없으면 끝에 `clean_share: true`를 더한다.
  `clean_max_laps: 0`은 N(기본 1, run_h4.sh H4_CLEAN_MAX_LAPS와 같음: 청소 로봇이 첫 바퀴 뒤 집에 서서 판이 스스로 끝남)으로.
- 진짜 load_params로 두 파일을 읽어, 다른 키가 clean_share · clean_max_laps뿐이고 값이 true · N이며
  clean_band_from_plan이 true(H4 켬 판의 조건, run_h4.sh와 같음)인지 본다. 아니면 만든 파일을 지우고 끝 코드 1.
- 성공하면 다른 키를 JSON 한 줄로 찍고 끝 코드 0.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import asdict, fields
from pathlib import Path

KEY = "clean_share"
CHANGED = {KEY, "clean_max_laps"}


def has_field(params_mod) -> bool:
    return KEY in {f.name for f in fields(params_mod.FleetParams)}


def render(text: str, laps: int) -> str:
    """원본 yaml 글에서 clean_share를 true로(없으면 끝에 더함), clean_max_laps 0을 laps로."""
    out, n = re.subn(r"(?m)^clean_share:[ \t]*[^ \t#\n]+", "clean_share: true", text)
    if n > 1:
        raise ValueError(f"{KEY} appears {n} times in the source")
    if n == 0:
        out = out + ("" if out.endswith("\n") else "\n") + "clean_share: true\n"
    out, m = re.subn(r"(?m)^clean_max_laps:[ \t]*0(?=[ \t]|$)", f"clean_max_laps: {laps}", out)
    if m != 1:
        raise ValueError(f"expected one 'clean_max_laps: 0' line in the source, found {m}")
    return out


def check(params_mod, src: Path, dst: Path, laps: int) -> dict:
    a, b = asdict(params_mod.load_params(src)), asdict(params_mod.load_params(dst))
    diff = {k: (a[k], b[k]) for k in a if a[k] != b[k]}
    if not set(diff) <= CHANGED:
        raise ValueError(f"params copy differs in other keys: {diff}")
    if b[KEY] is not True or b["clean_max_laps"] != laps:
        raise ValueError(f"params copy has {KEY}={b[KEY]!r}, clean_max_laps={b['clean_max_laps']!r}")
    if b["clean_band_from_plan"] is not True:
        raise ValueError(f"params copy has clean_band_from_plan {b['clean_band_from_plan']!r}")
    return diff


def make(params_mod, src: Path, dst: Path, laps: int = 1) -> dict:
    if not has_field(params_mod):
        raise LookupError(f"installed FleetParams ({params_mod.__file__}) has no field {KEY}")
    dst.write_text(render(src.read_text(encoding="utf-8"), laps), encoding="utf-8")
    try:
        return check(params_mod, src, dst, laps)
    except Exception:
        dst.unlink(missing_ok=True)
        raise


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("src", type=Path)
    ap.add_argument("dst", type=Path)
    ap.add_argument("--laps", type=int, default=1)
    a = ap.parse_args()
    if not 1 <= a.laps <= 9:
        print("--laps must be 1..9", file=sys.stderr)
        return 2
    import fleet_core.common.params as params_mod
    try:
        diff = make(params_mod, a.src, a.dst, a.laps)
    except LookupError as exc:
        print(f"refuse: {exc}", file=sys.stderr)
        return 3
    except Exception as exc:
        print(f"params copy failed: {exc}", file=sys.stderr)
        return 1
    print(json.dumps({"params_module": params_mod.__file__, "diff": diff}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
