#!/usr/bin/env python3
"""감속 회전 구간 판 전 확인(docs/turn_band_shim_2026-12-12.md 5 · 6절). Gazebo를 띄우지 않는다.
  python3 tb_check.py [--install ~/gg_build/turnband/install]
확인: (1) 덮어쓰기 mppi_turnband.yaml의 A3g 블록이 mppi_a3h.yaml의 A3g 블록과 같다
(2) _tb 블록은 A3g에 설계 1.3절의 네 줄만 다르다 (3) 바깥 RotationShim 문턱 = 구간 위 끝 75°
(4) --install이 있으면 설치본에 pode_turn_band 플러그인 설명 파일과 라이브러리가 있다.
하나라도 아니면 1을 돌려 판을 시작하지 않는다.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
OVR = REPO / "sim" / "fleet_gz_sim" / "nav_overrides"
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
TB = A3G + "_tb"
TB_KEYS = {"primary_controller": "pode_turn_band::TurnBandShim", "angular_dist_threshold": 1.309,
           "turn_band_inner_controller": "pode_timing_shim::TimingShim", "turn_band_enabled": True}
MAX_DEG = 75.0  # TurnBandShim turn_band_max_deg 기본값


def blocks(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]


def alias_errors(path: Path) -> list[str]:
    """YAML 앵커 · 별칭이 있으면 오류. gz.launch.py가 덮어쓰기를 safe_dump로 다시 쓸 때 별칭이 남고 rcl이 거절한다."""
    n = sum(isinstance(t, (yaml.AnchorToken, yaml.AliasToken)) for t in yaml.scan(path.read_text(encoding="utf-8")))
    return [f"{path.name}: {n} YAML anchor/alias tokens (rcl refuses params files with aliasing)"] if n else []


def override_errors(tb_file: Path = OVR / "mppi_turnband.yaml", a3h_file: Path = OVR / "mppi_a3h.yaml") -> list[str]:
    err = alias_errors(tb_file)
    p, ref = blocks(tb_file), blocks(a3h_file)
    if p.get(A3G) != ref.get(A3G):
        err.append(f"{tb_file.name}: A3g block differs from {a3h_file.name}")
    tb = p.get(TB)
    if tb is None:
        return err + [f"{tb_file.name}: no {TB} block"]
    for k, v in TB_KEYS.items():
        if tb.get(k) != v:
            err.append(f"{TB}.{k} = {tb.get(k)!r}, want {v!r}")
    extra = {k for k in set(tb) | set(ref[A3G]) if k not in TB_KEYS and tb.get(k) != ref[A3G].get(k)}
    if extra:
        err.append(f"{TB} differs from A3g outside the four turn band keys: {sorted(extra)}")
    if abs(tb.get("angular_dist_threshold", 0.0) - math.radians(tb.get("turn_band_max_deg", MAX_DEG))) > 1e-3:
        err.append("angular_dist_threshold does not match turn_band_max_deg")
    for c in (A3G, TB, "FollowPathGoal"):
        if c not in p.get("controller_plugins", []):
            err.append(f"controller_plugins lacks {c}")
    return err


def install_errors(install: Path) -> list[str]:
    share = install / "pode_turn_band" / "share" / "pode_turn_band" / "turn_band_plugin.xml"
    lib = install / "pode_turn_band" / "lib" / "libpode_turn_band_plugin.so"
    return [f"missing {x}" for x in (share, lib) if not x.is_file()]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--install", type=Path)
    a = ap.parse_args(argv)
    err = override_errors() + (install_errors(a.install) if a.install else [])
    for e in err:
        print("tb_check:", e)
    print("tb_check: OK" if not err else "tb_check: FAIL")
    return 1 if err else 0


if __name__ == "__main__":
    sys.exit(main())
