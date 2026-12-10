"""nav 덮어쓰기 파일에 나오는 pluginlib 클래스가 설치본에 모두 등록됐는지 본다(Gazebo 없이, ROS import 없이).
  python3 check_plugins.py OVERRIDES.yaml [--prefixes P1:P2:...] [--need-prefix PREFIX PKG ...]
- 클래스: controller_server 아래 controller 블록의 plugin · primary_controller · timed_controller · inner_controller
  (기반 패키지 nav2_core)와, 블록의 critics 목록(mppi::critics::<이름>, 기반 패키지 nav2_mppi_controller).
  goal · progress checker 블록의 plugin도 nav2_core로 본다. --sim-merge면 덮어쓰기 파일 대신 시뮬이 쓸 합친 설정
  (실물 nav2_params + 회피 파일의 FollowPathGoal + 덮어쓰기)의 controller_server 전체를 본다.
- 등록: prefix마다 share/ament_index/resource_index/<기반>__pluginlib__plugin/<패키지> 파일이 가리키는 plugin xml에
  그 class type이 있고, xml의 library path에 맞는 lib/lib<path>.so가 있어야 한다. prefix는 앞에서부터 찾는다
  (AMENT_PREFIX_PATH 순서와 같다).
- --need-prefix PREFIX PKG...: 그 패키지들의 클래스가 반드시 그 폴더 아래 prefix에서 찾아져야 한다
  (colcon install 폴더 확인용. 패키지마다 install/<패키지> prefix가 따로 있다).
- 하나라도 없으면 1로 끝난다.
"""
from __future__ import annotations

import argparse
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

SHIM_KEYS = ("plugin", "primary_controller", "timed_controller", "inner_controller")
CRITIC_NS = "mppi::critics::"


def classes_of(data: dict) -> dict[str, str]:
    """{class type: 기반 패키지}."""
    params = ((data or {}).get("controller_server") or {}).get("ros__parameters") or {}
    out = {}
    for block in params.values():
        if not isinstance(block, dict):
            continue
        for key in SHIM_KEYS:
            if isinstance(block.get(key), str) and block[key]:
                out[block[key]] = "nav2_core"
        for critic in block.get("critics") or []:
            out[CRITIC_NS + critic] = "nav2_mppi_controller"
    return out


def registered(prefixes: list[Path], base: str) -> dict[str, tuple[Path, str, Path]]:
    """{class type: (prefix, 패키지, 라이브러리 파일)}. 앞 prefix가 이긴다."""
    found = {}
    for prefix in prefixes:
        index = prefix / "share" / "ament_index" / "resource_index" / f"{base}__pluginlib__plugin"
        if not index.is_dir():
            continue
        for marker in sorted(index.iterdir()):
            for rel in marker.read_text(encoding="utf-8").split():
                xml = prefix / rel
                if not xml.is_file():
                    continue
                root = ET.parse(xml).getroot()
                libs = [root] if root.tag == "library" else root.findall("library")
                for lib in libs:
                    so = prefix / "lib" / f"lib{lib.get('path')}.so"
                    for cls in lib.findall("class"):
                        name = cls.get("type") or cls.get("name")
                        if name and name not in found and so.is_file():
                            found[name] = (prefix, marker.name, so)
    return found


def check(data: dict, prefixes: list[Path], need: tuple[Path, list[str]] | None = None):
    """(줄 목록, 모두 됐는가)."""
    want = classes_of(data)
    regs = {base: registered(prefixes, base) for base in set(want.values())}
    lines, ok = [], True
    for cls, base in sorted(want.items()):
        hit = regs[base].get(cls)
        if hit is None:
            lines.append(f"MISSING {cls} (base {base})")
            ok = False
            continue
        prefix, pkg, so = hit
        bad = need is not None and pkg in need[1] and not prefix.resolve().is_relative_to(need[0].resolve())
        if bad:
            ok = False
        lines.append(f"{'WRONG_PREFIX' if bad else 'ok'} {cls} <- {pkg} {so}")
    if need is not None:
        for pkg in need[1]:
            if not any(h[1] == pkg for r in regs.values() for h in r.values()):
                lines.append(f"MISSING package {pkg} in any {sorted(regs)} index")
                ok = False
    return lines, ok


def sim_merged(overrides: dict) -> dict:
    """시뮬 launch와 같은 방법(launch_parts.sim_nav_params, mppi_auto:=false)으로 실물 Nav2 설정 + 회피 파일 + 덮어쓰기를
    합친 설정. 설치된 fleet_gz_sim이 필요하다(ROS 환경을 source한 셸)."""
    import tempfile

    from fleet_gz_sim import launch_parts as lp
    base = lp.share("pode_nav_config") / "params" / "nav2_params.yaml"
    with tempfile.TemporaryDirectory() as d:
        out = lp.sim_nav_params(base, Path(d) / "nav.yaml", overrides=overrides,
                                avoidance=lp.avoidance_file(), auto_mppi=False)
        return yaml.safe_load(out.read_text(encoding="utf-8"))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("overrides", type=Path)
    ap.add_argument("--prefixes", default=os.environ.get("AMENT_PREFIX_PATH", ""))
    ap.add_argument("--need-prefix", nargs="+", metavar="X")
    ap.add_argument("--sim-merge", action="store_true",
                    help="덮어쓰기만이 아니라 시뮬이 실제로 쓸 합친 controller_server 설정 전체(RPP, checker 포함)를 본다")
    a = ap.parse_args(argv)
    prefixes = [Path(p) for p in a.prefixes.split(os.pathsep) if p]
    need = (Path(a.need_prefix[0]), a.need_prefix[1:]) if a.need_prefix else None
    data = yaml.safe_load(a.overrides.read_text(encoding="utf-8"))
    if a.sim_merge:
        data = sim_merged(data)
    lines, ok = check(data, prefixes, need)
    print("\n".join(lines))
    print(f"{'ALL REGISTERED' if ok else 'NOT OK'}: {len(classes_of(data))} classes, {len(prefixes)} prefixes")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
