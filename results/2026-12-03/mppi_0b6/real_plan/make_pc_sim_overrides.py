"""PC 시뮬 미리 돌리기용 nav_overrides: 실물 Nav2 설정에 with_mppi_g를 적용한 controller 목록과 두 블록만 뽑는다.
  python3 make_pc_sim_overrides.py --out overrides.yaml
- 시뮬 one_pode.launch.py가 이 파일을 실물 설정 위에 덮는다. controller 이름은 실물과 같은 FollowPathMPPI · FollowPathMPPI_G.
"""
import argparse
import copy
import importlib.util
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
CFG = REPO / "pode" / "pode_nav_config"
NAMES = ("FollowPathMPPI", "FollowPathMPPI_G")


def _owners():
    spec = importlib.util.spec_from_file_location("pode_nav_params", CFG / "launch" / "pode_nav_params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def overrides() -> dict:
    owners = _owners()
    data = yaml.safe_load((CFG / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))
    avoid = yaml.safe_load((REPO / "pode" / "pode_avoidance" / "params" / "avoidance.yaml")
                           .read_text(encoding="utf-8"))
    owners.with_avoidance(data, avoid)
    ctl = owners.with_mppi_g(data)["controller_server"]["ros__parameters"]
    out = {"controller_plugins": list(ctl["controller_plugins"])}
    out.update({n: copy.deepcopy(ctl[n]) for n in NAMES})
    return {"controller_server": {"ros__parameters": out}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, type=Path)
    a = ap.parse_args(argv)
    a.out.write_text("# make_pc_sim_overrides.py가 만든다(with_mppi_g). 손으로 고치지 않는다\n"
                     + yaml.safe_dump(overrides(), sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"overrides -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
