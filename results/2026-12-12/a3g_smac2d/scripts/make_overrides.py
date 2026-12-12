#!/usr/bin/env python3
"""두 설정의 시뮬 Nav2 덮어쓰기(nav_overrides)를 1214b 실물 스위치에서 그대로 뽑는다. ROS 없이 돈다.
  python3 make_overrides.py            # ../overrides/a3g_navfn.yaml, a3g_smac2d.yaml을 다시 쓴다
  python3 make_overrides.py --check    # 다시 만든 값이 저장된 파일과 같은지만 본다(다르면 1)
- 실물 사본은 tools/real_pode/make_params.py write_params(speed 0.12, nav_ctl a3g, planner navfn|smac2d)로 만든다
  (start.sh의 NAV_CTL=a3g NAV_PLANNER=... 와 같은 함수). 그 사본에서 controller 목록, A3g 블록, 전역 계획기
  GridBased 블록만 옮긴다. 다른 값은 시뮬 설정(sim_nav_params) 그대로다.
- 시뮬은 덮어쓰기를 깊이 합친다(launch_parts.merge). 그래서 Smac 2D 칸의 GridBased에는 NavFn 전용 키
  use_astar가 남는다(Smac 2D는 읽지 않는다). 실물 사본에는 그 키가 없다.
"""
import argparse
import sys
import tempfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
OUT = HERE.parent / "overrides"
sys.path.insert(0, str(REPO / "tools" / "real_pode"))
import make_params as mp  # noqa: E402

A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
SPEED = 0.12
PLANNERS = ("navfn", "smac2d")


def real_copy(planner: str) -> dict:
    with tempfile.TemporaryDirectory() as d:
        nav2, _avoid = mp.write_params(SPEED, d, nav_ctl="a3g", planner=planner)
        return yaml.safe_load(Path(nav2).read_text(encoding="utf-8"))


def overrides(planner: str) -> dict:
    data = real_copy(planner)
    ctl = data["controller_server"]["ros__parameters"]
    plan = data["planner_server"]["ros__parameters"]
    return {
        "controller_server": {"ros__parameters": {
            "controller_plugins": list(ctl["controller_plugins"]),
            A3G: ctl[A3G],
        }},
        "planner_server": {"ros__parameters": {"GridBased": plan["GridBased"]}},
    }


def text(planner: str) -> str:
    head = (f"# A3g + {'NavFn' if planner == 'navfn' else 'Smac 2D'} 시뮬 덮어쓰기. make_overrides.py가 "
            f"tools/real_pode/make_params.py(nav_ctl a3g, planner {planner}, speed {SPEED})로 만든다. 고치지 말고 다시 만든다\n")
    return head + yaml.safe_dump(overrides(planner), sort_keys=False, allow_unicode=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args(argv)
    bad = 0
    OUT.mkdir(parents=True, exist_ok=True)
    for p in PLANNERS:
        path = OUT / f"a3g_{p}.yaml"
        want = text(p)
        if a.check:
            if not path.is_file() or path.read_text(encoding="utf-8") != want:
                print(f"{path.name} differs from make_params.py", file=sys.stderr)
                bad = 1
        else:
            path.write_text(want, encoding="utf-8", newline="\n")
            print(path)
    return bad


if __name__ == "__main__":
    raise SystemExit(main())
