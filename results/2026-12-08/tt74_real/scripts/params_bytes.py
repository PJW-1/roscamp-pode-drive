"""P2 확인: regen 끔이면 nav2.launch.py가 만든 파라미터 파일이 P1 묶음(정착 v3 묶음 abed8b8b)과 바이트까지 같은지 본다.
  source /opt/ros/jazzy/setup.bash; source <빌드>/install/setup.bash
  python3 params_bytes.py --p1 <abed8b8b의 pode/pode_nav_config/launch 사본 폴더> --out <결과 json>
- 두 판의 WithOverlays를 같은 원본(설치된 pode_nav_config의 params/nav2_params.yaml, 기본 회피 파일)으로 돌려
  나온 임시 yaml을 바이트로 견준다. 켬이면 다른 줄이 regenerate_noises 둘뿐인지도 본다.
"""
import argparse
import difflib
import importlib.util
import json
import sys
from pathlib import Path

import launch

HERE = Path(__file__).resolve().parent
NEW = HERE.parents[3] / "pode" / "pode_nav_config" / "launch"


def load(folder: Path, name: str):
    sys.path.insert(0, str(folder))
    for m in ("pode_nav_params",):
        sys.modules.pop(m, None)
    spec = importlib.util.spec_from_file_location(name, folder / "nav2.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    sys.path.pop(0)
    return mod


def make(mod, flags: dict, regen=None) -> bytes:
    src = str(mod.SHARE / "params" / "nav2_params.yaml")
    from ament_index_python.packages import get_package_share_directory
    avoid = str(Path(get_package_share_directory(mod.AVOIDANCE_PACKAGE)) / mod.AVOIDANCE_PARAMS)
    args = [src, avoid, "", "false", "", "false", "false", "false", flags["mppi_g"], flags["mppi_g_settle"]]
    if regen is not None:
        args.append(regen)
    path = mod.WithOverlays(*args).perform(launch.LaunchContext())
    data = Path(path).read_bytes()
    Path(path).unlink()
    return data


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--p1", required=True, type=Path)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    p1 = load(a.p1, "nav2_p1")
    p1_bytes = {}
    cases = {"default": {"mppi_g": "false", "mppi_g_settle": "false"},
             "g": {"mppi_g": "true", "mppi_g_settle": "false"},
             "g_settle": {"mppi_g": "true", "mppi_g_settle": "true"}}
    for k, f in cases.items():
        p1_bytes[k] = make(p1, f)
    new = load(NEW, "nav2_new")
    res = {}
    for k, f in cases.items():
        off = make(new, f, "false")
        res[k] = {"bytes": len(off), "regen_off_same_as_p1": off == p1_bytes[k]}
        if f["mppi_g"] == "true":
            on = make(new, f, "true").decode().splitlines()
            diff = [x for x in difflib.unified_diff(off.decode().splitlines(), on, lineterm="", n=0)
                    if x[:1] in "+-" and not x.startswith(("+++", "---"))]
            res[k]["regen_on_diff"] = diff
    print(json.dumps(res, ensure_ascii=False, indent=1))
    if a.out:
        a.out.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    ok = all(v["regen_off_same_as_p1"] for v in res.values())
    ok = ok and all(v.get("regen_on_diff", ["-      regenerate_noises: false", "+      regenerate_noises: true"] * 2)
                    == ["-      regenerate_noises: false", "+      regenerate_noises: true"] * 2 for v in res.values())
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
