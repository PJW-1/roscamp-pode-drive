#!/usr/bin/env python3
"""Smac 2D · NavFn 보기 판 덮어쓰기(사용자 12-13 15:55 지시 A2). 판정하는 판이 아니고 Gazebo로 보기만 한다.
  python3 make_planner_override.py <어제 덮어쓰기> <out>
어제 판 덮어쓰기(이 폴더의 a3g_navfn.yaml · a3g_smac2d.yaml = exp/a3g-smac2d-gz-2026-12-12 e7e66e84b의
results/2026-12-12/a3g_smac2d/overrides 사본)를 그대로 두고 amcl 블록만 더한다: SIM_AMCL이 덮는 키를 실물
nav2_params.yaml 값으로 다시 덮는다(watch_tb.sh TB_AMCL=real과 같은 방법). 쓴 파일이 원본 + amcl 블록과 같지 않으면 1.
"""
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import make_watch_override as mwo  # noqa: E402


def main(argv) -> int:
    src, out = Path(argv[1]), Path(argv[2])
    data = yaml.safe_load(src.read_text(encoding="utf-8"))
    if "amcl" in data:
        print(f"{src} already has an amcl block", file=sys.stderr)
        return 1
    want = {"ros__parameters": mwo.real_amcl()}
    data["amcl"] = want
    out.write_text(f"# 보기 판: {src.name} + amcl 실물 값(사용자 12-13 15:55 A2). make_planner_override.py가 만든다\n"
                   + yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    text = out.read_text(encoding="utf-8")
    back = yaml.safe_load(text)
    orig = yaml.safe_load(src.read_text(encoding="utf-8"))
    if back.pop("amcl") != want or back != orig or "&" in text or "*" in text.replace("**", ""):
        print("written override is not the source plus the amcl block (or has aliases)", file=sys.stderr)
        return 1
    print(f"override {out}: {src.name} + amcl {want['ros__parameters']}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
