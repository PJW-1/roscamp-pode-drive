#!/usr/bin/env python3
"""D3 보기 판 기록 표(판정 아님): 12-12 judge.py의 판별 표 함수로 D3 두 칸의 판 행과 칸 요약을 출력한다.
  python3 d3_table.py --root <D3 결과 폴더>/sim
tb_pre 장면은 이 폴더의 scenes/, e3q2_cart_aisle은 12-12 장면 폴더를 쓴다(plan_d3.txt와 같음)."""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import judge_lattice  # noqa: E402  judge.SMAC = "lattice"로 맞춘다

judge = judge_lattice.judge
CELLS = (("tb_pre", HERE.parent / "scenes"), ("e3q2_cart_aisle", judge.SCENE_DIR))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    a = ap.parse_args(argv)
    for scene, scene_dir in CELLS:
        rows, info = judge.cell_rows(a.root, scene, judge.SMAC, scene_dir)
        s = judge.cell_stats({"rows": rows, "state": info["state"]})
        print(f"## {scene}__{judge.SMAC}\n")
        print("\n".join(judge.leg_table(rows)))
        print(f"\n상태 {info['state']}, 유효 {s['n']}판, 성공 {s['ok']}, 접촉 {judge.contact_txt(s)}판, "
              f"카트 {judge.cart_txt(s)} m, 10 s 멈춤 {s['blocked']}, 가던 중 회전 {s['turns']}, "
              f"평균 시간 {judge.f3(s['time_mean'], 2)} s\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
