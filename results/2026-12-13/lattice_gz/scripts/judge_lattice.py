#!/usr/bin/env python3
"""D4 판정: 12-12 judge.py를 그대로 쓰고, 비교 설정만 Smac 2D 칸(__smac2d) 대신 Lattice 칸(__lattice)으로 바꾼다.
  python3 judge_lattice.py --root <__navfn 칸과 __lattice 칸이 함께 있는 폴더> --out <결과 폴더>
판정 규칙 · 문턱 · 끝 코드는 judge.py 그대로다. summary.md · summary.json의 'Smac 2D'는 'Lattice'로 바꿔 쓴다."""
import importlib.util
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
_J = REPO / "results/2026-12-12/a3g_smac2d/scripts/judge.py"
sys.path.insert(0, str(_J.parent))
# judge.py를 자기 사본으로 읽는다: 아래 값 바꾸기가 같은 프로세스의 `import judge`(12-12 시험 등)에 새지 않게
_spec = importlib.util.spec_from_file_location("judge_for_lattice", _J)
judge = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = judge
_spec.loader.exec_module(judge)

judge.SMAC = "lattice"
judge.SETTINGS = (judge.NAVFN, judge.SMAC)
judge.LABEL = {judge.NAVFN: "A3g + NavFn", judge.SMAC: "A3g + Lattice"}
_report = judge.report
judge.report = lambda cells, res: _report(cells, res).replace("Smac 2D", "Lattice")



def main(argv=None) -> int:
    rc = judge.main(argv)
    import argparse
    ap = argparse.ArgumentParser(add_help=False)  # judge.py와 같은 규칙으로 --out을 읽는다(--out=경로, 마지막 값)
    ap.add_argument("--out", type=Path)
    out = ap.parse_known_args(sys.argv[1:] if argv is None else argv)[0].out
    if out is not None:  # summary.json의 사유 글도 Lattice로(판정 값은 이 글과 무관)
        f = out / "summary.json"
        if f.exists():
            f.write_text(f.read_text(encoding="utf-8").replace("Smac 2D", "Lattice"), encoding="utf-8")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
