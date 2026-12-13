"""judge_lattice.py는 12-12 judge.py를 자기 사본으로 읽는다: 같은 프로세스의 judge.py 사용자(12-12 시험 등)를 바꾸지 않는다."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
S12 = HERE.parents[2] / "2026-12-12/a3g_smac2d/scripts"
sys.path.insert(0, str(S12))
sys.path.insert(0, str(HERE))
import judge  # noqa: E402
import judge_lattice  # noqa: E402


def test_import_leaves_the_12_12_judge_alone():
    assert judge.SMAC == "smac2d"
    assert judge.SETTINGS == (judge.NAVFN, "smac2d")
    assert judge_lattice.judge is not judge
    assert judge_lattice.judge.SMAC == "lattice"
    assert judge_lattice.judge.SETTINGS == (judge.NAVFN, "lattice")
