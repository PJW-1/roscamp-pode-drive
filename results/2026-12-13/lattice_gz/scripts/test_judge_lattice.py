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


def test_label_and_report_of_the_12_12_judge_stay():
    assert judge.LABEL == {judge.NAVFN: "A3g + NavFn", "smac2d": "A3g + Smac 2D"}
    assert judge.report is not judge_lattice.judge.report
    assert judge.report.__module__ == "judge"


def test_lattice_first_then_judge_in_a_fresh_process():
    import subprocess
    code = ("import sys; sys.path[:0] = [r'%s', r'%s']; import judge_lattice, judge; "
            "assert judge.SMAC == 'smac2d', judge.SMAC; assert judge.LABEL['smac2d'] == 'A3g + Smac 2D'; "
            "assert judge_lattice.judge.SMAC == 'lattice'" % (HERE, S12))
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr
