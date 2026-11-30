"""summarize.py 판정: 짝 바퀴가 3개 미만이면 판정하지 않는다."""
import pathlib
import subprocess
import sys

SCRIPT = (pathlib.Path(__file__).resolve().parents[2]
          / "docs" / "pode_fsm_cpu_2026-11-27" / "summarize.py")


def _rounds(tmp_path, rows):
    lines = []
    for r, label, cpu in rows:
        key = f"r{r}_stop_{label}"
        lines.append(f"{key}: pode_fsm CPU {cpu} % over 60 s")
    path = tmp_path / "rounds.txt"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def _run(path):
    out = subprocess.run([sys.executable, str(SCRIPT), str(path)],
                         capture_output=True, text=True, check=True)
    return out.stdout


def test_two_pairs_give_no_verdict(tmp_path):
    path = _rounds(tmp_path, [(1, "main", 10.0), (2, "main", 10.2),
                              (1, "p12", 8.0), (2, "p12", 8.1)])
    out = _run(path)
    line = next(x for x in out.splitlines() if " p12 " in x)
    assert "판정 불가" in line
    assert "2SE 넘게" not in line


def test_no_main_gives_no_verdict(tmp_path):
    path = _rounds(tmp_path, [(1, "p12", 8.0), (2, "p12", 8.1), (3, "p12", 8.2)])
    line = next(x for x in _run(path).splitlines() if " p12 " in x)
    assert "판정 불가" in line


def test_no_common_round_gives_no_verdict(tmp_path):
    path = _rounds(tmp_path, [(1, "main", 10.0), (2, "main", 10.2),
                              (3, "p12", 8.0), (4, "p12", 8.1)])
    line = next(x for x in _run(path).splitlines() if " p12 " in x)
    assert "판정 불가" in line


def test_three_pairs_give_a_verdict(tmp_path):
    path = _rounds(tmp_path, [(1, "main", 10.0), (2, "main", 10.2), (3, "main", 9.9),
                              (1, "p12", 8.0), (2, "p12", 8.1), (3, "p12", 8.2)])
    out = _run(path)
    line = next(x for x in out.splitlines() if " p12 " in x)
    assert "2SE 넘게 줄었다" in line
