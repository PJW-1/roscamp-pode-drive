import csv
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def _write(path, head, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def test_far_clearance_lands_in_the_open_ended_last_bin(tmp_path):
    # 라이다 최솟값이 9 m를 넘어도 마지막 칸(≥ 0.30 m)에 든다
    _write(tmp_path / "selector.csv", ["t", "controller"], [[0.0, "FollowPathGoal"]])
    _write(tmp_path / "scan_min.csv", ["t", "front", "left", "right", "all"], [[0.5, 10, 10, 10, 10.5]])
    _write(tmp_path / "cmd_vel.csv", ["t", "vx", "wz"], [[1.0, 0.1, 0.0]])
    run = subprocess.run([sys.executable, str(HERE / "speed_vs_clearance.py"), str(tmp_path)],
                         capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    assert run.stdout.splitlines()[1] == "RPP | - | - | - | - | 0.100 (1)"
