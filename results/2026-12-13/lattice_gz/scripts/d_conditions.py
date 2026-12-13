#!/usr/bin/env python3
"""C의 조건 기록기(record_conditions.py)를 Lattice 칸에 쓴다: 칸 이름 __lattice의 계획기는 GoalRelaxPlanner다.
쓰는 법은 record_conditions.py와 같다(watch / table)."""
import sys
from pathlib import Path

C = Path(__file__).resolve().parents[2] / "a3g_smac2d_real" / "scripts"
sys.path.insert(0, str(C))
import record_conditions as rc  # noqa: E402

rc.PLUGIN["lattice"] = "pode_goal_relax::GoalRelaxPlanner"

if __name__ == "__main__":
    raise SystemExit(rc.main())
