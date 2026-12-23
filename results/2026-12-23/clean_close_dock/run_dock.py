#!/usr/bin/env python3
"""clean_close_skip_dock 켬 · 끔 헤드리스 비교. 12-18 clean_fixes/run_fixes.py의 판 · 표 · 판정을 그대로 쓰고 칸 · 설정만 바꾼다.

    python3 run_dock.py --seeds 401-420 --out verdict_401 --jobs 6
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "2026-12-18/clean_fixes"))
import run_fixes as rf  # noqa: E402

rf.HERE = HERE
rf.CELLS.clear()
rf.CELLS.update({"끔": {}, "켬": {"clean_close_skip_dock": True},
                 "셋 다 켬": {"clean_close_skip_dock": True, "start_settle_s": 5.0}})
if __name__ == "__main__":
    rf.main()
