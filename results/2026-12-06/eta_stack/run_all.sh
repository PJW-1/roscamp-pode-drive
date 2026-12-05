#!/usr/bin/env bash
# 갈래 4개 x 조건 4 x seed 1~20 = 320판. 저장소 뿌리에서: bash results/2026-12-06/eta_stack/run_all.sh
# Windows Python 3.12(Git Bash)에서 돌렸다. PYTHONUTF8=1은 한글 파일 읽기 때문.
set -e
HERE=results/2026-12-06/eta_stack
C="default no_cleaner d2_default d2_no_cleaner"
DEP="--set eta_depart_s=0.2 --set eta_depart_turn_rps=0.9"
export PYTHONUTF8=1
python $HERE/run_compare.py --root . --arm off -c $C --seeds 1-20 --jobs 4 --out $HERE/runs/runs_off.json
python $HERE/run_compare.py --root . --arm dep $DEP -c $C --seeds 1-20 --jobs 4 --out $HERE/runs/runs_dep.json
python $HERE/run_compare.py --root . --arm early --set work_early=true -c $C --seeds 1-20 --jobs 4 --out $HERE/runs/runs_early.json
python $HERE/run_compare.py --root . --arm early_dep --set work_early=true $DEP -c $C --seeds 1-20 --jobs 4 --out $HERE/runs/runs_early_dep.json
