#!/usr/bin/env bash
# 1단계 고침 2 판(2026-12-09 저녁, 기준 문서 6절): boxr 1~5(카트 상자), 그다음 lapr · lapm을 엇갈려 한 묶음에 돈다.
# 사용: flock ~/ros2camp/.heavy_run.lock bash run_stage1b.sh   판 폴더 $RUNS_DIR(기본 /home/ane/gz_runs/simplify1209/stage1b)
# 그 밖은 run_ahead.sh와 같다(DRY_RUN=1이면 할 일만 찍는다).
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
export RUNS_DIR=${RUNS_DIR:-/home/ane/gz_runs/simplify1209/stage1b}
export AHEAD_ORDER="boxr_1 boxr_2 boxr_3 boxr_4 boxr_5 lapr_1 lapm_1 lapm_2 lapr_2 lapr_3 lapm_3 lapr_4 lapr_5"
export AHEAD_GROUPS="G-R,G-LR"
exec bash "$HERE/run_ahead.sh" "$@"
