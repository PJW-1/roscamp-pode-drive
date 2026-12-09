#!/usr/bin/env bash
# 2단계 줄 복귀 판(2026-12-09 저녁, 기준 문서 7절): boxj 1~5(카트 상자 + 줄 복귀).
# 사용: flock ~/ros2camp/.heavy_run.lock bash run_stage2.sh   판 폴더 $RUNS_DIR(기본 /home/ane/gz_runs/simplify1209/stage2)
# 그 밖은 run_ahead.sh와 같다(DRY_RUN=1이면 할 일만 찍는다).
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
export RUNS_DIR=${RUNS_DIR:-/home/ane/gz_runs/simplify1209/stage2}
export AHEAD_ORDER="boxj_1 boxj_2 boxj_3 boxj_4 boxj_5"
export AHEAD_GROUPS="G-J"
exec bash "$HERE/run_ahead.sh" "$@"
