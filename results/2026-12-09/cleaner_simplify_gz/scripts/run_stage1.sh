#!/usr/bin/env bash
# 1단계 판(2026-12-09 저녁, 기준 문서 5절): boxf 1~5(카트 상자), 그다음 lapf · lapm을 엇갈려 한 묶음에 돈다.
# 사용: flock ~/ros2camp/.heavy_run.lock bash run_stage1.sh   판 폴더 $RUNS_DIR(기본 /home/ane/gz_runs/simplify1209/stage1)
# 그 밖은 run_ahead.sh와 같다(DRY_RUN=1이면 할 일만 찍는다).
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
export RUNS_DIR=${RUNS_DIR:-/home/ane/gz_runs/simplify1209/stage1}
export AHEAD_ORDER="boxf_1 boxf_2 boxf_3 boxf_4 boxf_5 lapf_1 lapm_1 lapm_2 lapf_2 lapf_3 lapm_3 lapf_4 lapf_5"
export AHEAD_GROUPS="G-F,G-LF"
exec bash "$HERE/run_ahead.sh" "$@"
