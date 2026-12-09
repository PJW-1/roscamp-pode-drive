#!/usr/bin/env bash
# 1단계 고침 3 판(2026-12-09 밤, 기준 문서 8절): boxq 1~5(카트 상자), 그다음 lapq 1~5(상자 없음).
# main 비교(lapm)는 1b 묶음의 lapm 1~3을 끝 판정에 더한다(AHEAD_EXTRA_DIRS).
# 사용: flock ~/ros2camp/.heavy_run.lock bash run_stage1c.sh   판 폴더 $RUNS_DIR(기본 /home/ane/gz_runs/simplify1209/stage1c)
# 그 밖은 run_ahead.sh와 같다(DRY_RUN=1이면 할 일만 찍는다).
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
export RUNS_DIR=${RUNS_DIR:-/home/ane/gz_runs/simplify1209/stage1c}
export AHEAD_ORDER="boxq_1 boxq_2 boxq_3 boxq_4 boxq_5 lapq_1 lapq_2 lapq_3 lapq_4 lapq_5"
export AHEAD_GROUPS="G-Q,G-LQ"
B=/home/ane/gz_runs/simplify1209/stage1b
export AHEAD_EXTRA_DIRS=${AHEAD_EXTRA_DIRS-"$B/lapm_1 $B/lapm_2 $B/lapm_3"}
exec bash "$HERE/run_ahead.sh" "$@"
