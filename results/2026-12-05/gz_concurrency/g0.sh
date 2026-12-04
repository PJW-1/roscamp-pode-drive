#!/bin/bash
# 주말 0번: Gazebo 동시 2개 시험. 기준: wt/w5-report results/2026-12-05/gz_concurrency/CRITERIA.md (61e631e7)
source /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh
REPO=/mnt/c/Users/pjw/ros2camp/wt/n5-settle
source $HOME/gg_build/n5_settle2/install/local_setup.bash
set -u
LOCK=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
ROOT=$HOME/gz_runs/w5_g0_2026-12-05
mkdir -p $ROOT
mkdir "$LOCK" 2>/dev/null || { echo "lock held by $(cat $LOCK/owner 2>/dev/null)"; exit 3; }
echo "w5_g0 $$ $(date -Is)" > "$LOCK/owner"
trap 'rm -rf "$LOCK"' EXIT
export TUNE_LOCK= TUNE_OUT_ROOT=$ROOT ODOM_HZ=30 ANGULAR_ACCEL=20
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
O=$REPO/sim/fleet_gz_sim/nav_overrides/mppi_settle.yaml
CFG=$REPO/docs/mppi_sim_tune_2026-12-02
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072
cell() { bash $REPO/tools/nav_bench/tune_cell.sh "$1" "$2" "$CFG/oe3.yaml" oe3 FollowPathMPPI_G 3 "$RESP" "$O" > $ROOT/$1.out 2>&1; echo "$1 exit $? $(date +%T)"; }
echo "start $(date +%T)"; nproc; free -m | head -2; nvidia-smi --query-gpu=name,memory.total --format=csv,noheader
cell C0_alone 81
sleep 60
cell C1_pairA 81 & pa=$!
sleep 2
cell C1_pairB 82 & pb=$!
wait $pa $pb
echo "end $(date +%T)"
python3 /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w5/g0_analyze.py $ROOT
