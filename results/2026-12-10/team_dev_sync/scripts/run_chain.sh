#!/usr/bin/env bash
# chain.sh를 무거운 실행 잠금 안에서 돈다(사용자 지시). 사용: run_chain.sh <main> <team> <merged>
mkdir -p "$HOME/gg_build/s1210"
echo "$(date -Is) waiting for heavy lock" >> "$HOME/gg_build/s1210/chain.log"
exec flock "$HOME/ros2camp/.heavy_run.lock" bash /mnt/c/Users/pjw/ros2camp/wt/sync-1210/results/2026-12-10/team_dev_sync/scripts/chain.sh "$@"
