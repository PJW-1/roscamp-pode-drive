#!/usr/bin/env bash
# 무거운 실행 잠금을 넘겨받아 쥔 채, ~/gg_build/s1210_go 파일이 생기면 그 안의 인자로 chain.sh를 돈다.
# 사용: flock ~/ros2camp/.heavy_run.lock bash hold_then_chain.sh
GO=$HOME/gg_build/s1210_go
echo "$(date -Is) holder got the lock, waiting for $GO" >> "$HOME/gg_build/s1210_holder.log"
while [ ! -s "$GO" ]; do sleep 2; done
args=$(cat "$GO")
echo "$(date -Is) go: $args" >> "$HOME/gg_build/s1210_holder.log"
# shellcheck disable=SC2086
exec bash /mnt/c/Users/pjw/ros2camp/wt/sync-1210/results/2026-12-10/team_dev_sync/scripts/chain.sh $args
