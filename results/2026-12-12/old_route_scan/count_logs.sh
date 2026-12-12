#!/usr/bin/env bash
# ~/gz_runs 아래 모든 launch.log · launch_*.out에서 길 유지 노드 줄을 센다(읽기만).
# 쓰는 법(WSL): bash count_logs.sh [출력 CSV, 기본 /tmp/oldroute_counts.csv]
# 열: dir(~/gz_runs 기준 ./...), log, keep_on_lines("keep the route: True" 줄 수), kept, changed
set -euo pipefail
out=${1:-/tmp/oldroute_counts.csv}
cd ~/gz_runs
{
  echo "dir,log,keep_on_lines,kept,changed"
  find . \( -name launch.log -o -name 'launch_*.out' \) 2>/dev/null | sort | while read -r f; do
    on=$(grep -c "keep the route: True" "$f" || true)
    k=$(grep -c "kept the route:" "$f" || true)
    c=$(grep -c "changed the route:" "$f" || true)
    echo "$(dirname "$f"),$(basename "$f"),$on,$k,$c"
  done
} > "$out"
echo "wrote $out ($(($(wc -l < "$out") - 1)) logs)"
