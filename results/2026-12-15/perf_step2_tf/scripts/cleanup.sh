#!/usr/bin/env bash
# 카메라 · bag을 내리고 bag을 PC로 옮긴 뒤 임시 키트를 지운다. 스택은 run.sh가 칸마다 내린다
set -uo pipefail
source "$(dirname "$0")/common.sh"
rs "./bag_record.sh stop" 2>&1 | tee -a "$LOG"
[ -e "$RAW/camera.pid" ] && kill -TERM "$(cat "$RAW/camera.pid")" 2> /dev/null
sleep 3
rs 'for p in $(pgrep -f "[g]st-launch-1.0 -v libcamerasrc"); do kill -TERM $p && echo "gst $p 내림"; done' 2>&1 | tee -a "$LOG"
mkdir -p "$D/robot"
scp -q -r "${SSH[@]}" "$R:nav2fleet_real/bags/$TAG" "$D/robot/"
scp -q "${SSH[@]}" "$R:nav2fleet_real/logs/bag_$TAG.log" "$D/robot/"
for k in "$TK" "$TKC"; do
  for f in $(rs "ls $k/logs/launch_*.log 2> /dev/null"); do
    scp -q "${SSH[@]}" "$R:$f" "$D/robot/$(basename "$k")_$(basename "$f")"
  done
done
say "bag $(du -sh "$D/robot/$TAG" | cut -f1), launch 로그 $(ls "$D"/robot/*launch_*.log 2> /dev/null | wc -l)개"
n=$(rs "ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag|[g]st-launch|[c]pu_log'")
say "로봇에 남은 프로세스 $n"
[ "$n" = 0 ] && rs "rm -rf /tmp/perf2; ls -d /tmp/perf2 2>&1 | head -1" 2>&1 | tee -a "$LOG"
p=$(cat "$RAW/ds.pid")
kill -TERM $(pgrep -P "$p") "$p" 2> /dev/null
(cd ~/ros2camp/wt/demo-1215 && tools/real_pode/transport_cleaner/md5_check.sh d1ae9fe7 "$R" 2>&1 | tail -2) | tee -a "$LOG"
say "== 정리 끝"
