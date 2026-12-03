#!/usr/bin/env bash
# 판 끝내기: 출고 8건과 청소 첫 바퀴 끝이 기록에 있으면 20 s 뒤 그 판의 launch 묶음에 SIGINT를 보낸다.
# (판정 노드는 모든 로봇이 주차한 순간에만 끝내는데, 청소 로봇이 바퀴를 이어 돌면 그 순간이 오지 않는다.)
R=$HOME/ros2camp/podedrive_ws/cleaner_v7_stuck_2026-12-02
while [ ! -e "$R/all.done" ]; do
  for d in "$R"/*/; do
    out=${d%/}
    [ -e "$out/WATCH_STOP" ] && continue
    grep -q "launch exit" "$out/run_meta.txt" 2>/dev/null && continue
    f=$out/fleet_record.jsonl
    [ -e "$f" ] || continue
    ships=$(grep -c '"status": "SHIPPED"' "$f")
    lap=$(grep -c '"code": "CLEAN_LAP_DONE"' "$f")
    if [ "$ships" -ge 8 ] && [ "$lap" -ge 1 ]; then
      sleep 20
      pid=$(pgrep -f "timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py .*result_dir:=$out( |$)" | head -1)
      if [ -n "$pid" ]; then
        echo "$(date -Is) stop $(basename $out) pid $pid (ships $ships, laps $lap)" | tee -a "$out/WATCH_STOP"
        kill -INT -- "-$pid"
      fi
    fi
  done
  sleep 5
done
