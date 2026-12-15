#!/usr/bin/env bash
# 주행 한 판(모든 스위치 켬). 순서: up → fleet(Ctrl+C까지) → down
#   ROBOTS="pode2 pode3" TAG=1215_s3drive drive.sh up|fleet|down
set -uo pipefail
source "$(dirname "$0")/common.sh"
TAG=${TAG:?TAG} ROBOTS=${ROBOTS:-pode2 pode3}
export HOSTS=; for r in $ROBOTS; do HOSTS+="$r=pinky@${IP[$r]} "; done
export HOSTS CLEAN_MAX_LAPS=2 BAG_COSTMAP=0; export ${LEAN?}
pc_env || exit 1
case ${1:-} in
  up)
    for r in $ROBOTS; do n=$(busy "$r"); [ "$n" = 0 ] || { say "$r에 도는 것이 있음('$n'): 시작하지 않음"; exit 1; }; done
    ds_up
    say "== 주행 준비 $TAG: $ROBOTS, $LEAN"
    for r in $ROBOTS; do say "$r $(on "$r" 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ')"; done
    "$K/robots.sh" start "$TAG" 2>&1 | tee "$RAW/start_$TAG.log"; rc=${PIPESTATUS[0]}
    [ "$rc" = 0 ] || { say "robots.sh start rc $rc"; exit "$rc"; }
    for r in $ROBOTS; do
      camera_up "$r"
      setsid nohup ros2 launch pode_vision vision.launch.py "robot:=$r" > "$RAW/rx_$r.log" 2>&1 < /dev/null & echo $! > "$RAW/rx_$r.pid"
    done
    sleep 10
    bad=0
    for r in $ROBOTS; do
      hz=$(timeout 12 ros2 topic hz "/$r/camera/image_raw" --window 40 2>&1 | sed -n 's/^average rate: *//p' | tail -1)
      say "$r camera ${hz:-없음} Hz, state '$(state "$r")'"
      awk -v h="${hz:-0}" 'BEGIN{exit !(h >= 12 && h <= 19)}' || bad=1
    done
    list=$(ROS_SUPER_CLIENT=TRUE timeout 20 ros2 action list 2> /dev/null)
    for r in $ROBOTS; do grep -qx "/$r/dock" <<< "$list" && { say "$r: 관제 전부터 /$r/dock 서버가 있다"; bad=1; }; done
    say "== 준비 $([ $bad = 0 ] && echo 통과 || echo '미달(멈춤)')"; exit $bad ;;
  fleet)
    ( export ROS_SUPER_CLIENT=TRUE; t=()
      for r in $ROBOTS; do t+=("/$r/dock/_action/feedback" "/$r/dock/_action/status" "/$r/camera/camera_info" "/$r/state" "/$r/move_plan"); done
      exec setsid nohup ros2 bag record -s mcap --include-hidden-topics -o "$D/pc_bag_$TAG" "${t[@]}" > "$RAW/pc_bag.log" 2>&1 < /dev/null ) &
    echo $! > "$RAW/pc_bag.pid"
    say "== 관제 시작 $TAG"
    TAG=$TAG exec "$K/fleet.sh" ;;
  down)
    "$K/robots.sh" stop 2>&1 | tee "$RAW/stop_$TAG.log"
    for f in "$RAW"/rx_*.pid "$RAW/pc_bag.pid"; do
      [ -e "$f" ] || continue; p=$(cat "$f"); kill -INT -- "-$p" 2> /dev/null || kill -INT "$p" 2> /dev/null; rm -f "$f"
    done
    for r in $ROBOTS; do
      camera_down "$r"; mkdir -p "$D/robot/$r"
      scp -q -r "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/bags/$TAG" "$D/robot/$r/"
      scp -q "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/logs/cpu_$TAG.csv" "$D/robot/$r/"
      log=$(on "$r" 'ls -t logs/launch_*.log | head -1'); scp -q "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/$log" "$D/robot/$r/"
      say "$r 남은 프로세스 $(busy "$r"), bag $(du -sh "$D/robot/$r/$TAG" 2> /dev/null | cut -f1)"
    done
    ds_down; say "== 내림 끝" ;;
  *) echo "usage: TAG=... ROBOTS='pode2 pode3' drive.sh up|fleet|down"; exit 2 ;;
esac
