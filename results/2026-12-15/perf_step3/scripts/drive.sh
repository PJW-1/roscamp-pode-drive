#!/usr/bin/env bash
# 주행 한 판(plan.md의 스위치 다섯 켬). 순서: up → fleet(Ctrl+C까지) → down. up이 실패하면 스스로 down까지 한다(다음은 새 TAG로)
# 시작 자리(키트가 정함): 청소 pode2 P-1, 첫 운반 로봇 P-2, 둘째 운반 로봇 P-3
#   ROBOTS="pode2 pode3" TAG=1215_s3drive drive.sh up|fleet|down
set -uo pipefail
SELF=$(readlink -f "$0")  # pc_env가 작업 폴더를 바꾸므로 먼저 잡는다
source "$(dirname "$0")/common.sh"
TAG=${TAG:?TAG} ROBOTS=${ROBOTS:-pode2 pode3}
export HOSTS=; for r in $ROBOTS; do HOSTS+="$r=pinky@${IP[$r]} "; done
export HOSTS CLEAN_MAX_LAPS=2 BAG_COSTMAP=0; export ${LEAN?}
if [ "${1:-}" = fleet ]; then unset SUPER; pc_env || exit 1; else SUPER=1 pc_env || exit 1; fi
give_up() { say "준비 실패($*): 켠 것을 내린다"; TAG=$TAG ROBOTS=$ROBOTS "$SELF" down; exit 1; }
case ${1:-} in
  up)
    for r in $ROBOTS; do n=$(busy "$r"); [ "$n" = 0 ] || { say "$r에 도는 것이 있음('$n'): 시작하지 않음"; exit 1; }; done
    ds_up
    say "== 주행 준비 $TAG: $ROBOTS, $LEAN"
    for r in $ROBOTS; do say "$r $(on "$r" 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ')"; done
    "$K/robots.sh" start "$TAG" 2>&1 | tee "$RAW/start_$TAG.log"; rc=${PIPESTATUS[0]}
    [ "$rc" = 0 ] || give_up "robots.sh start rc $rc"
    for r in $ROBOTS; do
      camera_up "$r"
      setsid nohup env -u ROS_SUPER_CLIENT ros2 launch pode_vision vision.launch.py "robot:=$r" > "$RAW/rx_$r.log" 2>&1 < /dev/null & echo $! > "$RAW/rx_$r.pid"
    done
    sleep 10
    bad=0
    for r in $ROBOTS; do
      hz=$(timeout 12 ros2 topic hz "/$r/camera/image_raw" --window 40 2>&1 | sed -n 's/^average rate: *//p' | tail -1)
      say "$r camera ${hz:-없음} Hz, state '$(state "$r")'"
      awk -v h="${hz:-0}" 'BEGIN{exit !(h >= 15 && h <= 19)}' || bad=1
    done
    list=$(ROS_SUPER_CLIENT=TRUE timeout 20 ros2 action list 2> /dev/null)
    for r in $ROBOTS; do grep -qx "/$r/dock" <<< "$list" && { say "$r: 관제 전부터 /$r/dock 서버가 있다"; bad=1; }; done
    [ $bad = 0 ] || give_up "카메라 또는 도킹 서버 확인"
    say "== 준비 통과" ;;
  fleet)
    ( export ROS_SUPER_CLIENT=TRUE; t=()
      for r in $ROBOTS; do t+=("/$r/dock/_action/feedback" "/$r/dock/_action/status" "/$r/camera/camera_info" "/$r/state" "/$r/move_plan"); done
      exec setsid nohup env --default-signal=INT ros2 bag record -s mcap --include-hidden-topics -o "$D/pc_bag_$TAG" "${t[@]}" > "$RAW/pc_bag.log" 2>&1 < /dev/null ) &
    echo $! > "$RAW/pc_bag.pid"
    say "== 관제 시작 $TAG"
    TAG=$TAG exec "$K/fleet.sh" ;;
  down)
    "$K/robots.sh" stop 2>&1 | tee "$RAW/stop_$TAG.log"; rc=${PIPESTATUS[0]}
    for f in "$RAW"/rx_*.pid "$RAW/pc_bag.pid"; do
      [ -e "$f" ] || continue; p=$(cat "$f"); kill -INT -- "-$p" 2> /dev/null || kill -INT "$p" 2> /dev/null; rm -f "$f"
    done
    for r in $ROBOTS; do
      camera_down "$r"; mkdir -p "$D/robot/$r"
      scp -q -r "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/bags/$TAG" "$D/robot/$r/"
      scp -q "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/logs/cpu_$TAG.csv" "$D/robot/$r/"
      log=$(on "$r" 'ls -t logs/launch_*.log | head -1'); scp -q "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/$log" "$D/robot/$r/"
      n=$(busy "$r"); [ "$n" = 0 ] || rc=1
      say "$r 남은 프로세스 $n, bag $(du -sh "$D/robot/$r/$TAG" 2> /dev/null | cut -f1)"
    done
    [ "$rc" = 0 ] && ds_down
    say "== 내림 $([ "$rc" = 0 ] && echo 끝 || echo '실패: 남은 것이 있다(위 줄)')"; exit "$rc" ;;
  *) echo "usage: TAG=... ROBOTS='pode2 pode3' drive.sh up|fleet|down"; exit 2 ;;
esac
