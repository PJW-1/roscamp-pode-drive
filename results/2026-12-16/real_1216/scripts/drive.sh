#!/usr/bin/env bash
# 판 하나(plan.md). 순서: up → fleet(Ctrl+C까지) → down → pack. up이 실패하면 스스로 down까지 한다(다음은 새 TAG로)
# 시작 자리(키트가 정함, 모두 북쪽): 청소 pode2 P-1, 운반 pode1 P-2
#   CELL=ga TAG=1216_ga1 drive.sh up|fleet|down|pack      # (나)는 CELL=na TAG=1216_na1
set -uo pipefail
SELF=$(readlink -f "$0")  # pc_env가 작업 폴더를 바꾸므로 먼저 잡는다
source "$(dirname "$0")/common.sh"
TAG=${TAG:?TAG} CELL=${CELL:?CELL}; cell_env "$CELL" || exit 2
export HOSTS=; for r in $ROBOTS; do HOSTS+="$r=pinky@${IP[$r]} "; done
export HOSTS CLEAN_MAX_LAPS=2 OUT=$D/fleet; mkdir -p "$OUT"
if [ "${1:-}" = fleet ]; then unset SUPER; pc_env || exit 1; else SUPER=1 pc_env || exit 1; fi
give_up() { say "준비 실패($*): 켠 것을 내린다"; TAG=$TAG CELL=$CELL "$SELF" down; exit 1; }
case ${1:-} in
  up)
    code=$(pc_code) || { say "관제 코드가 이 브랜치와 다르다($code): 시작하지 않음. fleet_core를 build_fix1216에 다시 빌드한다"; exit 1; }
    for r in $ROBOTS; do n=$(busy "$r"); [ "$n" = 0 ] || { say "$r에 도는 것이 있음('$n'): 시작하지 않음"; exit 1; }; done
    for r in $ROBOTS; do on "$r" 'date +%s' > "$OUT/up_${TAG}_$r.txt" || { say "$r 시각을 못 읽음"; exit 1; }; done
    ds_up
    say "== 주행 준비 $TAG: $ROBOTS, 칸 $CELL"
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
    code=$(pc_code) || { say "관제 코드가 이 브랜치와 다르다($code): 관제를 띄우지 않음"; exit 1; }
    ( export ROS_SUPER_CLIENT=TRUE; t=()
      for r in $ROBOTS; do t+=("/$r/dock/_action/feedback" "/$r/dock/_action/status" "/$r/camera/camera_info" "/$r/state" "/$r/move_plan"); done
      exec setsid nohup ros2 bag record -s mcap --include-hidden-topics -o "$D/pc_bag_$TAG" "${t[@]}" > "$RAW/pc_bag.log" 2>&1 < /dev/null ) &
    echo $! > "$RAW/pc_bag.pid"
    { git -C "$KIT" rev-parse HEAD; echo "fleet_core $code"; } > "$OUT/commit_$TAG.txt"
    say "== 관제 시작 $TAG 칸 $CELL ($(head -1 "$OUT/commit_$TAG.txt" | cut -c1-9), fleet_core $code)"
    TAG=$TAG exec "$K/fleet.sh" ;;
  down)
    "$K/robots.sh" stop 2>&1 | tee "$RAW/stop_$TAG.log"; rc=${PIPESTATUS[0]}; lost=
    for f in "$RAW"/rx_*.pid "$RAW/pc_bag.pid"; do
      [ -e "$f" ] || continue; p=$(cat "$f"); kill -INT -- "-$p" 2> /dev/null || kill -INT "$p" 2> /dev/null; rm -f "$f"
    done
    for r in $ROBOTS; do
      camera_down "$r"; mkdir -p "$D/robot/$r"
      scp -q -r "${SSH[@]}" "pinky@${IP[$r]}:${RH[$r]}nav2fleet_real/bags/$TAG" "$D/robot/$r/" || lost+=" $r:bag"
      scp -q "${SSH[@]}" "pinky@${IP[$r]}:${RH[$r]}nav2fleet_real/logs/cpu_$TAG.csv" "$D/robot/$r/" || lost+=" $r:cpu"
      log=$(on "$r" 'ls -t logs/launch_*.log | head -1'); scp -q "${SSH[@]}" "pinky@${IP[$r]}:${RH[$r]}nav2fleet_real/$log" "$D/robot/$r/${TAG}_$(basename "$log")" || lost+=" $r:launch"
      at=$(cat "$OUT/up_${TAG}_$r.txt" 2> /dev/null) && robot_files "$r" "$at" "$D/robot/$r/files_$TAG" || lost+=" $r:files"
      n=$(busy "$r"); [ "$n" = 0 ] || rc=1
      say "$r 남은 프로세스 $n, bag $(du -sh "$D/robot/$r/$TAG" 2> /dev/null | cut -f1)"
    done
    [ "$rc" = 0 ] && ds_down
    [ -z "$lost" ] || say "!! 못 옮긴 기록:$lost (로봇에는 남아 있다)"
    say "== 내림 $([ "$rc" = 0 ] && echo 끝 || echo '실패: 남은 것이 있다(위 줄)')"; [ -z "$lost" ] || rc=1; exit "$rc" ;;
  pack) bad=0  # 로봇 · PC bag을 압축하고 90 MB로 나눈다(합치기: cat X.mcap.zst.part_* > X.mcap.zst)
    while IFS= read -r -d '' f; do
      zstd -q --rm -12 "$f" || { say "압축 실패 $f"; bad=1; continue; }
      f=$f.zst
      [ "$(stat -c %s "$f")" -le 90000000 ] || { { split -b 90MB -d "$f" "$f.part_" && rm -f -- "$f"; } || { say "나누기 실패 $f"; bad=1; }; }
    done < <(find "$D/robot" "$D/pc_bag_$TAG" -path "*$TAG*" -name '*.mcap' -print0)
    find "$D" -path "*$TAG*" -name '*.mcap.zst*' -printf '%s %p\n'; exit $bad ;;
  *) echo "usage: CELL=ga|na TAG=... drive.sh up|fleet|down|pack"; exit 2 ;;
esac
