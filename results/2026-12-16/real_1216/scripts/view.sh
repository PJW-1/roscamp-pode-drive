#!/usr/bin/env bash
# PC 화면: 관제 RViz(로봇 상태 · 경로 · 점유 구역)와 로봇 RViz(지도 · 라이다 · AMCL).  view.sh up|down
source "$(dirname "$0")/common.sh"
start() { local n=$1; shift; setsid nohup "$@" > "$RAW/$n.log" 2>&1 < /dev/null & echo $! > "$RAW/$n.pid"; }
down() { local f p; for f in fleet_map fleet_view fleet_rviz rviz; do
  p=$(cat "$RAW/$f.pid" 2> /dev/null) && { kill -TERM -- "-$p" 2> /dev/null || kill -TERM "$p" 2> /dev/null; }; rm -f "$RAW/$f.pid"; done; }
case ${1:-} in
  up) down; ds_up; SUPER=1 pc_env || exit 1
      start fleet_view ros2 run fleet_gz_sim fleet_view --ros-args -p "robots:=[$(sed 's/ /, /g' <<< "$ROBOTS")]" -p pose_source:=fleet
      start fleet_map python3 "$D/scripts/fleet_map_pub.py" "$KIT/tools/real_pode/maps/arena_v7_fine.yaml"
      sed -e 's#/pode1/map#/fleet_view/map#' -e 's#X: 1.75#X: 1.0#' -e 's#Y: 1.25#Y: 0.5#' "$KIT/sim/fleet_gz_sim/rviz/fleet_view.rviz" > "$RAW/fleet_view.rviz"
      start fleet_rviz rviz2 -d "$RAW/fleet_view.rviz" --ros-args -r __node:=fleet_rviz
      RVIZ_MODE=overview start rviz "$KIT/tools/real_pode/rviz_pc.sh" $ROBOTS ;;
  down) down ;;
  *) echo "usage: view.sh up|down"; exit 2 ;;
esac
