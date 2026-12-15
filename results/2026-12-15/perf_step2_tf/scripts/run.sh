#!/usr/bin/env bash
# 칸 A → B → C → A2 (plan.md). 칸마다 스택을 새로 띄우고 서 있기 150 s를 잰다
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
source "$here/common.sh"
say "== 시작 $(git -C "$KIT" rev-parse --short HEAD)"
rs "cat ~/nav2fleet_ws/src/SOURCE_COMMIT; echo; vcgencmd measure_temp; vcgencmd get_throttled" 2>&1 | tee -a "$LOG"
n=$(rs "ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag|[g]st-launch'")
[ "$n" = 0 ] || { say "로봇에 이미 도는 것이 있음($n): 시작하지 않음"; exit 1; }
# ---- 임시 키트 ----
rs "mkdir -p $TK"
rsync -a --exclude logs --exclude __pycache__ -e "ssh ${SSH[*]}" "$KIT/tools/real_pode/" "$R:$TK/" || exit 1
scp -q "${SSH[@]}" "$here/make_nobond.py" "$R:/tmp/perf2/" || exit 1
rs "rm -rf $TKC && cp -r $TK $TKC && cp -rL ~/nav2fleet_ws/install/pode_nav_config/share/pode_nav_config/launch $TKC/navlaunch && python3 /tmp/perf2/make_nobond.py $TKC" 2>&1 | tee -a "$LOG"
[ "${PIPESTATUS[0]}" = 0 ] || { say "임시 키트 실패"; exit 1; }
cd "$KIT" || exit 1
SUPER=1 source tools/real_pode/pc_env.sh > /dev/null || { say "pc_env 실패"; exit 1; }
[ "${ROS_DOMAIN_ID:-}" = 6 ] || { say "domain ${ROS_DOMAIN_ID:-?}"; exit 1; }
nohup tools/net/discovery_server.sh 0 > "$RAW/ds.log" 2>&1 < /dev/null &
echo $! > "$RAW/ds.pid"; sleep 3
rs "./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$LOG"
cell() {  # cell <이름> <키트> <더할 스위치>
  local t s
  say "== 칸 $1 ${3:-(그대로)}"
  rs "cd $2 && $3 NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh $NS 0.64 0.10 1.5708" 2>&1 | tee -a "$LOG"
  [ "${PIPESTATUS[0]}" = 0 ] || { say "칸 $1 start.sh 실패"; return 1; }
  wait_idle 180 || { rs "cd $2 && ./stop.sh" | tee -a "$LOG"; return 1; }
  if [ ! -e "$RAW/camera.pid" ]; then
    nohup ssh -tt "${SSH[@]}" "$R" 'bash -s -- 192.168.0.252 4002' < pode/pode_vision/scripts/camera_tx.sh > "$RAW/camera.log" 2>&1 &
    echo $! > "$RAW/camera.pid"; sleep 5
  fi
  sleep 40
  measure "$1" 150 "${MATCH[@]}"
  ros2 topic list 2> /dev/null | grep -i bond > "$RAW/bond_topics_$1.txt"
  for t in /$NS/tf $(cat "$RAW/bond_topics_$1.txt"); do
    echo "$1 $t $(timeout 14 ros2 topic hz "$t" --window 5000 2> /dev/null | grep 'average rate' | tail -1) $(ros2 topic info "$t" 2> /dev/null | tr '\n' ' ')" | tee -a "$LOG" "$RAW/hz.txt"
  done
  s=$(state); say "칸 $1 끝 state '$s'"
  rs "cd $2 && ./stop.sh" 2>&1 | tee -a "$LOG"
  [ "${PIPESTATUS[0]}" = 0 ] || { say "칸 $1 stop.sh 실패: 멈춤"; return 2; }
}
rc=0
cell A "$TK" "" && cell B "$TK" "NO_JOINT_STATES=1" && cell C "$TKC" "NO_JOINT_STATES=1" && cell A2 "$TK" "" || rc=$?
say "칸 끝 rc $rc"
bash "$here/cleanup.sh"
