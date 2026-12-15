#!/usr/bin/env bash
# 4단계 마무리 + 3단계 다시 + 5단계 정리.
# - c_nocomp.sh는 composition 끔 스택을 내릴 때 map_server_fine · plan_keep이 20 s 안에 끝나지 않아(stop.sh 실패)
#   켬 스택을 띄우지 못하고 멈췄다. 두 pid는 손으로 내렸다(12:37). bag(1215_perf1)과 카메라는 그대로 돈다.
# - 기본(blocking) py-spy가 bringup의 시리얼 tcdrain을 EINTR로 끊어 스택이 내려갔다(12:30:57).
#   프로세스를 멈추지 않는 --nonblocking, GIL을 쥔 스레드만 보는 --gil, 50 Hz로 다시 잰다.
#   py-spy 뒤 state가 IDLE이 아니면(같은 실패) 거기서 멈추고 기록한다
set -uo pipefail
source "$(dirname "$0")/common.sh"
cd "$KIT"; SUPER=1 source tools/real_pode/pc_env.sh > /dev/null || exit 1
say "== composition 켬으로 다시(d)"
rs "NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh $NS 0.64 0.10 1.5708" 2>&1 | tee -a "$LOG"
[ "${PIPESTATUS[0]}" = 0 ] || { say "start.sh 실패"; exit 1; }
wait_idle 180 || exit 1
sleep 30
measure comp2 90 "${MATCH[@]}"
say "== py-spy 다시(nonblocking, gil, 50 Hz)"
declare -A P=([pode_fsm]='[l]ib/pode_fsm/pode_fsm_node' [bringup]='[l]ib/pinky_bringup/bringup'
  [plan_keep]='[l]ib/pode_plan_keep/plan_keep' [peer_obstacles]='[l]ib/pode_peer_obstacles/'
  [cmd_watchdog]='[c]md_watchdog.py' [battery_publisher]='[l]ib/pinky_bringup/battery_publisher'
  [aisle_first]='[l]ib/pode_aisle_first/aisle_first')
for n in pode_fsm bringup plan_keep peer_obstacles cmd_watchdog battery_publisher aisle_first; do
  rs "p=\$(pgrep -f -- '${P[$n]}' | head -1); [ -n \"\$p\" ] || { echo '$n 없음'; exit 0; }
      echo \"$n pid \$p\"
      sudo -n /tmp/perf1215/pyspy/bin/py-spy record --nonblocking --gil -p \$p -d 30 -r 50 -f raw -o /tmp/perf1215/pyspy2_$n.txt > /tmp/perf1215/pyspy2_$n.log 2>&1
      echo \"rc \$?\"; sudo -n chown pinky: /tmp/perf1215/pyspy2_$n.* 2>/dev/null; tail -1 /tmp/perf1215/pyspy2_$n.log" 2>&1 | tee -a "$LOG"
  scp -q "${SSH[@]}" "$R:/tmp/perf1215/pyspy2_$n.*" "$RAW/" 2>/dev/null
  s=$(state); [ "$s" = IDLE ] || { say "py-spy $n 뒤 state '$s': 멈추고 기록"; break; }
done
say "== 정리"
rs "./stop.sh" 2>&1 | tee -a "$LOG"
rs "./bag_record.sh stop" 2>&1 | tee -a "$LOG"
cp=$(cat "$RAW/camera.pid"); kill -TERM "$cp" 2>/dev/null; sleep 3
rs 'for p in $(pgrep -f "[g]st-launch-1.0 -v libcamerasrc"); do kill -TERM $p && echo "gst $p 내림"; done' 2>&1 | tee -a "$LOG"
say "IMU 칩 ID(/dev/i2c-0 0x28 레지스터 0x00, BNO055면 0xa0): $(rs 'i2cget -y 0 0x28 0x00 b 2>&1')"
rs "ls -t logs/launch_*.log | head -4" > "$RAW/launch_logs.txt"
for f in $(cat "$RAW/launch_logs.txt"); do scp -q "${SSH[@]}" "$R:nav2fleet_real/$f" "$D/robot/"; done
scp -q "${SSH[@]}" "$R:nav2fleet_real/logs/bag_$TAG.log" "$D/robot/"
scp -q -r "${SSH[@]}" "$R:nav2fleet_real/bags/$TAG" "$D/robot/"
say "bag: $(du -sh "$D/robot/$TAG" | cut -f1), $(ls "$D/robot/$TAG" | tr '\n' ' ')"
rs "sudo -n rm -rf /tmp/perf1215; ls -d /tmp/perf1215 2>&1 | head -1; echo ros=\$(ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag|[g]st-launch|[c]pu_log')" 2>&1 | tee -a "$LOG"
tools/real_pode/transport_cleaner/md5_check.sh HEAD "$R" 2>&1 | tail -1 | tee -a "$LOG"
say "== d 끝(디스커버리 서버 $(cat "$RAW/ds.pid")는 따로 내림)"
