#!/usr/bin/env bash
# 2 · 3단계: PC에서 토픽 초당 횟수(10 s), 로봇 파이썬 노드 py-spy(30 s씩, 하나씩)
set -uo pipefail
source "$(dirname "$0")/common.sh"
cd "$KIT"; SUPER=1 source tools/real_pode/pc_env.sh > /dev/null || exit 1
say "== 토픽"
ros2 topic list -t > "$RAW/topics.txt" 2>&1
T=(tf tf_static odom scan local_costmap/costmap local_costmap/costmap_updates global_costmap/costmap
   global_costmap/costmap_updates plan plan_kept amcl_pose particle_cloud state joint_states)
for t in "${T[@]}"; do
  ( timeout -s INT 11 ros2 topic hz "/$NS/$t" > "$RAW/hz_${t//\//_}.txt" 2>&1 ) &
done
wait
for t in "${T[@]}"; do
  f=$RAW/hz_${t//\//_}.txt
  r=$(grep -E "average rate" "$f" | tail -1 | awk '{print $3}')
  have=$(grep -c "^/$NS/$t " "$RAW/topics.txt")
  echo "/$NS/$t ${r:-0} (목록에 $have)" | tee -a "$RAW/hz_summary.txt"
done
for t in tf tf_static joint_states scan odom; do
  echo "== /$NS/$t" >> "$RAW/topic_info.txt"; ros2 topic info -v "/$NS/$t" >> "$RAW/topic_info.txt" 2>&1
done
timeout 15 ros2 topic echo --once "/$NS/tf_static" --qos-durability transient_local > "$RAW/tf_static_once.txt" 2>&1
say "tf_static 변환 수 $(grep -c "child_frame_id" "$RAW/tf_static_once.txt")"
say "== py-spy"
# 첫 글자를 [ ]로 감싼다: 원격 bash -c 명령줄에 든 같은 글자가 잡히지 않게
declare -A P=([pode_fsm]='[l]ib/pode_fsm/pode_fsm_node' [bringup]='[l]ib/pinky_bringup/bringup'
  [plan_keep]='[l]ib/pode_plan_keep/plan_keep' [peer_obstacles]='[l]ib/pode_peer_obstacles/'
  [cmd_watchdog]='[c]md_watchdog.py' [battery_publisher]='[l]ib/pinky_bringup/battery_publisher'
  [aisle_first]='[l]ib/pode_aisle_first/aisle_first')
for n in pode_fsm bringup plan_keep peer_obstacles cmd_watchdog battery_publisher aisle_first; do
  rs "p=\$(pgrep -f -- '${P[$n]}' | head -1); [ -n \"\$p\" ] || { echo '$n 없음'; exit 0; }
      echo \"$n pid \$p \$(ps -o args= -p \$p | cut -c1-100)\"
      sudo -n /tmp/perf1215/pyspy/bin/py-spy record -p \$p -d 30 -r 100 -f raw -o /tmp/perf1215/pyspy_$n.txt > /tmp/perf1215/pyspy_$n.log 2>&1
      echo \"rc \$?\"; sudo -n chown pinky: /tmp/perf1215/pyspy_$n.* 2>/dev/null; tail -2 /tmp/perf1215/pyspy_$n.log" 2>&1 | tee -a "$LOG"
  scp -q "${SSH[@]}" "$R:/tmp/perf1215/pyspy_$n.*" "$RAW/" 2>/dev/null
done
say "== b 끝"
