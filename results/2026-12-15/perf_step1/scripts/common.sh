# 12-15 최적화 1단계 재기 공용 값(pode3 한 대, 움직임 없음)
R=pinky@192.168.0.202; NS=pode3; TAG=1215_perf1
KIT=~/ros2camp/wt/demo-1215          # main(로봇에 깔린 d1ae9fe7과 키트 md5 같음)
D=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); RAW=$D/raw; mkdir -p "$RAW"
LOG=$RAW/run.log
SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
rs() { ssh "${SSH[@]}" "$R" "cd ~/nav2fleet_real || exit 1; $1"; }
say() { echo "$(date +%T) $*" | tee -a "$LOG"; }
# 로봇 쪽 프로세스(명령줄 글자). 이름이 같은 것(ros2 · python3)은 pid 표로 가른다
MATCH=(component_container pode_fsm lib/pinky_bringup/bringup battery_publisher robot_state_publisher
  sllidar_node cmd_watchdog lib/pode_plan_keep/plan_keep lib/pode_peer_obstacles lib/pode_aisle_first
  lib/pode_scan_filter gst-launch "bag record" "bin/ros2 launch" joint_state_publisher cpu_log.py)
margs() { local m o=; for m in "$@"; do o+=" --match '$m'"; done; echo "$o"; }
state() { timeout 15 ros2 topic echo "/$NS/state" --qos-reliability best_effort --once --timeout 10 2> /dev/null \
    | sed -n 's/^state: *//p' | head -1 | tr -d "\"' "; }
wait_idle() { local end=$((SECONDS + ${1:-180})) s; while [ $SECONDS -lt $end ]; do s=$(state); [ "$s" = IDLE ] && { say "state IDLE"; return 0; }; sleep 3; done; say "IDLE 안 됨(마지막 '$s')"; return 1; }
# 서 있는 동안 프로세스 CPU를 재고(cpu_log), 그 사이 ps · top 스냅숏을 두 번 남긴다
measure() {  # measure <이름> <초> <match...>
  local name=$1 dur=$2; shift 2
  say "== 재기 $name ${dur}s"
  rs "date +%T > /tmp/perf1215/cpu_$name.start; nohup python3 cpu_log.py --out /tmp/perf1215/cpu_$name.csv --duration $dur$(margs "$@") > /tmp/perf1215/cpu_$name.log 2>&1 < /dev/null & echo \$! > /tmp/perf1215/cpu_$name.pid"
  sleep 25; snap "${name}_1"; sleep $((dur / 2)); snap "${name}_2"
  rs "p=\$(cat /tmp/perf1215/cpu_$name.pid); while kill -0 \$p 2>/dev/null; do sleep 1; done; cat /tmp/perf1215/cpu_$name.start"
  scp -q "${SSH[@]}" "$R:/tmp/perf1215/cpu_$name.csv" "$R:/tmp/perf1215/cpu_$name.start" "$R:/tmp/perf1215/cpu_$name.log" "$RAW/"
  say "재기 $name 끝: $(wc -l < "$RAW/cpu_$name.csv") 줄, 시작 $(cat "$RAW/cpu_$name.start")"
}
snap() {
  rs "ps -eo pid,ppid,pcpu,pmem,etimes,comm,args --sort=-pcpu | head -31" > "$RAW/ps_$1.txt"
  rs "top -b -n 2 -d 5 -w 250 | awk '/^top -/{n++} n==2' | head -45" > "$RAW/top_$1.txt"
  rs "ps -eo pid,comm,args" > "$RAW/pids_$1.txt"
  rs "echo \$(date +%T) \$(vcgencmd measure_temp) \$(vcgencmd get_throttled)" >> "$RAW/temps.txt"
}
