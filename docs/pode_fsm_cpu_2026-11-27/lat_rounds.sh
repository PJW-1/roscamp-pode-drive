#!/usr/bin/env bash
# 두 갈래를 한 판씩 번갈아(홀수 바퀴 A→B, 짝수 바퀴 B→A) drive 조건으로 돌리며
# 자세 지연(pose_latency.py)과 SIGINT 종료 때 pode_fsm이 낸 경고를 판마다 적는다.
# 사용: BAG=<bag> OUT_DIR=<폴더> [SECS=30] [DEADLINE=<epoch 초>] lat_rounds.sh <바퀴 수> <라벨>=<install>:<도메인> <라벨>=<install>:<도메인>
# 판을 시작하기 전에 gz가 없고 1분 load가 3 미만이 될 때까지 15 s씩 최대 5분 기다리고, 그 값을 적는다.
HERE=$(cd "$(dirname "$0")" && pwd)
REPLAY_PY="$HERE/../pode_fsm_cpu_2026-11-25/replay_inputs.py"
N=$1; A=$2; B=$3
: "${BAG:?}" "${OUT_DIR:?}"
SECS=${SECS:-30}
mkdir -p "$OUT_DIR"
LOG="$OUT_DIR/lat_rounds.txt"

one() {  # one <라벨> <install> <도메인> <판 이름>
  local label=$1 inst=$2 dom=$3 name=$4 out="$OUT_DIR/$4"
  (
    export ROS_DOMAIN_ID=$dom ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
    source /opt/ros/jazzy/setup.bash; source "$inst/setup.bash"
    python3 "$REPLAY_PY" "$BAG" --ns pode2 --condition drive --start-s 820 > "$out.replay.log" 2>&1 &
    replay=$!
    sleep 6
    python3 "$inst/pode_fsm/lib/pode_fsm/pode_fsm_node" --ros-args -r __ns:=/pode2 \
      -r /tf:=tf -r /tf_static:=tf_static -p robot_id:=pode2 -p use_sim_time:=false \
      -p through_controller_id:=FollowPathThrough -p heartbeat_timeout_s:=1.5 > "$out.fsm.log" 2>&1 &
    fsm=$!
    sleep 13
    a=$(awk '{print $14+$15}' "/proc/$fsm/stat"); t0=$(date +%s.%N)
    python3 "$HERE/pose_latency.py" --ns pode2 --secs "$SECS" --label "$name" > "$out.lat" 2>&1
    b=$(awk '{print $14+$15}' "/proc/$fsm/stat"); t1=$(date +%s.%N)
    echo "$name: pode_fsm CPU $(python3 -c "print(f'{($b-$a)/$(getconf CLK_TCK)/($t1-$t0)*100:.1f}')") %"
    cat "$out.lat"
    echo "$name state: $(timeout -k 2 5 ros2 topic echo --once /pode2/state fleet_interfaces/msg/RobotState --field state 2>/dev/null | head -1)"
    echo "$name drive: move_to sent $(grep -c '^move_to .* sent' "$out.replay.log")," \
      "follow_path goals $(grep -c '^follow_path goal' "$out.replay.log")," \
      "move_to ended $(grep -c '^move_to ended' "$out.replay.log")"
    kill -INT $fsm
    for i in $(seq 20); do kill -0 $fsm 2>/dev/null || break; sleep 0.5; done
    if kill -0 $fsm 2>/dev/null; then kill -TERM $fsm; echo "$name exit: TERM needed"; fi
    wait $fsm; echo "$name exit code: $?"
    kill -INT $replay; sleep 1; kill -0 $replay 2>/dev/null && kill -TERM $replay
    wait $replay 2>/dev/null
    echo "$name warn lines: RCLError $(grep -c RCLError "$out.fsm.log")," \
      "never_retrieved $(grep -c 'exception was never retrieved' "$out.fsm.log")," \
      "Destroyable $(grep -c Destroyable "$out.fsm.log"), Traceback $(grep -c Traceback "$out.fsm.log")"
  )
}

for r in $(seq 1 "$N"); do
  if [ $((r % 2)) -eq 1 ]; then order="$A $B"; else order="$B $A"; fi
  for spec in $order; do
    if [ -n "${DEADLINE:-}" ] && [ "$(date +%s)" -ge "$DEADLINE" ]; then
      echo "deadline reached before r$r, stop" | tee -a "$LOG"; exit 3
    fi
    label=${spec%%=*}; rest=${spec#*=}; inst=${rest%:*}; dom=${rest##*:}
    for i in $(seq 20); do
      gz=$(pgrep -f 'gz sim' | wc -l); l1=$(cut -d' ' -f1 /proc/loadavg)
      [ "$gz" -eq 0 ] && awk -v l="$l1" 'BEGIN{exit !(l < 3)}' && break
      sleep 15
    done
    echo "== r$r $label $(date +%T) load $(cut -d' ' -f1-3 /proc/loadavg) gz $(pgrep -f 'gz sim' | wc -l)" | tee -a "$LOG"
    one "$label" "$inst" "$dom" "r${r}_${label}" 2>&1 | tee -a "$LOG"
  done
done
echo "rounds done $(date +%T)" | tee -a "$LOG"
