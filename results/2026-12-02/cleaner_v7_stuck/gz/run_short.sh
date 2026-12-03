#!/usr/bin/env bash
# 만남 구간만 더 보는 짧은 판(7~12: 전, 후 번갈아 3판씩). run_all.sh와 같은 launch · bag이고,
# 관제 기록의 시각이 STOP_S(시뮬 초)를 넘으면 판을 끝낸다(가운데 통로 만남은 195~225 s에 온다).
R=$HOME/ros2camp/podedrive_ws/cleaner_v7_stuck_2026-12-02
W=$HOME/ros2camp/wt/pd-cleaner-v7-ws
BEFORE=$HOME/ros2camp/wt/pd-cleaner-v7-before/pc/fleet_core
STOP_S=245
trap 'touch "$R/short.done"' EXIT
rm -f "$R/short.done"
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$W/install/local_setup.bash"
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=cleaner_v7_stuck
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
BASE_PYTHONPATH=$PYTHONPATH

stop_group() {  # $1 = pgid
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}

one() {  # $1 = 번호, $2 = before|after
  out=$R/$1_$2
  rm -rf "$out"; mkdir -p "$out"
  if [ "$2" = before ]; then export PYTHONPATH=$BEFORE:$BASE_PYTHONPATH; else export PYTHONPATH=$BASE_PYTHONPATH; fi
  cd "$out" || return 1
  t0=$(date +%s)
  echo "[$1_$2] start $(date -Is) short (stop at sim ${STOP_S} s)" | tee "$out/run_meta.txt"
  python3 -c "import fleet_core.traffic.zone.cleaning as c; print('cleaning.py', c.__file__, 'fixed', hasattr(c.Cleaning, '_beside_unheld_node'))" \
      | tee -a "$out/run_meta.txt"
  setsid timeout -s INT -k 60 12m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      cleaner_follow_wall:=false result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state \
      /pode1/scan /pode2/scan /pode3/scan /tf /tf_static \
      /pode1/tf /pode2/tf /pode3/tf /pode1/tf_static /pode2/tf_static /pode3/tf_static \
      /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth \
      /pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose \
      /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel > "$out/bag.log" 2>&1 &
  bpid=$!
  while kill -0 $lpid 2>/dev/null; do
    now=$(tail -n 1 "$out/fleet_record.jsonl" 2>/dev/null | sed -n 's/^{"t": \([0-9]*\).*/\1/p')
    if [ -n "$now" ] && [ "$now" -ge "$STOP_S" ]; then
      echo "[$1_$2] stop at sim $now s" | tee -a "$out/run_meta.txt"
      stop_group $lpid
      break
    fi
    sleep 2
  done
  wait $lpid; rc=$?
  echo "[$1_$2] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  sleep 5
}

n=6
for mode in before after before after before after; do
  n=$(( n + 1 ))
  one $n $mode
done
echo "short done $(date -Is)"
