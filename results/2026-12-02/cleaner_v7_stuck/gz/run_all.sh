#!/usr/bin/env bash
# 청소 v7 STUCK 고침 Gazebo 전 · 후 3판씩(전, 후, 전, 후, 전, 후), 한 번에 하나, headless.
# 운반 pode1 · pode2 + 청소 pode3, keeper 기본 켬, FollowWall 끔, scan · TF bag 기록.
# 빌드는 고친 브랜치 하나(W)이고, "전" 판은 PYTHONPATH 앞에 고치기 전 fleet_core(b8942d46)를 둔다.
# 두 커밋의 차이는 fleet_core/traffic/zone/cleaning.py뿐이다. 어느 쪽을 불러왔는지 run_meta.txt에 적는다.
R=$HOME/ros2camp/podedrive_ws/cleaner_v7_stuck_2026-12-02   # bag과 판 폴더(저장소 밖)
W=$HOME/ros2camp/wt/pd-cleaner-v7-ws
BEFORE=$HOME/ros2camp/wt/pd-cleaner-v7-before/pc/fleet_core
trap 'touch "$R/all.done"' EXIT
mkdir -p "$R"; rm -f "$R/all.done"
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
  echo "[$1_$2] start $(date -Is)" | tee "$out/run_meta.txt"
  python3 -c "import fleet_core.traffic.zone.cleaning as c; print('cleaning.py', c.__file__, 'fixed', hasattr(c.Cleaning, '_beside_unheld_node'))" \
      | tee -a "$out/run_meta.txt"
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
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
  echo "# t_s mem_available_mb" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    echo "$(( $(date +%s) - t0 )) $avail" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$1_$2] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"
      stop_group $lpid
      break
    fi
    sleep 10
  done
  wait $lpid; rc=$?
  echo "[$1_$2] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  sleep 5
}

n=0
for mode in before after before after before after; do
  n=$(( n + 1 ))
  one $n $mode
done
echo "all done $(date -Is)"
