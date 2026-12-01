#!/usr/bin/env bash
# 12-01 밤 기준 3·5 고친 뒤 Gazebo(보고서 11.7): 켬·끔 짝 3개(켬, 끔, 끔, 켬, 켬, 끔), 한 번에 하나, headless.
# cleaner_fix_gz2/run_all.sh와 같고, 빌드·판 폴더·done 파일 이름, bag 토픽(scan과 TF를 더함),
# 설정 사본의 원본 경로(빌드 폴더에 src 사본이 없어 작업 폴더의 같은 파일)만 다르다.
# 끝나면(성공이든 실패든) done 파일을 남긴다.
trap 'touch /home/pjw/gz_runs/cleaner_fix_1201c.done' EXIT
cd "$HOME" || exit 1
# 시험 도메인 50~59: fleet_manager 시험과 겹치지 않게 같은 잠금을 잡는다(30분까지 기다림)
exec 9>"$HOME/.fleet_manager_tests.lock"
flock -w 1800 9 || { echo "lock busy: $HOME/.fleet_manager_tests.lock"; exit 1; }
B=$HOME/gg_build/cleaner_fix_1201c
R=/home/pjw/gz_runs/cleaner_fix_1201c
W=/mnt/c/Users/pjw/ros2camp/pd-cleaner-fix2
mkdir -p "$R"
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_deps_ws/install/setup.bash"
source "$HOME/pinky_deps_ws/install/local_setup.bash"
ort=$HOME/ort_probe/x/opt/ros/jazzy
export CMAKE_PREFIX_PATH=$ort:$CMAKE_PREFIX_PATH AMENT_PREFIX_PATH=$ort:$AMENT_PREFIX_PATH
export LD_LIBRARY_PATH=$ort/lib:$ort/opt/onnxruntime_vendor/lib:$LD_LIBRARY_PATH
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=57 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
export GALLIUM_DRIVER=d3d12

# 설정 파일: 기본 파일에서 clean_edge_every만 1로
P=$R/fleet_params_edge1.yaml
sed 's/^clean_edge_every: 0 /clean_edge_every: 1 /' "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$P"
grep -q '^clean_edge_every: 1 ' "$P" || { echo "params copy failed"; exit 1; }

stop_group() {  # $1 = pgid
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}

one() {  # $1 = 번호, $2 = on|off
  out=$R/$1_$2
  rm -rf "$out"; mkdir -p "$out"
  fw=false; [ "$2" = on ] && fw=true
  cd "$out" || return 1
  t0=$(date +%s)
  echo "[$1_$2] start $(date -Is)" | tee "$out/run_meta.txt"
  setsid timeout -s INT -k 60 15m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      fleet_params_file:="$P" end_after_clean_laps:=1 cleaner_follow_wall:=$fw \
      result_dir:="$out" > "$out/launch.log" 2>&1 9>&- &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap \
      /central/events /pode1/state /pode2/state /pode3/state /pode3/FollowWall/state /pode3/cmd_vel \
      /pode3/sim/truth /pode3/amcl_pose /pode3/is_rotating_to_heading \
      /pode3/scan /pode3/tf /pode3/tf_static /tf /tf_static > "$out/bag.log" 2>&1 9>&- &
  bpid=$!
  # 메모리: 10 s마다 MemAvailable(MB)과 gz sim RSS 합(MB). 1500 MB 밑이면 판을 멈춘다
  echo "# t_s mem_available_mb gz_rss_mb" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null; do
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
    echo "$(( $(date +%s) - t0 )) $avail $rss" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$1_$2] MEMSTOP MemAvailable ${avail} MB at $(( $(date +%s) - t0 ))s" | tee -a "$out/run_meta.txt"
      touch "$out/MEMSTOP"
      stop_group $lpid
      break
    fi
    sleep 10
  done
  wait $lpid; rc=$?
  echo "[$1_$2] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge" \
    | grep -v grep >> "$out/leftover_ps.txt"
  ls "$out" >> "$out/run_meta.txt"
}

n=0
for mode in on off off on on off; do
  n=$(( n + 1 ))
  one $n $mode
done
echo "all done $(date -Is)"
