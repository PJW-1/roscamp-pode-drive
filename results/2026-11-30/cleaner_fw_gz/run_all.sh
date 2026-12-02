#!/usr/bin/env bash
# cleaner FollowWall Gazebo 두 판(켬, 끔)을 차례로. 끝나면(성공이든 실패든) done 파일을 남긴다
# 11-30에 돌린 그대로의 기록이다. 그때 기본값은 cleaner_follow_wall true, clean_edge_every 1이었다.
# 12-01부터 둘 다 기본 끔이라, 다시 돌리려면 on에 cleaner_follow_wall:=true를 주고 두 판 모두
# clean_edge_every: 1인 설정 파일(fleet_params_file:=...)을 줘야 한다(results/2026-12-01/cleaner_fix_gz/run_all.sh).
trap 'touch /home/pjw/gz_runs/cleaner_fw_1130.done' EXIT
cd "$HOME" || exit 1
B=$HOME/gg_build/cleaner_fw_1130
R=/home/pjw/gz_runs/cleaner_fw_1130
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

stop_group() {  # $1 = pgid
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}

one() {  # $1 = on|off
  mode=$1
  out=$R/$mode
  rm -rf "$out"; mkdir -p "$out"
  extra=""
  [ "$mode" = off ] && extra="cleaner_follow_wall:=false"
  cd "$out" || return 1
  t0=$(date +%s)
  echo "[$mode] start $(date -Is)" | tee "$out/run_meta.txt"
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 \
      sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true \
      result_dir:="$out" $extra > "$out/launch.log" 2>&1 &
  lpid=$!
  bpid=""
  if [ "$mode" = on ]; then
    # controller_server가 뜰 때까지(최대 300 s) 기다린 뒤 파라미터와 토픽을 적고 bag을 건다
    for i in $(seq 1 60); do
      kill -0 $lpid 2>/dev/null || break
      nodes=$(ros2 node list 2>/dev/null)
      echo "$nodes" | grep -q "^/pode3/controller_server$" && \
        echo "$nodes" | grep -q "^/pode1/controller_server$" && break
      sleep 5
    done
    sleep 10
    for r in pode1 pode2 pode3; do
      echo "== /$r/controller_server controller_plugins" >> "$out/param_get.txt"
      timeout 30 ros2 param get /$r/controller_server controller_plugins >> "$out/param_get.txt" 2>&1
    done
    ros2 node list > "$out/nodes.txt" 2>&1
    ros2 topic list -t > "$out/topics.txt" 2>&1
    grep -i follow "$out/topics.txt"
    setsid ros2 bag record -o "$out/bag" -s mcap -a \
      --exclude-regex '.*(costmap|scan|/map|particle|markers|/tf|joint_states|footprint|clock|transition_event|parameter_events|rosout|camera|image|cloud|bond|/plan|local_plan|lookahead|curvature).*' \
      > "$out/bag.log" 2>&1 &
    bpid=$!
  fi
  wait $lpid; rc=$?
  t1=$(date +%s)
  echo "[$mode] launch exit $rc after $(( t1 - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  [ -n "$bpid" ] && stop_group $bpid
  stop_group $lpid
  sleep 3
  ps -eo pid,pgid,cmd | grep -E "gz sim|ros2 launch|ros2 bag|_node|controller_server|component_container|ros_gz_bridge|parameter_bridge" | grep -v grep >> "$out/leftover_ps.txt"
  ls -la "$out" | tee -a "$out/run_meta.txt"
}

one on
one off
echo "all done $(date -Is)"
